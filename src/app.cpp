/**
 * @file    app.cpp
 * @brief   应用层：状态机、控制律、参数热更新、命令解析、调参模式、遥测联动的启动。
 *
 * 控制结构（与 STM32 版一致）
 * --------------------------
 *  接收机 --(RMT 采样)--> 归一化摇杆量
 *                              |
 *                            +-v-+
 *  MPU6050 --(陀螺 Z 轴)--> |PID| --> 方向舵修正量 --> PWM 输出
 *                            +---+
 *  油门摇杆 --------------------------------> 油门 PWM 输出（直通）
 *
 *  两种控制模式（可用命令 mode 切换）:
 *    SINGLE  单环：PID 把偏航角速度拉到 0（纯阻尼），摇杆直接叠舵量；
 *    CASCADE 串级：外环 PID 把航向角拉到目标角(摇杆积分得到)，内环 PID 把
 *            角速度拉到外环给出的期望角速度。
 *
 * 状态机
 * ------
 *  WAIT_ARM --(接收机有效 & 油门保持最低 armms)--> ARMED
 *  ARMED --(任一通道丢失超过 fsms)--> FAILSAFE --(恢复 & 油门最低)--> WAIT_ARM
 *  ARMED --(IMU 掉线)--> SENSOR_FAULT
 *
 * ESP32 版新增
 * ------------
 *  * 所有收发走 link.cpp 的统一链路层（串口/TCP/BLE），因此命令可以来自任何一条链路；
 *  * 新增 net / wifi / ble / telem / udpb / tlm 六组命令（遥测与网络配置）；
 *  * 状态里多了 roll/pitch/loop_period_us，给 $TLM 遥测帧用。
 */
#include "app.h"
#include "app_config.h"
#include "attitude.h"
#include "ble_link.h"
#include "imu.h"
#include "link.h"
#include "net_link.h"
#include "param_store.h"
#include "params.h"
#include "pwm_input.h"
#include "pwm_output.h"
#include "sys_time.h"
#include "telemetry.h"
#include "PID.h"

#include <Arduino.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <Wire.h>

/**
 * 固件版本：APP_FW_VERSION 在 platformio.ini 里用 -D 定义（可直接改版本号）；
 * 这里兜底，避免脱离 PIO 编译时报未定义。
 */
#ifndef APP_FW_VERSION
#define APP_FW_VERSION "1.0.0-esp32"
#endif

/** 把宏数值转成字符串（version 命令打印引脚号用） */
#define APP_STR_(x) #x
#define APP_STR(x) APP_STR_(x)

/** 状态灯（极性与板载 LED 接法有关，见 app_config.h） */
static inline void app_led_write(uint8_t on)
{
#if (APP_LED_ACTIVE_HIGH != 0)
    digitalWrite(APP_PIN_LED, (on != 0U) ? HIGH : LOW);
#else
    digitalWrite(APP_PIN_LED, (on != 0U) ? LOW : HIGH);
#endif
}

/* -------------------------------------------------------------------------- */
/* 模块内部状态                                                                */
/* -------------------------------------------------------------------------- */

static app_status_t s_status;

static PID_t s_rate_pid;  /**< 内环：角速度 -> 舵量(us) */
static PID_t s_angle_pid; /**< 外环：航向角 -> 期望角速度(dps) */

static uint32_t s_params_revision;  /**< 已应用的参数版本 */
static uint8_t s_params_dirty;      /**< 参数有未写入 NVS 的改动 */
static uint32_t s_params_change_ms; /**< 最后一次参数改动时刻（自动保存防抖用） */
static float s_yaw_target_deg;      /**< 串级模式的目标航向角 */

static uint32_t s_led_last_ms;      /**< 状态灯节拍 */
static uint32_t s_rc_low_since_ms;  /**< 油门处于低位起始时间 */
static uint32_t s_sensor_retry_ms;  /**< 传感器故障时下一次重试初始化时间 */
static float s_loop_period_us;      /**< 控制周期滑动平均 */

/* 调参模式（即插即调）：设备默认不发数据，收到上位机数据才进入，靠心跳维持 */
static uint8_t s_host_tuning;      /**< 1 = 已进入调参模式 */
static uint32_t s_host_last_rx_ms; /**< 最后一次收到上位机数据的时刻 */

/* 台架调试模式 */
static uint16_t s_bench_throttle_us;
static uint16_t s_bench_rudder_us;
static uint32_t s_bench_last_cmd_ms;

/* 命令行缓冲 */
static char s_console_line[APP_UART_LINE_MAX];

/* 前向声明：状态打印里会用到 IMU 明细，而明细函数定义在后面 */
static void app_print_imu_frame(void);
static void app_print_imu_detail(void);
static void app_print_imu_one(uint8_t index);

/* -------------------------------------------------------------------------- */
/* 小工具                                                                      */
/* -------------------------------------------------------------------------- */

static float app_clampf(float value, float low, float high)
{
    if (value < low)
    {
        return low;
    }
    if (value > high)
    {
        return high;
    }
    return value;
}

/** 角度折算到 [-180,180) */
static float app_wrap_deg(float angle)
{
    while (angle >= 180.0f)
    {
        angle -= 360.0f;
    }
    while (angle < -180.0f)
    {
        angle += 360.0f;
    }
    return angle;
}

/** 发送一行（走统一链路层：串口 + 所有已连接的 TCP/BLE 客户端） */
static void app_say(const char *text)
{
    LINK_Send(text);
}

/**
 * @brief 解析十进制浮点字符串（支持 +/-、整数、小数、可选科学计数法）
 *
 * 用自实现代替 atof()：ESP32 虽然有 FPU，但 atof 返回 double，
 * 参数都是普通十进制数，这里用单精度足够，也避免 double 解析的额外代码体积。
 * 遇到非法字符时停止解析（与 atof 的宽松行为一致），空串返回 0。
 */
static float app_parse_float(const char *text)
{
    float sign = 1.0f;
    float value = 0.0f;
    float scale = 0.1f;
    int exponent = 0;
    uint8_t has_digit = 0U;
    uint8_t in_fraction = 0U;

    if (text == NULL)
    {
        return 0.0f;
    }

    while ((*text == ' ') || (*text == '\t'))
    {
        text++;
    }
    if ((*text == '+') || (*text == '-'))
    {
        if (*text == '-')
        {
            sign = -1.0f;
        }
        text++;
    }

    /* 整数 + 小数部分 */
    while (*text != '\0')
    {
        if ((*text >= '0') && (*text <= '9'))
        {
            has_digit = 1U;
            if (in_fraction == 0U)
            {
                value = value * 10.0f + (float)(*text - '0');
            }
            else
            {
                value += (float)(*text - '0') * scale;
                scale *= 0.1f;
            }
        }
        else if ((*text == '.') && (in_fraction == 0U))
        {
            in_fraction = 1U;
        }
        else
        {
            break;
        }
        text++;
    }

    /* 可选指数部分（上位机/手工输入可能出现 1e-3 这种写法） */
    if ((has_digit != 0U) && ((*text == 'e') || (*text == 'E')))
    {
        int exponent_sign = 1;
        text++;
        if ((*text == '+') || (*text == '-'))
        {
            if (*text == '-')
            {
                exponent_sign = -1;
            }
            text++;
        }
        if ((*text >= '0') && (*text <= '9'))
        {
            while ((*text >= '0') && (*text <= '9'))
            {
                if (exponent < 38)
                {
                    exponent = exponent * 10 + (*text - '0');
                }
                text++;
            }
            exponent *= exponent_sign;
        }
    }

    while (exponent > 0)
    {
        value *= 10.0f;
        exponent--;
    }
    while (exponent < 0)
    {
        value *= 0.1f;
        exponent++;
    }

    return sign * value;
}

/** 把 float 转成不带浮点 printf 依赖的字符串（ESP32 支持 %f，但统一格式更省事） */
static void app_format_float(char *buffer, uint16_t size, float value, uint8_t decimals)
{
    uint32_t scale = 1U;
    int32_t scaled;
    uint8_t i;

    for (i = 0U; i < decimals; i++)
    {
        scale *= 10U;
    }

    scaled = (int32_t)(value * (float)scale + ((value >= 0.0f) ? 0.5f : -0.5f));

    if (decimals == 0U)
    {
        (void)snprintf(buffer, size, "%ld", (long)scaled);
    }
    else
    {
        long whole = (long)scaled / (long)scale;
        long frac = (long)scaled % (long)scale;
        if (frac < 0L)
        {
            frac = -frac;
        }
        if (decimals == 1U)
        {
            (void)snprintf(buffer, size, "%ld.%01ld", whole, frac);
        }
        else if (decimals == 2U)
        {
            (void)snprintf(buffer, size, "%ld.%02ld", whole, frac);
        }
        else
        {
            (void)snprintf(buffer, size, "%ld.%03ld", whole, frac);
        }
    }
}

/* -------------------------------------------------------------------------- */
/* 状态机辅助                                                                  */
/* -------------------------------------------------------------------------- */

static const char *app_state_to_name(app_state_t state)
{
    switch (state)
    {
        case APP_STATE_INIT:
            return "INIT";
        case APP_STATE_WAIT_ARM:
            return "WAIT_ARM";
        case APP_STATE_ARMED:
            return "ARMED";
        case APP_STATE_FAILSAFE:
            return "FAILSAFE";
        case APP_STATE_BENCH:
            return "BENCH";
        case APP_STATE_SENSOR_FAULT:
            return "FAULT";
        default:
            return "?";
    }
}

/** 输出安全态：油门怠速、方向舵回中 */
static void app_output_idle(void)
{
    const boat_params_t *p = PARAM_Get();

    PWM_OUTPUT_WriteBothUs(p->out_thr_idle_us, p->out_rud_center_us);
    s_status.out_throttle_us = p->out_thr_idle_us;
    s_status.out_rudder_us = p->out_rud_center_us;
    s_status.pid_rudder_us = 0.0f;
}

/** 切换状态并做必要的清理 */
static void app_set_state(app_state_t state)
{
    if (s_status.state == state)
    {
        return;
    }

    s_status.state = state;

    if (state != APP_STATE_ARMED)
    {
        /* 只要不在解锁态，就撤销解锁并清控制状态 */
        s_status.armed = 0U;
        PID_Reset(&s_rate_pid);
        PID_Reset(&s_angle_pid);
        s_status.rate_setpoint_dps = 0.0f;
        s_status.pid_rudder_us = 0.0f;
    }

    if (state == APP_STATE_WAIT_ARM)
    {
        /* 重新开始计算"油门保持最低"的时间 */
        s_rc_low_since_ms = millis();
    }
    else if (state == APP_STATE_SENSOR_FAULT)
    {
        s_sensor_retry_ms = millis();
    }
    else
    {
        /* 其它状态无需特殊处理 */
    }
}

/** 满足"接收机有效 + 油门低于阈值并保持足够久"则解锁 */
static void app_try_arm(uint32_t now_ms)
{
    const boat_params_t *p = PARAM_Get();

    if (s_status.rc_valid == 0U)
    {
        s_rc_low_since_ms = now_ms;
        return;
    }

    if (s_status.rc_throttle_us > p->arm_throttle_us)
    {
        s_rc_low_since_ms = now_ms;
        return;
    }

    if ((uint32_t)(now_ms - s_rc_low_since_ms) >= (uint32_t)p->arm_hold_ms)
    {
        /* 解锁：清 PID 状态，把当前航向作为串级模式的目标航向 */
        PID_Reset(&s_rate_pid);
        PID_Reset(&s_angle_pid);
        s_yaw_target_deg = ATT_GetYawDeg();
        s_status.rate_setpoint_dps = 0.0f;
        s_status.pid_rudder_us = 0.0f;
        app_set_state(APP_STATE_ARMED); /* 进入 ARMED 不会清解锁标志 */
        s_status.armed = 1U;
        app_say("OK armed\r\n");
    }
}

/* -------------------------------------------------------------------------- */
/* 摇杆归一化                                                                  */
/* -------------------------------------------------------------------------- */

/** 油门：映射到 0~1 */
static float app_norm_throttle(uint16_t pulse_us)
{
    const boat_params_t *p = PARAM_Get();
    float span = (float)p->rc_thr_max_us - (float)p->rc_thr_min_us;
    float norm;

    if (span < 1.0f)
    {
        span = 1.0f;
    }
    norm = ((float)pulse_us - (float)p->rc_thr_min_us) / span;
    return app_clampf(norm, 0.0f, 1.0f);
}

/** 方向舵：映射到 -1~+1，带中位死区 */
static float app_norm_rudder(uint16_t pulse_us)
{
    const boat_params_t *p = PARAM_Get();
    float span = (float)p->rc_rud_half_us;
    float deadband = (float)p->rc_deadband_us;
    float delta;

    if (span < 1.0f)
    {
        span = 1.0f;
    }
    if (deadband >= span)
    {
        deadband = 0.0f;
    }

    delta = (float)pulse_us - (float)p->rc_rud_center_us;

    if (fabsf(delta) <= deadband)
    {
        return 0.0f;
    }

    /* 死区外重新映射，避免摇杆刚出死区时输出跳变 */
    delta -= (delta > 0.0f) ? deadband : -deadband;
    return app_clampf(delta / (span - deadband), -1.0f, 1.0f);
}

/* -------------------------------------------------------------------------- */
/* 参数应用                                                                    */
/* -------------------------------------------------------------------------- */

static void app_apply_params(void)
{
    const boat_params_t *p = PARAM_Get();
    uint8_t pid_changed = 0U;

    s_params_revision = PARAM_Revision();

    /* 只有 PID 相关参数变化时才清积分，避免改遥测/滤波参数也把控制状态清掉 */
    if ((s_rate_pid.kp != p->rate_kp) || (s_rate_pid.ki != p->rate_ki) ||
        (s_rate_pid.kd != p->rate_kd) ||
        (s_rate_pid.out_min != -(float)p->out_rud_half_us) ||
        (s_rate_pid.out_max != (float)p->out_rud_half_us) ||
        (s_rate_pid.integral_min != p->rate_i_min_us) ||
        (s_rate_pid.integral_max != p->rate_i_max_us) ||
        (s_angle_pid.kp != p->angle_kp) || (s_angle_pid.ki != p->angle_ki) ||
        (s_angle_pid.kd != p->angle_kd) ||
        (s_angle_pid.out_min != -p->max_yaw_rate_dps) ||
        (s_angle_pid.out_max != p->max_yaw_rate_dps) ||
        (s_angle_pid.integral_min != p->angle_i_min_dps) ||
        (s_angle_pid.integral_max != p->angle_i_max_dps))
    {
        pid_changed = 1U;
    }

    /* ---- 内环（角速度）：输出限幅由舵机半行程决定，积分限幅/微分低通可单独调 ---- */
    PID_SetGains(&s_rate_pid, p->rate_kp, p->rate_ki, p->rate_kd);
    PID_SetOutputLimits(&s_rate_pid, -(float)p->out_rud_half_us, (float)p->out_rud_half_us);
    PID_SetIntegralLimits(&s_rate_pid, p->rate_i_min_us, p->rate_i_max_us);
    PID_SetDerivativeCutoff(&s_rate_pid, p->rate_d_lpf_hz, APP_LOOP_DT_S);

    /* ---- 外环（航向角）：输出限幅由 maxrate 决定 ---- */
    PID_SetGains(&s_angle_pid, p->angle_kp, p->angle_ki, p->angle_kd);
    PID_SetOutputLimits(&s_angle_pid, -p->max_yaw_rate_dps, p->max_yaw_rate_dps);
    PID_SetIntegralLimits(&s_angle_pid, p->angle_i_min_dps, p->angle_i_max_dps);
    PID_SetDerivativeCutoff(&s_angle_pid, p->angle_d_lpf_hz, APP_LOOP_DT_S);

    /* ---- MPU6050/LSM6DS3 读数软件低通 + 陀螺死区 ---- */
    ATT_SetFilter(p->imu_lpf_hz, p->imu_deadzone_dps);

    /* ---- 多 IMU 融合方式与卡尔曼参数 ---- */
    ATT_SetFusion(p->fuse_mode, p->kf_q_angle, p->kf_q_bias, p->kf_r);

    if (pid_changed != 0U)
    {
        /* 参数一变就清积分，避免用旧参数攒下的积分把输出顶偏 */
        PID_Reset(&s_rate_pid);
        PID_Reset(&s_angle_pid);
    }
}

/* -------------------------------------------------------------------------- */
/* 控制律                                                                      */
/* -------------------------------------------------------------------------- */

static void app_run_pid(float dt)
{
    const boat_params_t *p = PARAM_Get();
    float stick = app_norm_rudder(s_status.rc_rudder_us);
    float thr_norm = app_norm_throttle(s_status.rc_throttle_us);
    float throttle_us;
    float rudder_us;
    float rudder_sign;
    float pid_us;

    /* ---- 油门：摇杆直接映射到执行器行程 ---- */
    throttle_us = (float)p->out_thr_idle_us +
                  thr_norm * (float)((int32_t)p->out_thr_max_us - (int32_t)p->out_thr_idle_us);
    throttle_us = app_clampf(throttle_us, (float)p->out_thr_idle_us, (float)p->out_thr_max_us);

    /* ---- 方向舵：PID 修正 ---- */
    if (p->ctrl_mode == (uint8_t)CTRL_MODE_SINGLE)
    {
        /* 单环：把偏航角速度拉到 0，即"哪里转就往反方向打舵"的阻尼效果 */
        s_status.rate_setpoint_dps = 0.0f;
        pid_us = PID_Update(&s_rate_pid, 0.0f, s_status.yaw_rate_dps, dt);
    }
    else
    {
        /* 串级：摇杆积分成目标航向角；摇杆回中时保持当前航向 */
        if (fabsf(stick) > 0.02f)
        {
            s_yaw_target_deg = app_wrap_deg(s_yaw_target_deg + stick * p->max_yaw_rate_dps * dt);
        }
        /* 外环：航向角误差 -> 期望角速度 */
        s_status.rate_setpoint_dps = PID_UpdateAngle(&s_angle_pid, s_yaw_target_deg,
                                                     s_status.yaw_deg, dt);
        /* 内环：角速度误差 -> 舵量 */
        pid_us = PID_Update(&s_rate_pid, s_status.rate_setpoint_dps, s_status.yaw_rate_dps, dt);
    }

    /* ---- 摇杆前馈 + 中位微调 + PID（整体乘以方向修正） ----
     * rudinv = 1 时把整个舵量绕中位镜像，这样"反转"后船的实际行为不变，
     * 只是舵机转动方向反过来（适合舵机安装方向/连杆方向和别人相反的场合）。 */
    rudder_sign = APP_RUDDER_SIGN * ((p->rudder_invert != 0U) ? -1.0f : 1.0f);
    rudder_us = (float)p->out_rud_center_us +
                rudder_sign * (p->rudder_trim_us +
                               stick * p->rudder_ff * (float)p->out_rud_half_us + pid_us);

    /* 限幅到方向舵行程（trim 已包含在中心线上） */
    rudder_us = app_clampf(rudder_us,
                           (float)p->out_rud_center_us - (float)p->out_rud_half_us,
                           (float)p->out_rud_center_us + (float)p->out_rud_half_us);

    PWM_OUTPUT_WriteBothUs((uint16_t)(throttle_us + 0.5f), (uint16_t)(rudder_us + 0.5f));

    s_status.out_throttle_us = (uint16_t)(throttle_us + 0.5f);
    s_status.out_rudder_us = (uint16_t)(rudder_us + 0.5f);
    s_status.pid_rudder_us = pid_us;
}

/* -------------------------------------------------------------------------- */
/* 台架调试模式                                                                */
/* -------------------------------------------------------------------------- */

static void app_bench_step(uint32_t now_ms)
{
    const boat_params_t *p = PARAM_Get();

    /* 命令超时保护：1s 内没有新的 thr/rud 命令就自动回安全态 */
    if ((uint32_t)(now_ms - s_bench_last_cmd_ms) > 1000U)
    {
        s_bench_throttle_us = p->out_thr_idle_us;
        s_bench_rudder_us = p->out_rud_center_us;
    }

    PWM_OUTPUT_WriteBothUs(s_bench_throttle_us, s_bench_rudder_us);
    s_status.out_throttle_us = s_bench_throttle_us;
    s_status.out_rudder_us = s_bench_rudder_us;
    s_status.rc_valid = PWM_INPUT_IsAllValid();
    s_status.sensor_ok = ATT_IsReady();
}

/* -------------------------------------------------------------------------- */
/* 控制任务（200Hz，core1）                                                    */
/* -------------------------------------------------------------------------- */

void APP_ControlStep(float dt)
{
    uint32_t now_ms = millis();
    const boat_params_t *p = PARAM_Get();

    /* 0. 实测控制周期（滑动平均）：WiFi/BLE 抢占、Flash 写入都会体现在这里，
     *    地面站的 $TLM.loop 字段就是它，用来判断"控制环还稳不稳" */
    {
        float sample_us = dt * 1.0e6f;
        if (s_loop_period_us <= 0.0f)
        {
            s_loop_period_us = sample_us;
        }
        else
        {
            s_loop_period_us = s_loop_period_us * 0.9f + sample_us * 0.1f;
        }
        s_status.loop_period_us = (uint32_t)(s_loop_period_us + 0.5f);
    }

    /* 1. 参数热更新：串口一改参数，下一个周期立即生效 */
    if (PARAM_Revision() != s_params_revision)
    {
        app_apply_params();
        p = PARAM_Get();
        /* 标记"有新参数待保存"，APP_Update 里做防抖自动保存 */
        s_params_dirty = 1U;
        s_params_change_ms = now_ms;
    }

    /* 2. 采样接收机与姿态 */
    PWM_INPUT_Task(p->fs_timeout_ms);
    (void)ATT_Update();

    s_status.rc_valid = PWM_INPUT_IsAllValid();
    s_status.rc_throttle_us = PWM_INPUT_GetPulseUs(PWM_INPUT_CH_RC1);
    s_status.rc_rudder_us = PWM_INPUT_GetPulseUs(PWM_INPUT_CH_RC2);
    s_status.sensor_ok = ATT_IsReady();
    s_status.yaw_rate_dps = ATT_GetYawRateDps();
    s_status.yaw_deg = ATT_GetYawDeg();
    s_status.roll_deg = ATT_GetRollDeg();
    s_status.pitch_deg = ATT_GetPitchDeg();

    /* 3. 台架模式优先：不依赖接收机、不跑 PID */
    if (s_status.state == APP_STATE_BENCH)
    {
        app_bench_step(now_ms);
        return;
    }

    /* 4. 状态机 */
    switch (s_status.state)
    {
        case APP_STATE_INIT:
            app_set_state((s_status.sensor_ok != 0U) ? APP_STATE_WAIT_ARM
                                                    : APP_STATE_SENSOR_FAULT);
            break;

        case APP_STATE_WAIT_ARM:
            app_output_idle();
            if (s_status.sensor_ok == 0U)
            {
                app_set_state(APP_STATE_SENSOR_FAULT);
                break;
            }
            app_try_arm(now_ms);
            break;

        case APP_STATE_ARMED:
            if (s_status.sensor_ok == 0U)
            {
                app_set_state(APP_STATE_SENSOR_FAULT);
                break;
            }
            if (s_status.rc_valid == 0U)
            {
                /* 接收机丢帧超过阈值：立即进入失效保护 */
                app_set_state(APP_STATE_FAILSAFE);
                app_say("WARN failsafe\r\n");
                break;
            }
            app_run_pid(dt);
            break;

        case APP_STATE_FAILSAFE:
            app_output_idle();
            if (s_status.sensor_ok == 0U)
            {
                app_set_state(APP_STATE_SENSOR_FAULT);
                break;
            }
            /* 信号恢复且油门回最低，才允许重新解锁 */
            if (s_status.rc_valid != 0U)
            {
                app_try_arm(now_ms);
            }
            break;

        case APP_STATE_SENSOR_FAULT:
            app_output_idle();
            if (s_status.sensor_ok != 0U)
            {
                app_set_state(APP_STATE_WAIT_ARM);
                break;
            }
            /* 每 2s 重新尝试初始化一次，接好线后无需复位即可恢复 */
            if ((uint32_t)(now_ms - s_sensor_retry_ms) > 2000U)
            {
                s_sensor_retry_ms = now_ms;
                if (ATT_Init() != 0U)
                {
                    s_status.sensor_ok = 1U;
                    app_say("OK imu recovered\r\n");
                    app_set_state(APP_STATE_WAIT_ARM);
                }
            }
            break;

        case APP_STATE_BENCH:
        default:
            break;
    }
}

/* -------------------------------------------------------------------------- */
/* 调参模式（即插即调）                                                        */
/* -------------------------------------------------------------------------- */

/** 进入调参模式：先回握手帧，上位机据此确认"已进入调参模式" */
static void app_host_enter_tuning(void)
{
    s_host_tuning = 1U;
    s_status.host_tuning = 1U;

    LINK_Printf("$READY,%u,%s,%u,esp32\r\n", (unsigned)APP_PROTOCOL_VERSION, APP_FW_VERSION,
                (unsigned)PARAM_Count());
    app_say("OK tuning mode on (send heartbeat 'hb' to keep it)\r\n");
}

/** 退出调参模式：撤销台架模式并把输出收回安全态 */
static void app_host_exit_tuning(const char *reason)
{
    s_host_tuning = 0U;
    s_status.host_tuning = 0U;

    /* 调参模式下的台架输出必须立刻收掉，不能因为拔线继续输出 */
    if (s_status.state == APP_STATE_BENCH)
    {
        s_bench_throttle_us = PARAM_Get()->out_thr_idle_us;
        s_bench_rudder_us = PARAM_Get()->out_rud_center_us;
        app_output_idle();
        app_set_state(APP_STATE_WAIT_ARM);
    }

    LINK_Printf("$BYE,%s\r\n", (reason != NULL) ? reason : "bye");
}

/** 收到上位机任意一行数据时调用（任何命令都算心跳） */
static void app_host_notify_rx(void)
{
    s_host_last_rx_ms = millis();

    if (s_host_tuning == 0U)
    {
        app_host_enter_tuning();
    }
}

/** 心跳超时检测（主循环调用）：超时自动退出调参模式 */
static void app_host_task(uint32_t now_ms)
{
    if (s_host_tuning == 0U)
    {
        return;
    }
    if ((uint32_t)(now_ms - s_host_last_rx_ms) > (uint32_t)APP_HOST_TIMEOUT_MS)
    {
        app_host_exit_tuning("heartbeat timeout");
    }
}

/* -------------------------------------------------------------------------- */
/* 状态灯                                                                      */
/* -------------------------------------------------------------------------- */

static void app_led_task(uint32_t now_ms)
{
    uint32_t on = 1U;

    switch (s_status.state)
    {
        case APP_STATE_ARMED:
            on = 1U; /* 常亮：已解锁 */
            break;
        case APP_STATE_WAIT_ARM:
            on = (((now_ms / 100U) & 1U) != 0U) ? 0U : 1U; /* 5Hz 闪烁：等待解锁 */
            break;
        case APP_STATE_FAILSAFE:
            on = (((now_ms / 50U) & 1U) != 0U) ? 0U : 1U; /* 10Hz 快闪：失效保护 */
            break;
        case APP_STATE_SENSOR_FAULT:
            on = (((now_ms / 250U) & 1U) != 0U) ? 0U : 1U; /* 2Hz：传感器故障 */
            break;
        case APP_STATE_BENCH:
            on = (((now_ms / 500U) & 1U) != 0U) ? 0U : 1U; /* 1Hz：台架模式 */
            break;
        case APP_STATE_INIT:
        default:
            on = 1U;
            break;
    }

    app_led_write((uint8_t)on);
}

/* -------------------------------------------------------------------------- */
/* 命令解析                                                                    */
/* -------------------------------------------------------------------------- */

/** 就地转小写，实现命令大小写不敏感 */
static void app_to_lower(char *text)
{
    while (*text != '\0')
    {
        if ((*text >= 'A') && (*text <= 'Z'))
        {
            *text = (char)(*text - 'A' + 'a');
        }
        text++;
    }
}

/** 简单分词：空格/逗号/制表符分隔 */
static uint8_t app_tokenize(char *line, char *tokens[], uint8_t max_tokens)
{
    uint8_t count = 0U;
    char *cursor = line;

    while ((*cursor != '\0') && (count < max_tokens))
    {
        while ((*cursor == ' ') || (*cursor == ',') || (*cursor == '\t'))
        {
            cursor++;
        }
        if (*cursor == '\0')
        {
            break;
        }
        tokens[count++] = cursor;
        while ((*cursor != '\0') && (*cursor != ' ') && (*cursor != ',') && (*cursor != '\t'))
        {
            cursor++;
        }
        if (*cursor != '\0')
        {
            *cursor = '\0';
            cursor++;
        }
    }

    return count;
}

/** 打印一条参数（dump 用，$P 机器可读格式：$P,名字,数值） */
static void app_dump_one(const char *name, float value, uint8_t decimals)
{
    char number[16];

    app_format_float(number, (uint16_t)sizeof(number), value, decimals);
    LINK_Printf("$P,%s,%s\r\n", name, number);
}

static void app_print_help(void)
{
    static const char *const lines[] = {
        "---- ESP32BoatControl 调参命令 (回车结束, 不区分大小写) ----\r\n",
        " 即插即调: 任意命令都算心跳, 超过 1s 无数据自动退出调参模式\r\n",
        " 多链路: USB串口 / WiFi-TCP(5765) / BLE-NUS 共用同一套命令\r\n",
        " 参数掉电保存: autosave=1 时改动 2s 后自动存 NVS, save 立即存\r\n",
        "\r\n",
        " help                  显示本帮助\r\n",
        " hello                 握手, 返回 $READY (协议版本)\r\n",
        " hb                    心跳, 返回 $HB 实时状态 (上位机靠它维持调参模式)\r\n",
        " tlm                   立即返回一帧 $TLM (扩展遥测)\r\n",
        " status                打印状态/输入/输出/姿态/网络/存储状态\r\n",
        " version               固件、引脚与网络配置信息\r\n",
        " dump                  打印全部参数 ($P,名字,数值)\r\n",
        " get <name>            读取一个参数\r\n",
        " set <name> <value>    写入一个参数 (也可直接 <name> <value>)\r\n",
        " save                  把当前参数立即写入 NVS (掉电保存)\r\n",
        " load                  从 NVS 重新载入参数 (放弃未保存改动)\r\n",
        " flash                 查看参数存储状态 ($F,...)\r\n",
        " defaults              恢复出厂参数并保存到 NVS\r\n",
        "\r\n",
        " mode single|cascade   控制模式 (默认 single 角速度阻尼)\r\n",
        " kp/ki/kd <v>          角速度内环增益 (输出 us / 输入 dps)\r\n",
        " kimin/kimax <us>      内环积分限幅 (默认 ±500us)\r\n",
        " klpf <Hz>             内环微分低通截止频率 (默认 20Hz, 0=关闭)\r\n",
        " akp/aki/akd <v>       航向角外环增益 (输出 dps / 输入 deg)\r\n",
        " akimin/akimax <dps>   外环积分限幅 (默认 ±180dps)\r\n",
        " aklpf <Hz>            外环微分低通截止频率 (默认 10Hz, 0=关闭)\r\n",
        " imulpf <Hz>           MPU6050 读数软件低通 (默认 30Hz, 0=关闭)\r\n",
        " imudz <dps>           陀螺读数死区 (默认 0.05°/s)\r\n",
        " maxrate <dps>         摇杆满舵对应的目标角速度\r\n",
        " ff <0~1.5>            摇杆到舵量的前馈系数\r\n",
        " trim <us>             方向舵中位微调\r\n",
        " deadband <us>         方向舵中位死区\r\n",
        " rcmin/rcmax <us>      接收机油门行程标定\r\n",
        " rcmid/rchalf <us>     接收机方向舵中位/半行程标定\r\n",
        " idle/thrmax <us>      输出油门怠速/满油标定\r\n",
        " rudmid/rudhalf <us>   输出方向舵中位/半行程标定\r\n",
        " rudinv <0|1>          舵机反转 (0=正常, 1=反转; 输出绕中位镜像)\r\n",
        " armus/armms           解锁油门上限 / 保持时间\r\n",
        " fsms <ms>             接收机丢失判定时间\r\n",
        "\r\n",
        " net                   网络状态, 返回 $NET 帧 (模式/IP/端口/客户端/RSSI)\r\n",
        " wifi <ssid> <pass>    保存 WiFi 账号并重连 (存 NVS, 掉电不丢)\r\n",
        " wifi on|off|status    WiFi 开关 / 状态\r\n",
        " ble on|off|status     BLE 广播开关 / 状态\r\n",
        " telem <0~50>          遥测推送频率 Hz (0=关闭主动推送)\r\n",
        " telem on|off          等价于 telem 20 / telem 0\r\n",
        " udpb on|off           UDP 广播遥测 (255.255.255.255:5766) 开关\r\n",
        "\r\n",
        " imu                   传感器列表 + 融合状态, 返回 $IMU 帧\r\n",
        " imu scan              重新探测 (I2C 扫描 + 两个 SPI 片选试探)\r\n",
        " imu auto              清除手工配置, 回到自动探测\r\n",
        " imu add i2c <addr> <type>  手工添加 I2C 传感器 (1~2 位按十六进制: 68/6a; 3 位按十进制: 106)\r\n",
        " imu add spi <cs> <type>    手工添加 SPI 传感器 (cs 为 GPIO 号, 十进制)\r\n",
        " imu del <index>       删除手工配置里的第 index 项\r\n",
        " imu info <index>      查看某个传感器的原始值/零偏/错误数\r\n",
        " fuse <0|1|2>          融合方式: 0=互补, 1=自动(>=2 用卡尔曼), 2=强制卡尔曼\r\n",
        " kfqa/kfqb/kfr <v>     卡尔曼 Q_angle / Q_bias / R 参数\r\n",
        "\r\n",
        " zero                  航向角清零(串级模式基准)\r\n",
        " cal                   重新校准陀螺零偏(必须静止/未解锁)\r\n",
        " bench on|off          台架调试(忽略接收机, 上位机直接控制)\r\n",
        " thr <us> / rud <us>   台架模式下直接指定输出脉宽\r\n",
        " stop                  立即输出安全态并退出解锁\r\n",
        " bye                   主动退出调参模式\r\n",
        " reset                 软复位 ESP32\r\n",
    };
    uint16_t i;

    for (i = 0U; i < (uint16_t)APP_ARRAY_LEN(lines); i++)
    {
        app_say(lines[i]);
    }
}

static void app_print_version(void)
{
    app_say("ESP32BoatControl hovercraft PID stabilizer (ESP32 port)\r\n");
    app_say("fw=" APP_FW_VERSION " mcu=ESP32-WROOM-32 dual-core loop=200Hz\r\n");
    app_say("hw=" APP_HW_NAME "\r\n");
    app_say("imu=MPU6050 gyro +/-2000dps  i2c: SDA=GPIO" APP_STR(APP_PIN_I2C_SDA)
            " SCL=GPIO" APP_STR(APP_PIN_I2C_SCL) "\r\n");
    app_say("rc in : RC1/GPIO" APP_STR(APP_PIN_RC1) " RC2/GPIO" APP_STR(APP_PIN_RC2) " (RMT, 1us)\r\n");
    app_say("out   : throttle/GPIO" APP_STR(APP_PIN_OUT_THROTTLE) " rudder/GPIO"
            APP_STR(APP_PIN_OUT_RUDDER) " (LEDC 50Hz)\r\n");
    app_say("led   : GPIO" APP_STR(APP_PIN_LED) "   console: USB-UART0 115200 8N1\r\n");
    app_say("imu   : i2c SDA=GPIO" APP_STR(APP_PIN_I2C_SDA) " SCL=GPIO" APP_STR(APP_PIN_I2C_SCL)
            " | spi SCK=GPIO" APP_STR(APP_PIN_IMU_SCK) " MISO=GPIO" APP_STR(APP_PIN_IMU_MISO)
            " MOSI=GPIO" APP_STR(APP_PIN_IMU_MOSI) " CS=GPIO" APP_STR(APP_PIN_IMU_CS0)
            "/" APP_STR(APP_PIN_IMU_CS1) "\r\n");
    app_say("imu   : mpu6050/mpu6500/mpu9250/lsm6ds3/lsm6ds3trc, fuse=0/1/2 (auto kalman >=2)\r\n");
    LINK_Printf("net   : tcp=%u udp=%u ble=%s\r\n", (unsigned)APP_NET_TCP_PORT,
                (unsigned)APP_NET_UDP_PORT, APP_BLE_DEVICE_NAME);
    LINK_Printf("proto=%u tlm=%u (ASCII cmd + $HB/$TLM, plug-and-tune)\r\n",
                (unsigned)APP_PROTOCOL_VERSION, (unsigned)APP_TELEM_PROTO_VERSION);
}

static void app_print_status(void)
{
    char text[112];
    char value1[16];
    char value2[16];

    (void)snprintf(text, sizeof(text), "state=%s armed=%u rc=%u imu=%u tuning=%u\r\n",
                   app_state_to_name(s_status.state),
                   (unsigned)s_status.armed,
                   (unsigned)s_status.rc_valid,
                   (unsigned)s_status.sensor_ok,
                   (unsigned)s_status.host_tuning);
    app_say(text);

    (void)snprintf(text, sizeof(text), "rc:  thr=%uus (period %uus) rud=%uus (period %uus)\r\n",
                   (unsigned)s_status.rc_throttle_us,
                   (unsigned)PWM_INPUT_GetPeriodUs(PWM_INPUT_CH_RC1),
                   (unsigned)s_status.rc_rudder_us,
                   (unsigned)PWM_INPUT_GetPeriodUs(PWM_INPUT_CH_RC2));
    app_say(text);

    (void)snprintf(text, sizeof(text), "out: thr=%uus rud=%uus pid=%ldus\r\n",
                   (unsigned)s_status.out_throttle_us,
                   (unsigned)s_status.out_rudder_us,
                   (long)s_status.pid_rudder_us);
    app_say(text);

    app_format_float(value1, (uint16_t)sizeof(value1), s_status.yaw_rate_dps, 1);
    app_format_float(value2, (uint16_t)sizeof(value2), s_status.yaw_deg, 1);
    (void)snprintf(text, sizeof(text), "imu: gz=%sdps yaw=%sdeg\r\n", value1, value2);
    app_say(text);

    app_format_float(value1, (uint16_t)sizeof(value1), ATT_GetRollDeg(), 1);
    app_format_float(value2, (uint16_t)sizeof(value2), ATT_GetPitchDeg(), 1);
    (void)snprintf(text, sizeof(text), "     roll=%sdeg pitch=%sdeg loop=%luus\r\n", value1,
                   value2, (unsigned long)s_status.loop_period_us);
    app_say(text);

    (void)snprintf(text, sizeof(text), "mode=%u target_yaw=%lddeg telem=%.1fHz\r\n",
                   (unsigned)PARAM_Get()->ctrl_mode,
                   (long)s_yaw_target_deg,
                   (double)PARAM_Get()->telem_hz);
    app_say(text);

    {
        const param_store_info_t *info = PARAM_STORE_GetInfo();

        (void)snprintf(text, sizeof(text), "nvs: stored=%u loaded=%u saves=%lu autosave=%u\r\n",
                       (unsigned)info->stored,
                       (unsigned)info->loaded,
                       (unsigned long)info->saves,
                       (unsigned)PARAM_Get()->autosave);
        app_say(text);
    }

    {
        IPAddress ip = NET_GetIp();

        (void)snprintf(text, sizeof(text), "net: wifi=%s mode=%s ip=%u.%u.%u.%u port=%u tcp=%u rssi=%d\r\n",
                       (NET_IsEnabled() != 0U) ? "on" : "off",
                       NET_ModeName(), ip[0], ip[1], ip[2], ip[3],
                       (unsigned)NET_GetPort(), (unsigned)NET_GetClientCount(), NET_GetRssi());
        app_say(text);
    }

    (void)snprintf(text, sizeof(text), "ble: %s  heap=%luKB txl=%lu rxl=%lu\r\n",
                   BLE_StateName(), (unsigned long)(ESP.getFreeHeap() / 1024U),
                   (unsigned long)LINK_TxLines(), (unsigned long)LINK_RxLines());
    app_say(text);

    (void)snprintf(text, sizeof(text), "imu: n=%u fuse=%u kf=%u manual=%u err=%lu\r\n",
                   (unsigned)ATT_GetSensorCount(),
                   (unsigned)ATT_GetFusionMode(),
                   (unsigned)ATT_IsKalmanActive(),
                   (unsigned)IMU_GetManualCount(),
                   (unsigned long)IMU_GetTotalErrors());
    app_say(text);
    app_print_imu_detail();
}

/** $NET 帧：模式,IP,端口,客户端数,RSSI,BLE开关,BLE连接,SSID（SSID 放最后，避免逗号歧义） */
static void app_print_net(void)
{
    IPAddress ip = NET_GetIp();

    LINK_Printf("$NET,%s,%u.%u.%u.%u,%u,%u,%d,%u,%u,%s\r\n",
                NET_ModeName(), ip[0], ip[1], ip[2], ip[3],
                (unsigned)NET_GetPort(),
                (unsigned)NET_GetClientCount(),
                NET_GetRssi(),
                (unsigned)BLE_IsEnabled(),
                (unsigned)BLE_IsConnected(),
                NET_GetSsid());

    app_say("OK net\r\n");
}

/**
 * @brief 解析 I2C 7 位地址
 *
 * 书写习惯：I2C 地址大家都写十六进制（0x68、68、6a）。所以规则是：
 *   - 带 0x/0X 前缀  → 十六进制（0x6a）
 *   - 一到两位        → **十六进制**（"68" = 0x68，"6a" = 0x6A）
 *   - 三位及以上      → 十进制（"106" = 0x6A，方便用十进制口算的场合）
 * 这样 `imu add i2c 68 mpu6050` 和 `imu add i2c 0x68 mpu6050` 是同一个意思，
 * 不会像"一律按 C 字面量解析"那样把 68 当成十进制 68（=0x44，地址完全错）。
 */
static uint8_t app_parse_i2c_addr(const char *text, uint8_t *value)
{
    char *end = NULL;
    unsigned long parsed;
    size_t len;

    if ((text == NULL) || (value == NULL))
    {
        return 0U;
    }
    len = strlen(text);
    if (len == 0U)
    {
        return 0U;
    }

    if ((text[0] == '0') && ((text[1] == 'x') || (text[1] == 'X')))
    {
        parsed = strtoul(text + 2, &end, 16);
        if ((end == (text + 2)) || (*end != '\0'))
        {
            return 0U;
        }
    }
    else if (len <= 2U)
    {
        parsed = strtoul(text, &end, 16);
        if ((end == text) || (*end != '\0'))
        {
            return 0U;
        }
    }
    else
    {
        parsed = strtoul(text, &end, 10);
        if ((end == text) || (*end != '\0'))
        {
            return 0U;
        }
    }

    if (parsed > 0x7FUL)
    {
        return 0U;
    }
    *value = (uint8_t)parsed;
    return 1U;
}

/** 解析 GPIO 号（十进制，支持 0x 前缀） */
static uint8_t app_parse_gpio(const char *text, uint8_t *value)
{
    char *end = NULL;
    unsigned long parsed;
    int base = 10;

    if ((text == NULL) || (value == NULL))
    {
        return 0U;
    }
    if ((text[0] == '0') && ((text[1] == 'x') || (text[1] == 'X')))
    {
        base = 16;
        text += 2;
    }

    parsed = strtoul(text, &end, base);
    if ((end == text) || (*end != '\0'))
    {
        return 0U;
    }
    if (parsed > 39UL)
    {
        return 0U;
    }
    *value = (uint8_t)parsed;
    return 1U;
}

/** 发送 $IMU 帧（不含 OK，调用者按命令补） */
static void app_print_imu_frame(void)
{
    char frame[APP_TX_FRAME_MAX];

    if (TELEM_BuildIMU(frame, sizeof(frame)) > 0)
    {
        app_say(frame);
    }
}

/** 打印传感器明细（人读，`imu` / `imu info` 用） */
static void app_print_imu_detail(void)
{
    uint8_t slots = IMU_GetSlotCount();
    uint8_t index;

    if (slots == 0U)
    {
        app_say("  imu: none detected (send 'imu scan' or 'imu add ...')\r\n");
        return;
    }

    for (index = 0U; index < slots; index++)
    {
        const imu_sensor_t *sensor = IMU_GetSensor(index);
        char text[112];
        char pin_text[8];

        if (sensor == NULL)
        {
            continue;
        }
        if (sensor->bus == IMU_BUS_SPI)
        {
            (void)snprintf(pin_text, sizeof(pin_text), "%u", (unsigned)sensor->cs);
        }
        else
        {
            (void)snprintf(pin_text, sizeof(pin_text), "0x%02x", (unsigned)sensor->addr);
        }

        (void)snprintf(text, sizeof(text),
                       "  imu[%u] %-10s %s:%s %s err=%lu gz=%ldmdps\r\n",
                       (unsigned)index,
                       IMU_TypeName(sensor->type),
                       IMU_BusName(sensor->bus),
                       pin_text,
                       (sensor->present != 0U) ? ((sensor->ok != 0U) ? "ok" : "read-fail") : "absent",
                       (unsigned long)sensor->errors,
                       (long)(sensor->gyro_dps[2] * 10.0f));
        app_say(text);
    }
}

/** 打印某个传感器的详细状态（`imu info <i>`） */
static void app_print_imu_one(uint8_t index)
{
    const imu_sensor_t *sensor = IMU_GetSensor(index);
    char text[128];
    char pin_text[8];
    char v1[16];
    char v2[16];
    char v3[16];

    if (sensor == NULL)
    {
        app_say("ERR imu: index out of range\r\n");
        return;
    }
    if (sensor->bus == IMU_BUS_SPI)
    {
        (void)snprintf(pin_text, sizeof(pin_text), "%u", (unsigned)sensor->cs);
    }
    else
    {
        (void)snprintf(pin_text, sizeof(pin_text), "0x%02x", (unsigned)sensor->addr);
    }

    /* 明细先发、OK 最后发：上位机的 request() 在遇到 OK/ERR 时收尾，
     * 这样 `imu info <i>` 的 3 行数据能完整落在同一次应答里 */
    app_format_float(v1, (uint16_t)sizeof(v1), sensor->gyro_dps[0], 2);
    app_format_float(v2, (uint16_t)sizeof(v2), sensor->gyro_dps[1], 2);
    app_format_float(v3, (uint16_t)sizeof(v3), sensor->gyro_dps[2], 2);
    (void)snprintf(text, sizeof(text), "  gyro(dps)=%s,%s,%s\r\n", v1, v2, v3);
    app_say(text);

    app_format_float(v1, (uint16_t)sizeof(v1), sensor->accel_g[0], 3);
    app_format_float(v2, (uint16_t)sizeof(v2), sensor->accel_g[1], 3);
    app_format_float(v3, (uint16_t)sizeof(v3), sensor->accel_g[2], 3);
    (void)snprintf(text, sizeof(text), "  accel(g)=%s,%s,%s\r\n", v1, v2, v3);
    app_say(text);

    app_format_float(v1, (uint16_t)sizeof(v1), sensor->bias_dps[0], 2);
    app_format_float(v2, (uint16_t)sizeof(v2), sensor->bias_dps[1], 2);
    app_format_float(v3, (uint16_t)sizeof(v3), sensor->bias_dps[2], 2);
    (void)snprintf(text, sizeof(text), "  bias(dps)=%s,%s,%s\r\n", v1, v2, v3);
    app_say(text);

    LINK_Printf("OK imu[%u] type=%s bus=%s pin=%s present=%u ok=%u err=%lu\r\n",
                (unsigned)index, IMU_TypeName(sensor->type), IMU_BusName(sensor->bus),
                pin_text, (unsigned)sensor->present, (unsigned)sensor->ok,
                (unsigned long)sensor->errors);
}

static void app_print_dump(void)
{
    PARAM_PrintAll(app_dump_one);
    LINK_Printf("OK dump %u\r\n", (unsigned)PARAM_Count());
}

/** 处理一条命令行 */
static void app_console_handle(char *line)
{
    char *tokens[6];
    uint8_t count;

    app_to_lower(line);
    count = app_tokenize(line, tokens, (uint8_t)APP_ARRAY_LEN(tokens));
    if (count == 0U)
    {
        return;
    }

    if (strcmp(tokens[0], "help") == 0)
    {
        app_print_help();
        return;
    }
    if (strcmp(tokens[0], "status") == 0)
    {
        app_print_status();
        return;
    }
    if (strcmp(tokens[0], "version") == 0)
    {
        app_print_version();
        return;
    }
    if (strcmp(tokens[0], "dump") == 0)
    {
        app_print_dump();
        return;
    }
    if (strcmp(tokens[0], "defaults") == 0)
    {
        PARAM_ResetDefaults();
        app_apply_params(); /* 先让 PID 用上默认值 */
        s_params_dirty = 0U;
        if (PARAM_STORE_Save() != 0U)
        {
            app_say("OK defaults (saved to nvs)\r\n");
        }
        else
        {
            app_say("OK defaults (RAM only, nvs save failed)\r\n");
        }
        return;
    }
    if (strcmp(tokens[0], "save") == 0)
    {
        /* 先把新参数应用到 PID，再落盘，避免保存了但控制环还用旧值 */
        app_apply_params();
        s_params_dirty = 0U;
        if (PARAM_STORE_Save() != 0U)
        {
            app_say("OK saved to nvs\r\n");
        }
        else
        {
            app_say("ERR nvs save failed\r\n");
        }
        return;
    }
    if (strcmp(tokens[0], "load") == 0)
    {
        if (PARAM_STORE_Load() != 0U)
        {
            app_apply_params();
            s_params_dirty = 0U;
            app_say("OK loaded from nvs\r\n");
        }
        else
        {
            app_say("ERR no valid params in nvs (current kept)\r\n");
        }
        return;
    }
    if (strcmp(tokens[0], "flash") == 0)
    {
        const param_store_info_t *info = PARAM_STORE_GetInfo();

        LINK_Printf("$F,stored=%u,loaded=%u,count=%u,saves=%lu\r\n",
                    (unsigned)info->stored,
                    (unsigned)info->loaded,
                    (unsigned)info->stored_count,
                    (unsigned long)info->saves);
        app_say("OK flash\r\n");
        return;
    }
    if (strcmp(tokens[0], "mode") == 0)
    {
        if (count < 2U)
        {
            app_say("ERR usage: mode single|cascade\r\n");
            return;
        }
        if ((strcmp(tokens[1], "single") == 0) || (strcmp(tokens[1], "0") == 0))
        {
            (void)PARAM_SetByName("mode", 0.0f);
            app_say("OK mode=single\r\n");
        }
        else if ((strcmp(tokens[1], "cascade") == 0) || (strcmp(tokens[1], "1") == 0))
        {
            (void)PARAM_SetByName("mode", 1.0f);
            app_say("OK mode=cascade\r\n");
        }
        else
        {
            app_say("ERR usage: mode single|cascade\r\n");
        }
        return;
    }
    if (strcmp(tokens[0], "zero") == 0)
    {
        ATT_ResetYaw(0.0f);
        s_yaw_target_deg = 0.0f;
        PID_Reset(&s_angle_pid);
        app_say("OK yaw zeroed\r\n");
        return;
    }
    if (strcmp(tokens[0], "cal") == 0)
    {
        if (s_status.armed != 0U)
        {
            app_say("ERR disarm first (stop) before calibration\r\n");
            return;
        }
        app_say("OK calibrating, keep still...\r\n");
        ATT_CalibrateGyro(APP_IMU_CALIB_SAMPLES);
        s_yaw_target_deg = ATT_GetYawDeg();
        PID_Reset(&s_rate_pid);
        PID_Reset(&s_angle_pid);
        app_say("OK gyro calibrated\r\n");
        return;
    }
    if (strcmp(tokens[0], "bench") == 0)
    {
        uint8_t enable;
        const boat_params_t *p = PARAM_Get();

        if (count >= 2U)
        {
            /* 同时接受 on/off、1/0、true/false（原 STM32 版只认数字，
             * 上位机发 "bench on" 会被 atoi 解析成 0 —— 反而关掉台架模式，这里修掉） */
            if ((strcmp(tokens[1], "on") == 0) || (strcmp(tokens[1], "1") == 0) ||
                (strcmp(tokens[1], "true") == 0))
            {
                enable = 1U;
            }
            else if ((strcmp(tokens[1], "off") == 0) || (strcmp(tokens[1], "0") == 0) ||
                     (strcmp(tokens[1], "false") == 0))
            {
                enable = 0U;
            }
            else
            {
                enable = (uint8_t)(atoi(tokens[1]) != 0);
            }
        }
        else
        {
            /* 不带参数：切换 */
            enable = (uint8_t)(s_status.state != APP_STATE_BENCH);
        }

        if (enable != 0U)
        {
            s_bench_throttle_us = p->out_thr_idle_us;
            s_bench_rudder_us = p->out_rud_center_us;
            s_bench_last_cmd_ms = millis();
            app_set_state(APP_STATE_BENCH);
            app_output_idle();
            app_say("OK bench on: use 'thr <us>' / 'rud <us>', idle after 1s\r\n");
        }
        else
        {
            app_output_idle();
            app_set_state(APP_STATE_WAIT_ARM);
            app_say("OK bench off\r\n");
        }
        return;
    }
    if ((strcmp(tokens[0], "thr") == 0) || (strcmp(tokens[0], "rud") == 0))
    {
        int value_us;

        if (s_status.state != APP_STATE_BENCH)
        {
            app_say("ERR bench mode required (bench on)\r\n");
            return;
        }
        if (count < 2U)
        {
            app_say("ERR usage: thr <us> / rud <us>\r\n");
            return;
        }

        value_us = atoi(tokens[1]);
        if (value_us < (int)APP_PWM_OUT_MIN_US)
        {
            value_us = (int)APP_PWM_OUT_MIN_US;
        }
        if (value_us > (int)APP_PWM_OUT_MAX_US)
        {
            value_us = (int)APP_PWM_OUT_MAX_US;
        }

        if (strcmp(tokens[0], "thr") == 0)
        {
            s_bench_throttle_us = (uint16_t)value_us;
        }
        else
        {
            s_bench_rudder_us = (uint16_t)value_us;
        }
        s_bench_last_cmd_ms = millis();
        LINK_Printf("OK %s=%dus\r\n", tokens[0], value_us);
        return;
    }
    if (strcmp(tokens[0], "stop") == 0)
    {
        APP_EmergencyStop();
        app_say("OK stopped (idle output)\r\n");
        return;
    }
    if (strcmp(tokens[0], "reset") == 0)
    {
        app_say("OK resetting\r\n");
        delay(50); /* 等这一帧发完，方便上位机看到 */
        ESP.restart();
        return;
    }
    if (strcmp(tokens[0], "hb") == 0)
    {
        /* 心跳：既维持调参模式，又回一帧实时状态给上位机（格式与 STM32 版一致） */
        char frame[160];

        if (TELEM_BuildHB(frame, sizeof(frame)) > 0)
        {
            app_say(frame);
        }
        return;
    }
    if (strcmp(tokens[0], "tlm") == 0)
    {
        /* 立即回一帧扩展遥测（发给所有链路，方便多端同时看） */
        char frame[APP_TX_FRAME_MAX];

        if (TELEM_BuildTLM(frame, sizeof(frame)) > 0)
        {
            app_say(frame);
        }
        return;
    }
    if (strcmp(tokens[0], "imu") == 0)
    {
        /* 会改动传感器表/配置的子命令必须在未解锁时执行：
         * 重新扫描会让控制环连续几拍拿不到新数据（try-lock 跳过），
         * 解锁状态下做这件事等于让船"盲飞"几十毫秒，和 cal 一样要求先 stop。 */
        if ((count >= 2U) &&
            ((strcmp(tokens[1], "scan") == 0) || (strcmp(tokens[1], "auto") == 0) ||
             (strcmp(tokens[1], "add") == 0) || (strcmp(tokens[1], "del") == 0)))
        {
            if (s_status.armed != 0U)
            {
                app_say("ERR imu: disarm first (stop) before changing sensors\r\n");
                return;
            }
        }

        if (count < 2U)
        {
            app_print_imu_frame();
            app_print_imu_detail();
            LINK_Printf("OK imu (fuse=%u kf=%u manual=%u)\r\n",
                        (unsigned)ATT_GetFusionMode(), (unsigned)ATT_IsKalmanActive(),
                        (unsigned)IMU_GetManualCount());
            return;
        }
        if (strcmp(tokens[1], "scan") == 0)
        {
            (void)IMU_Scan();
            app_print_imu_frame();
            app_print_imu_detail();
            app_say("OK imu scan\r\n");
            return;
        }
        if (strcmp(tokens[1], "auto") == 0)
        {
            IMU_ClearManual();
            app_print_imu_frame();
            app_print_imu_detail();
            app_say("OK imu auto\r\n");
            return;
        }
        if (strcmp(tokens[1], "add") == 0)
        {
            imu_bus_t bus;
            uint8_t pin = 0U;
            imu_type_t type;

            if (count < 5U)
            {
                app_say("ERR imu: usage 'imu add i2c|spi <addr|cs> <type>'\r\n");
                return;
            }
            if (strcmp(tokens[2], "i2c") == 0)
            {
                bus = IMU_BUS_I2C;
            }
            else if (strcmp(tokens[2], "spi") == 0)
            {
                bus = IMU_BUS_SPI;
            }
            else
            {
                app_say("ERR imu: bus must be i2c|spi\r\n");
                return;
            }
            if (bus == IMU_BUS_I2C)
            {
                if (app_parse_i2c_addr(tokens[3], &pin) == 0U)
                {
                    app_say("ERR imu: bad i2c address (try 0x6a / 6a / 106)\r\n");
                    return;
                }
            }
            else
            {
                if (app_parse_gpio(tokens[3], &pin) == 0U)
                {
                    app_say("ERR imu: bad cs gpio\r\n");
                    return;
                }
                /* 这几个脚做 CS 会出事：6~11 是 SPI Flash，1/3 是串口，34~39 只能输入 */
                if (((pin >= 6U) && (pin <= 11U)) || (pin <= 3U) || (pin >= 34U))
                {
                    app_say("ERR imu: cs gpio not usable (avoid 0-3, 6-11, 34-39)\r\n");
                    return;
                }
            }
            type = IMU_TypeFromName(tokens[4]);
            if (type == IMU_TYPE_NONE)
            {
                app_say("ERR imu: unknown type (mpu6050|mpu6500|mpu9250|lsm6ds3|lsm6ds3trc)\r\n");
                return;
            }
            if (IMU_AddManual(bus, pin, type) == 0U)
            {
                app_say("ERR imu: table full\r\n");
                return;
            }
            app_print_imu_frame();
            app_print_imu_detail();
            app_say("OK imu add\r\n");
            return;
        }
        if (strcmp(tokens[1], "del") == 0)
        {
            uint8_t index;

            if (count < 3U)
            {
                app_say("ERR imu: usage 'imu del <index>'\r\n");
                return;
            }
            index = (uint8_t)atoi(tokens[2]);
            if (IMU_RemoveManual(index) == 0U)
            {
                app_say("ERR imu: index out of range\r\n");
                return;
            }
            app_print_imu_frame();
            app_print_imu_detail();
            app_say("OK imu del\r\n");
            return;
        }
        if (strcmp(tokens[1], "info") == 0)
        {
            uint8_t index;

            if (count < 3U)
            {
                app_say("ERR imu: usage 'imu info <index>'\r\n");
                return;
            }
            index = (uint8_t)atoi(tokens[2]);
            app_print_imu_one(index);
            return;
        }
        app_say("ERR imu: usage 'imu [scan|auto|add|del|info]'\r\n");
        return;
    }
    if (strcmp(tokens[0], "net") == 0)
    {
        app_print_net();
        return;
    }
    if (strcmp(tokens[0], "wifi") == 0)
    {
        if (count < 2U)
        {
            app_print_net();
            return;
        }

        if (strcmp(tokens[1], "on") == 0)
        {
            NET_SetEnabled(1U);
            app_say("OK wifi on\r\n");
            return;
        }
        if (strcmp(tokens[1], "off") == 0)
        {
            NET_SetEnabled(0U);
            app_say("OK wifi off\r\n");
            return;
        }
        if (strcmp(tokens[1], "status") == 0)
        {
            app_print_net();
            return;
        }

        /* wifi <ssid> <pass>：保存并重连（SSID/密码不能含空格） */
        if (count < 3U)
        {
            app_say("ERR usage: wifi <ssid> <pass> | wifi on|off|status\r\n");
            return;
        }
        NET_SaveCredentials(tokens[1], tokens[2]);
        LINK_Printf("OK wifi saved ssid=%s (connecting...)\r\n", tokens[1]);
        return;
    }
    if (strcmp(tokens[0], "ble") == 0)
    {
        if (count < 2U)
        {
            LINK_Printf("OK ble %s\r\n", BLE_StateName());
            return;
        }
        if ((strcmp(tokens[1], "on") == 0) || (strcmp(tokens[1], "1") == 0))
        {
            BLE_SetEnabled(1U);
            LINK_Printf("OK ble on (%s)\r\n", BLE_StateName());
        }
        else if ((strcmp(tokens[1], "off") == 0) || (strcmp(tokens[1], "0") == 0))
        {
            BLE_SetEnabled(0U);
            app_say("OK ble off\r\n");
        }
        else
        {
            LINK_Printf("OK ble %s\r\n", BLE_StateName());
        }
        return;
    }
    if (strcmp(tokens[0], "telem") == 0)
    {
        float hz;

        if (count < 2U)
        {
            LINK_Printf("OK telem=%.1fHz\r\n", (double)PARAM_Get()->telem_hz);
            return;
        }
        if (strcmp(tokens[1], "on") == 0)
        {
            hz = APP_DEFAULT_TELEM_HZ;
        }
        else if (strcmp(tokens[1], "off") == 0)
        {
            hz = 0.0f;
        }
        else
        {
            hz = app_parse_float(tokens[1]);
        }

        (void)PARAM_SetByName("telemhz", hz);
        /* 串口默认不订阅遥测；显式 telem on/<hz> 时顺便打开，符合"我要看数据"的直觉 */
        if (hz > 0.0f)
        {
            LINK_SetSinkTelem(0, 1U);
        }
        else
        {
            LINK_SetSinkTelem(0, 0U);
        }
        LINK_Printf("OK telem=%.1fHz\r\n", (double)PARAM_Get()->telem_hz);
        return;
    }
    if (strcmp(tokens[0], "udpb") == 0)
    {
        if (count < 2U)
        {
            LINK_Printf("OK udpb %s\r\n", (NET_UdpIsEnabled() != 0U) ? "on" : "off");
            return;
        }
        NET_UdpSetEnabled((uint8_t)(strcmp(tokens[1], "off") != 0 &&
                                    strcmp(tokens[1], "0") != 0));
        LINK_Printf("OK udpb %s\r\n", (NET_UdpIsEnabled() != 0U) ? "on" : "off");
        return;
    }
    if (strcmp(tokens[0], "hello") == 0)
    {
        LINK_Printf("$READY,%u,%s,%u,esp32\r\n", (unsigned)APP_PROTOCOL_VERSION, APP_FW_VERSION,
                    (unsigned)PARAM_Count());
        app_say("OK hello\r\n");
        return;
    }
    if (strcmp(tokens[0], "bye") == 0)
    {
        app_host_exit_tuning("host bye");
        return;
    }
    if (strcmp(tokens[0], "get") == 0)
    {
        float value;
        char number[16];

        if ((count < 2U) || (PARAM_GetByName(tokens[1], &value) != 0))
        {
            app_say("ERR usage: get <name>\r\n");
            return;
        }
        app_format_float(number, (uint16_t)sizeof(number), value, 3U);
        LINK_Printf("OK %s=%s\r\n", tokens[1], number);
        return;
    }
    if (strcmp(tokens[0], "set") == 0)
    {
        float value;
        char number[16];

        if (count < 3U)
        {
            app_say("ERR usage: set <name> <value>\r\n");
            return;
        }
        if (PARAM_SetByName(tokens[1], app_parse_float(tokens[2])) != 0)
        {
            LINK_Printf("ERR unknown param: %s\r\n", tokens[1]);
            return;
        }
        /* 回读实际生效值（设备会按参数表限幅） */
        if (PARAM_GetByName(tokens[1], &value) != 0)
        {
            app_say("ERR param readback failed\r\n");
            return;
        }
        app_format_float(number, (uint16_t)sizeof(number), value, 3U);
        LINK_Printf("OK %s=%s\r\n", tokens[1], number);
        return;
    }

    /* 通用参数设置：<参数名> <数值>，参数名来自 parameters 描述表 */
    if (count >= 2U)
    {
        float value = app_parse_float(tokens[1]);

        if (PARAM_SetByName(tokens[0], value) == 0)
        {
            char number[16];

            app_format_float(number, (uint16_t)sizeof(number), value, 3U);
            LINK_Printf("OK %s=%s\r\n", tokens[0], number);
            return;
        }
    }

    LINK_Printf("ERR unknown command: %s (try 'help')\r\n", tokens[0]);
}

static void app_console_task(void)
{
    uint8_t handled = 0U;

    while ((handled < (uint8_t)APP_CONSOLE_BURST) &&
           (LINK_PollLine(s_console_line, (uint16_t)sizeof(s_console_line)) != 0U))
    {
        /* 收到任何一行数据都算"上位机在线"：旧数据会进入/维持调参模式 */
        app_host_notify_rx();
        app_console_handle(s_console_line);
        handled++;
    }
}

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

void APP_Init(void)
{
    /* 0. 状态灯：初始化期间常亮 */
    pinMode(APP_PIN_LED, OUTPUT);
    app_led_write(1U);

    /* 1. 时基（姿态解算与调度都依赖它） */
    SYS_TIME_Init();

    /* 2. 执行器先进入安全态：上电瞬间不允许出现宽脉冲/满油门 */
    PWM_OUTPUT_Init();
    PWM_OUTPUT_SetIdle();

    /* 3. 参数与 PID：先 NVS 初始化，再尝试载入上次保存的参数（没有有效数据就用出厂默认） */
    PARAM_Init();
    PARAM_STORE_Init();
    (void)PARAM_STORE_Load();
    PID_Init(&s_rate_pid, APP_DEFAULT_RATE_KP, APP_DEFAULT_RATE_KI, APP_DEFAULT_RATE_KD,
             -(float)APP_DEFAULT_OUT_RUD_HALF_US, (float)APP_DEFAULT_OUT_RUD_HALF_US);
    PID_Init(&s_angle_pid, APP_DEFAULT_ANGLE_KP, APP_DEFAULT_ANGLE_KI, APP_DEFAULT_ANGLE_KD,
             -APP_DEFAULT_MAX_YAW_RATE, APP_DEFAULT_MAX_YAW_RATE);
    app_apply_params();

    /* 4. 接收机输入（RMT）。信号有效性要等捕获到第一帧才算，这里先置 0 */
    (void)PWM_INPUT_Init();
    s_status.rc_valid = 0U;

    /* 5. I2C + 姿态传感器（含上电零偏校准，约 0.4s，要求船体静止） */
    Wire.begin(APP_PIN_I2C_SDA, APP_PIN_I2C_SCL, (uint32_t)APP_IMU_I2C_HZ);
    Wire.setTimeOut(APP_IMU_I2C_TIMEOUT_MS);
    s_status.sensor_ok = ATT_Init();

    /* 6. 链路层（串口 sink）——必须在 Serial.begin() 之后 */
    LINK_Init();

    /* 7. 网络与 BLE（都是非阻塞启动：WiFi 在后台连，BLE 初始化约 100ms） */
    (void)NET_Init();
#if (APP_NET_BLE_ENABLE_DEFAULT != 0)
    (void)BLE_Init();
#endif

    /* 8. 遥测模块与调度基准 */
    TELEM_Init();
    s_led_last_ms = millis();
    s_rc_low_since_ms = s_led_last_ms;
    s_params_dirty = 0U;
    s_params_change_ms = s_led_last_ms;
    s_host_tuning = 0U;
    s_host_last_rx_ms = s_led_last_ms;
    s_status.state = APP_STATE_INIT;
    s_status.armed = 0U;
    s_status.host_tuning = 0U;
    s_status.out_throttle_us = PARAM_Get()->out_thr_idle_us;
    s_status.out_rudder_us = PARAM_Get()->out_rud_center_us;
    s_status.loop_period_us = APP_LOOP_PERIOD_US;

    /* 9. 自检信息 */
    if (s_status.sensor_ok != 0U)
    {
        app_say("\r\nESP32BoatControl ready. type 'help'\r\n");
        if (PARAM_STORE_GetInfo()->loaded != 0U)
        {
            app_say("params: loaded from nvs (power-cycle safe)\r\n");
        }
        else
        {
            app_say("params: defaults (no valid param blob in nvs)\r\n");
        }
        LINK_Printf("fw=%s params=%u imu=%u (fuse=%u kf=%u)\r\n", APP_FW_VERSION,
                    (unsigned)PARAM_Count(), (unsigned)ATT_GetSensorCount(),
                    (unsigned)ATT_GetFusionMode(), (unsigned)ATT_IsKalmanActive());
        app_print_imu_detail();
        app_set_state(APP_STATE_WAIT_ARM);
    }
    else
    {
        app_say("\r\nERR: no IMU detected. i2c: SDA=GPIO21 SCL=GPIO22; spi: SCK=18 MISO=19 "
                "MOSI=23 CS=4/13. Use 'imu scan' or 'imu add ...'\r\n");
        app_set_state(APP_STATE_SENSOR_FAULT);
    }

    if (PWM_INPUT_IsReady() == 0U)
    {
        app_say("ERR: RMT init failed for RC input (GPIO32/GPIO33)\r\n");
    }

    app_led_write(0U);
}

void APP_Update(void)
{
    uint32_t now_ms = millis();

    /* ---- 链路收发：串口字节 -> 行；网络/BLE 的字节已由各自回调进队列 ---- */
    LINK_Task();
    app_console_task();

    /* ---- 网络与 BLE 状态机（WiFi 连接、TCP 客户端的接受/收发/清理） ---- */
    NET_Task();
    BLE_Task();

    /* ---- 参数自动保存 / 调参模式心跳超时 / 状态灯 ---- */
    /* 参数改动后静默 APP_PARAM_SAVE_DELAY_MS 就自动写入 NVS（防抖，避免连续调参反复擦写） */
    if ((s_params_dirty != 0U) && (PARAM_Get()->autosave != 0U) &&
        ((uint32_t)(now_ms - s_params_change_ms) >= (uint32_t)APP_PARAM_SAVE_DELAY_MS))
    {
        s_params_dirty = 0U;
        if (PARAM_STORE_Save() != 0U)
        {
            app_say("OK params saved to nvs (autosave)\r\n");
        }
        else
        {
            app_say("ERR params save failed\r\n");
        }
    }

    app_host_task(now_ms);

    if ((uint32_t)(now_ms - s_led_last_ms) >= (uint32_t)APP_LED_PERIOD_MS)
    {
        s_led_last_ms = now_ms;
        app_led_task(now_ms);
    }
}

const app_status_t *APP_GetStatus(void)
{
    return &s_status;
}

void APP_GetStatusSnapshot(app_status_t *out)
{
    if (out == NULL)
    {
        return;
    }
    /* 结构体成员都是 <=32 位且对齐的标量，ESP32 上单条指令原子访问；
     * 可能出现"字段之间差一拍"的不一致，对遥测显示没有影响。 */
    *out = s_status;
}

const char *APP_StateName(app_state_t state)
{
    return app_state_to_name(state);
}

void APP_EmergencyStop(void)
{
    const boat_params_t *p = PARAM_Get();

    s_bench_throttle_us = p->out_thr_idle_us;
    s_bench_rudder_us = p->out_rud_center_us;
    s_bench_last_cmd_ms = millis();

    app_output_idle();

    if (s_status.state == APP_STATE_BENCH)
    {
        /* 台架模式下只回安全态，不退出台架模式 */
        return;
    }

    app_set_state(APP_STATE_WAIT_ARM);
}

uint8_t APP_IsHostTuning(void)
{
    return s_host_tuning;
}

uint32_t APP_GetLoopPeriodUs(void)
{
    return s_status.loop_period_us;
}

float APP_GetYawTargetDeg(void)
{
    return s_yaw_target_deg;
}
