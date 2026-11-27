/**
 * @file    attitude.cpp
 * @brief   姿态解算：多 IMU 融合（互补滤波 / 卡尔曼）+ 读数后处理。
 *
 * 数据流（每个控制周期）
 * ---------------------
 *   IMU_Poll()                      逐传感器读原始值 → gyro_dps / accel_g
 *      │
 *      ├─ 逐传感器：一阶低通(imulpf) → 减零偏 → 死区(imudz)
 *      │
 *      ├─ 陀螺：等权平均 → 融合角速度（多传感器降噪 √N）
 *      ├─ 加速度计：每个传感器算 roll/pitch 角度，剔除模长异常者后取平均
 *      │
 *      └─ 融合：1 个传感器/互补模式 → 互补滤波
 *                ≥2 个传感器/强制卡尔曼 → 每轴 2 状态卡尔曼
 *
 * 为什么多传感器要先平均再进卡尔曼
 * -------------------------------
 *  卡尔曼的观测更新需要"一个测量值 + 它的噪声方差"。N 个同型传感器独立测同一个角度，
 *  等权平均后的噪声方差是单个的 1/N，所以直接把 `R/n` 填进滤波器就等价于
 *  "先做逆方差加权融合，再更新卡尔曼"——数学上一致，实现却简单得多，
 *  也不会因为某个传感器偶尔跳变把整个滤波器带偏（模长异常者已被剔除）。
 *
 * 关于零偏
 * --------
 *  每个传感器在 `cal` 时各自校准零偏（装机方向不同、器件个体差异都在这里吸收）。
 *  卡尔曼里的 bias 状态只负责"校准之后剩下的慢漂移"，两者分量不同、互不冲突。
 */
#include "attitude.h"
#include "app_config.h"
#include "imu.h"
#include "sys_time.h"

#include <Arduino.h>
#include <math.h>
#include <string.h>

/** 弧度转角度（Arduino.h 里已有 RAD_TO_DEG，这里用带前缀的名字避免重定义告警） */
#define ATT_RAD_TO_DEG      (57.2957795131f)

/* -------------------------------------------------------------------------- */
/* 卡尔曼滤波器（单轴：角度 + 陀螺零偏）                                       */
/* -------------------------------------------------------------------------- */

typedef struct
{
    float angle;  /**< 角度估计 (°) */
    float bias;   /**< 陀螺零偏估计 (°/s) */
    float p00;    /**< 协方差 P[0][0] */
    float p01;    /**< 协方差 P[0][1] */
    float p10;    /**< 协方差 P[1][0] */
    float p11;    /**< 协方差 P[1][1] */
    uint8_t init; /**< 是否已用第一个测量初始化 */
} kf_axis_t;

/** 轴索引：0 = roll，1 = pitch */
#define KF_AXIS_ROLL    (0)
#define KF_AXIS_PITCH   (1)

static kf_axis_t s_kf[2];

/* 融合参数（由参数表驱动，运行时可变） */
static uint8_t s_fuse_mode = (uint8_t)APP_DEFAULT_FUSE_MODE;
static float s_q_angle = APP_DEFAULT_KF_Q_ANGLE;
static float s_q_bias = APP_DEFAULT_KF_Q_BIAS;
static float s_r_meas = APP_DEFAULT_KF_R;
static uint8_t s_kalman_active;

/* -------------------------------------------------------------------------- */
/* 模块状态                                                                    */
/* -------------------------------------------------------------------------- */

static attitude_state_t s_att;
static uint32_t s_last_sample_us;  /* 上一次成功采样的时间戳 */
static uint32_t s_error_count;     /* 连续"一个都读不到"的周期数 */
static uint8_t s_initialized;
static uint8_t s_slot_seen;        /* 上一次看到的槽位数（变化时重置滤波器状态） */

/* 读数后处理：软件低通 + 陀螺死区（参数表驱动，默认 30Hz / 0.05dps） */
static float s_lpf_hz = APP_DEFAULT_IMU_LPF_HZ;
static float s_deadzone_dps = APP_DEFAULT_IMU_DEADZONE_DPS;
static float s_gyro_lpf[IMU_MAX_SENSORS][3];  /* 每传感器独立的低通状态 */
static float s_accel_lpf[IMU_MAX_SENSORS][3];
static uint8_t s_lpf_ready[IMU_MAX_SENSORS];

/* -------------------------------------------------------------------------- */
/* 小工具                                                                      */
/* -------------------------------------------------------------------------- */

/** 把角度折算到 [-180, 180) */
static float att_wrap_deg(float angle)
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

/** 重置一个轴的卡尔曼（用当前测量值作为初值，避免上电后慢慢收敛） */
static void kf_reset(kf_axis_t *kf, float angle_deg)
{
    kf->angle = angle_deg;
    kf->bias = 0.0f;
    /* 初始协方差：角度不确定度 10°，零偏不确定度 1°/s，给滤波器一个合理的起点 */
    kf->p00 = 100.0f;
    kf->p01 = 0.0f;
    kf->p10 = 0.0f;
    kf->p11 = 1.0f;
    kf->init = 1U;
}

/**
 * @brief 单轴卡尔曼：陀螺做预测，加速度计角度做观测
 * @param kf       滤波器
 * @param meas     观测角度 (°)；has_meas=0 时忽略
 * @param gyro     该轴角速度 (°/s，已扣校准零偏)
 * @param dt       周期 (s)
 * @param has_meas 参与观测的传感器个数；0 = 本轮没有可信的加速度计观测
 * @return 角度估计 (°)
 */
static float kf_update(kf_axis_t *kf, float meas, float gyro, float dt, uint8_t has_meas)
{
    float rate;

    if (kf->init == 0U)
    {
        kf_reset(kf, (has_meas != 0U) ? meas : 0.0f);
        return kf->angle;
    }

    /* ---- 预测 ---- */
    rate = gyro - kf->bias;
    kf->angle += dt * rate;
    kf->p00 += dt * (dt * kf->p11 - kf->p01 - kf->p10 + s_q_angle);
    kf->p01 -= dt * kf->p11;
    kf->p10 -= dt * kf->p11;
    kf->p11 += s_q_bias * dt;

    /* ---- 观测更新 ---- */
    if (has_meas != 0U)
    {
        float r = s_r_meas / (float)has_meas;
        float y;
        float s;

        if (r < 0.01f)
        {
            r = 0.01f; /* 防御：R 不能为 0，否则增益发散 */
        }
        y = meas - kf->angle;
        s = kf->p00 + r;
        if (s > 1.0e-6f)
        {
            float k0 = kf->p00 / s;
            float k1 = kf->p10 / s;
            float p00 = kf->p00;
            float p01 = kf->p01;

            kf->angle += k0 * y;
            kf->bias += k1 * y;
            kf->p00 = p00 - k0 * p00;
            kf->p01 = p01 - k0 * p01;
            kf->p10 = kf->p10 - k1 * p00;
            kf->p11 = kf->p11 - k1 * p01;
        }
    }

    return kf->angle;
}

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

uint8_t ATT_Init(void)
{
    memset(&s_att, 0, sizeof(s_att));
    memset(s_gyro_lpf, 0, sizeof(s_gyro_lpf));
    memset(s_accel_lpf, 0, sizeof(s_accel_lpf));
    memset(s_lpf_ready, 0, sizeof(s_lpf_ready));
    memset(s_kf, 0, sizeof(s_kf));
    s_slot_seen = 0U;

    /* 1. 探测/配置所有 IMU（自动或手工配置） */
    if (IMU_Init() == 0U)
    {
        s_att.ready = 0U;
        s_att.sensor_count = 0U;
        s_initialized = 0U;
        return 0U;
    }

    /* 2. 逐传感器零偏校准（要求静止） */
    IMU_Calibrate(APP_IMU_CALIB_SAMPLES);

    s_last_sample_us = SYS_TIME_Micros();
    s_error_count = 0U;
    s_att.ready = 1U;
    s_att.sensor_count = IMU_GetActiveCount();
    s_slot_seen = IMU_GetSlotCount();
    s_initialized = 1U;

    return 1U;
}

void ATT_SetFilter(float lpf_hz, float deadzone_dps)
{
    s_lpf_hz = (lpf_hz > 0.0f) ? lpf_hz : 0.0f;
    s_deadzone_dps = (deadzone_dps > 0.0f) ? deadzone_dps : 0.0f;
    /* 截止频率变化时保留滤波状态，避免输出跳变；死区不需要状态 */
}

void ATT_SetFusion(uint8_t mode, float q_angle, float q_bias, float r_meas)
{
    uint8_t new_mode = (mode > 2U) ? 2U : mode;
    uint8_t was_kalman = s_kalman_active;

    s_fuse_mode = new_mode;
    s_q_angle = (q_angle > 0.0f) ? q_angle : APP_DEFAULT_KF_Q_ANGLE;
    s_q_bias = (q_bias > 0.0f) ? q_bias : APP_DEFAULT_KF_Q_BIAS;
    s_r_meas = (r_meas > 0.1f) ? r_meas : APP_DEFAULT_KF_R;

    /* 模式切换时把卡尔曼重置，避免用旧模式的协方差继续跑 */
    if ((was_kalman != 0U) && (new_mode == 0U))
    {
        memset(s_kf, 0, sizeof(s_kf));
    }
}

uint8_t ATT_GetFusionMode(void)
{
    return s_fuse_mode;
}

uint8_t ATT_IsKalmanActive(void)
{
    return s_kalman_active;
}

uint8_t ATT_GetSensorCount(void)
{
    return IMU_GetActiveCount();
}

uint8_t ATT_Update(void)
{
    uint32_t now_us;
    float dt;
    uint8_t ok_count;
    uint8_t slot_count;
    uint8_t index;
    uint8_t n_gyro = 0U;
    uint8_t n_accel = 0U;
    float sum_gyro[3] = {0.0f, 0.0f, 0.0f};
    float sum_accel[3] = {0.0f, 0.0f, 0.0f};
    float sum_roll = 0.0f;
    float sum_pitch = 0.0f;
    float fused_gyro[3];
    float roll_meas = 0.0f;
    float pitch_meas = 0.0f;

    if (s_initialized == 0U)
    {
        return 0U;
    }

    now_us = SYS_TIME_Micros();
    dt = SYS_TIME_DeltaSeconds(s_last_sample_us, now_us);

    ok_count = IMU_Poll();
    if (ok_count == 0U)
    {
        s_error_count++;
        s_att.error_count++;
        s_att.sensor_count = 0U;
        if (s_error_count > (uint32_t)APP_IMU_ERROR_LIMIT)
        {
            s_att.ready = 0U; /* 连续失败：判定所有传感器异常 */
        }
        return 0U;
    }

    /* 只有在成功拿到数据后才读槽位数：`imu scan` 期间槽位数会短暂变化，
     * 提前读会误判"传感器列表变了"而白白重置滤波器 */
    slot_count = IMU_GetSlotCount();
    if (slot_count != s_slot_seen)
    {
        memset(s_gyro_lpf, 0, sizeof(s_gyro_lpf));
        memset(s_accel_lpf, 0, sizeof(s_accel_lpf));
        memset(s_lpf_ready, 0, sizeof(s_lpf_ready));
        memset(s_kf, 0, sizeof(s_kf));
        s_slot_seen = slot_count;
    }

    s_error_count = 0U;
    s_att.ready = 1U;
    s_last_sample_us = now_us;
    s_att.sensor_count = ok_count;

    /* dt 限幅：防止首帧或因阻塞造成的异常大 dt 把积分/滤波带飞 */
    if (dt < 0.0005f)
    {
        dt = 0.0005f;
    }
    else if (dt > 0.05f)
    {
        dt = 0.05f;
    }

    /* ---- 1. 逐传感器后处理：低通 → 扣零偏 → 死区 ---- */
    for (index = 0U; index < slot_count; index++)
    {
        const imu_sensor_t *sensor = IMU_GetSensor(index);
        float alpha = 1.0f;
        float accel_norm;
        float roll_acc;
        float pitch_acc;
        uint8_t axis;

        if ((sensor == NULL) || (sensor->ok == 0U) || (sensor->present == 0U))
        {
            continue;
        }

        /* 一阶低通 y = a*y + (1-a)*x，a = exp(-2*pi*fc*dt)（与原实现一致） */
        if (s_lpf_hz > 0.0f)
        {
            alpha = 1.0f - expf(-6.2831853f * s_lpf_hz * dt);
            if (alpha < 0.0f)
            {
                alpha = 0.0f;
            }
            else if (alpha > 1.0f)
            {
                alpha = 1.0f;
            }
        }

        if (s_lpf_ready[index] == 0U)
        {
            for (axis = 0U; axis < 3U; axis++)
            {
                s_gyro_lpf[index][axis] = sensor->gyro_dps[axis];
                s_accel_lpf[index][axis] = sensor->accel_g[axis];
            }
            s_lpf_ready[index] = 1U;
        }
        else if (s_lpf_hz > 0.0f)
        {
            for (axis = 0U; axis < 3U; axis++)
            {
                s_gyro_lpf[index][axis] += alpha * (sensor->gyro_dps[axis] - s_gyro_lpf[index][axis]);
                s_accel_lpf[index][axis] += alpha * (sensor->accel_g[axis] - s_accel_lpf[index][axis]);
            }
        }
        else
        {
            for (axis = 0U; axis < 3U; axis++)
            {
                s_gyro_lpf[index][axis] = sensor->gyro_dps[axis];
                s_accel_lpf[index][axis] = sensor->accel_g[axis];
            }
        }

        /* 陀螺：扣零偏 + 死区，然后累加（等权平均在循环外做） */
        for (axis = 0U; axis < 3U; axis++)
        {
            float value = s_gyro_lpf[index][axis] - sensor->bias_dps[axis];

            if (fabsf(value) < s_deadzone_dps)
            {
                value = 0.0f;
            }
            sum_gyro[axis] += value;
            sum_accel[axis] += s_accel_lpf[index][axis];
        }
        n_gyro++;

        /* 加速度计：模长必须在合理区间才当作重力观测（剧烈震动/饱和时剔除） */
        accel_norm = sqrtf((s_accel_lpf[index][0] * s_accel_lpf[index][0]) +
                           (s_accel_lpf[index][1] * s_accel_lpf[index][1]) +
                           (s_accel_lpf[index][2] * s_accel_lpf[index][2]));

        if ((accel_norm >= APP_IMU_ACCEL_NORM_MIN) && (accel_norm <= APP_IMU_ACCEL_NORM_MAX))
        {
            float horizontal = sqrtf((s_accel_lpf[index][1] * s_accel_lpf[index][1]) +
                                     (s_accel_lpf[index][2] * s_accel_lpf[index][2]));

            roll_acc = APP_ACCEL_ROLL_SIGN *
                       atan2f(s_accel_lpf[index][1], s_accel_lpf[index][2]) * ATT_RAD_TO_DEG;
            pitch_acc = APP_ACCEL_PITCH_SIGN *
                        atan2f(-s_accel_lpf[index][0], horizontal) * ATT_RAD_TO_DEG;

            sum_roll += roll_acc;
            sum_pitch += pitch_acc;
            n_accel++;
        }
    }

    if (n_gyro == 0U)
    {
        /* 读到了数据但没有可用的陀螺（理论上不会发生），保守地不更新姿态 */
        return 0U;
    }

    fused_gyro[0] = sum_gyro[0] / (float)n_gyro;
    fused_gyro[1] = sum_gyro[1] / (float)n_gyro;
    fused_gyro[2] = sum_gyro[2] / (float)n_gyro;

    s_att.gyro_dps[0] = fused_gyro[0];
    s_att.gyro_dps[1] = fused_gyro[1];
    s_att.gyro_dps[2] = fused_gyro[2];
    /* 加速度只用于显示/诊断，同样取所有可用传感器的平均值 */
    s_att.accel_g[0] = sum_accel[0] / (float)n_gyro;
    s_att.accel_g[1] = sum_accel[1] / (float)n_gyro;
    s_att.accel_g[2] = sum_accel[2] / (float)n_gyro;

    if (n_accel > 0U)
    {
        roll_meas = sum_roll / (float)n_accel;
        pitch_meas = sum_pitch / (float)n_accel;
    }

    /* ---- 2. 偏航角速度：按安装方向修正后积分 ---- */
    s_att.yaw_rate_dps = fused_gyro[2] * APP_GYRO_YAW_SIGN;
    s_att.yaw_deg = att_wrap_deg(s_att.yaw_deg + s_att.yaw_rate_dps * dt);

    /* ---- 3. roll/pitch：互补滤波 或 卡尔曼 ---- */
    s_kalman_active = ((s_fuse_mode == 2U) ||
                       ((s_fuse_mode == 1U) && (n_gyro >= 2U)))
                          ? 1U
                          : 0U;

    if (s_kalman_active != 0U)
    {
        s_att.roll_deg = kf_update(&s_kf[KF_AXIS_ROLL], roll_meas, fused_gyro[0], dt, n_accel);
        s_att.pitch_deg = kf_update(&s_kf[KF_AXIS_PITCH], pitch_meas, fused_gyro[1], dt, n_accel);
    }
    else
    {
        /* 互补滤波：与原 STM32 版完全一致的递推式（单传感器时行为不变） */
        if (n_accel > 0U)
        {
            s_att.roll_deg = APP_ATT_COMP_ALPHA * (s_att.roll_deg + fused_gyro[0] * dt) +
                             (1.0f - APP_ATT_COMP_ALPHA) * roll_meas;
            s_att.pitch_deg = APP_ATT_COMP_ALPHA * (s_att.pitch_deg + fused_gyro[1] * dt) +
                              (1.0f - APP_ATT_COMP_ALPHA) * pitch_meas;
        }
        else
        {
            /* 暂时没有可信的重力观测：只靠陀螺积分，等加速度计恢复 */
            s_att.roll_deg += fused_gyro[0] * dt;
            s_att.pitch_deg += fused_gyro[1] * dt;
        }
        /* 切回互补模式后清掉卡尔曼状态，下次进卡尔曼时重新初始化 */
        memset(s_kf, 0, sizeof(s_kf));
    }

    s_att.kalman = s_kalman_active;
    return 1U;
}

void ATT_CalibrateGyro(uint16_t samples)
{
    IMU_Calibrate(samples);

    /* 校准期间船体静止，把航向与姿态角一并复位，滤波器重新初始化 */
    s_att.yaw_deg = 0.0f;
    s_att.roll_deg = 0.0f;
    s_att.pitch_deg = 0.0f;
    memset(s_kf, 0, sizeof(s_kf));
    memset(s_lpf_ready, 0, sizeof(s_lpf_ready));
}

void ATT_ResetYaw(float yaw_deg)
{
    s_att.yaw_deg = att_wrap_deg(yaw_deg);
}

float ATT_GetYawRateDps(void)
{
    return s_att.yaw_rate_dps;
}

float ATT_GetYawDeg(void)
{
    return s_att.yaw_deg;
}

float ATT_GetRollDeg(void)
{
    return s_att.roll_deg;
}

float ATT_GetPitchDeg(void)
{
    return s_att.pitch_deg;
}

uint8_t ATT_IsReady(void)
{
    return s_att.ready;
}

const attitude_state_t *ATT_GetState(void)
{
    return &s_att;
}
