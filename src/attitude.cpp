/**
 * @file    attitude.cpp
 * @brief   MPU6050 姿态解算：突发读取、量程配置、零偏校准、航向积分与互补滤波。
 *
 * 实现说明（与 STM32 版算法一致，只换了底层总线）
 * ----------------------------------------------
 *  - 初始化：MPU6050_Init() 完成 WHO_AM_I 自检与唤醒，并按 app_config.h 的量程/
 *    滤波/采样率写寄存器（±2000°/s，急转不饱和）；
 *  - 读取：一次 14 字节突发读（加速度 6 + 温度 2 + 陀螺 6），保证三轴同一时刻采样；
 *  - 读数后处理：先软件一阶低通（imulpf，默认 30Hz）-> 再扣零偏 -> 最后做死区
 *    （imudz，默认 0.05°/s），顺序不能反，否则死区会被滤波"抹平"；
 *  - 航向角：Z 轴角速度积分，没有磁力计所以会缓慢漂移（见 attitude.h 说明）。
 */
#include "attitude.h"
#include "app_config.h"
#include "mpu6050.h"
#include "sys_time.h"

#include <Arduino.h>
#include <Wire.h>
#include <math.h>
#include <string.h>

/* Arduino.h 里已经定义了 RAD_TO_DEG，这里用带前缀的常量避免宏重定义告警 */
#define ATT_RAD_TO_DEG       (57.2957795131f)

static attitude_state_t s_att;
static float s_gyro_bias_raw[3];   /* 陀螺零偏（原始 LSB），校准时更新 */
static uint32_t s_last_sample_us;  /* 上一次成功采样的时间戳 */
static uint32_t s_error_count;     /* 连续 I2C 失败计数 */
static uint8_t s_initialized;

/* 读数后处理：软件低通 + 陀螺死区（参数表驱动，默认 30Hz / 0.05dps） */
static float s_lpf_hz = APP_DEFAULT_IMU_LPF_HZ;
static float s_deadzone_dps = APP_DEFAULT_IMU_DEADZONE_DPS;
static float s_gyro_lpf[3];        /* 陀螺低通状态 */
static float s_accel_lpf[3];       /* 加速度低通状态 */
static uint8_t s_lpf_ready;        /* 首次采样时用原始值初始化滤波状态 */

/* -------------------------------------------------------------------------- */
/* 内部小工具                                                                  */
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

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

uint8_t ATT_Init(void)
{
    memset(&s_att, 0, sizeof(s_att));
    memset(s_gyro_bias_raw, 0, sizeof(s_gyro_bias_raw));
    memset(s_gyro_lpf, 0, sizeof(s_gyro_lpf));
    memset(s_accel_lpf, 0, sizeof(s_accel_lpf));
    s_lpf_ready = 0U;

    /* 1. 自检 + 唤醒 + 量程/采样率/滤波（具体写哪些寄存器见 mpu6050.cpp） */
    if (MPU6050_Init(Wire, (uint8_t)APP_IMU_I2C_ADDR) == 0U)
    {
        s_att.ready = 0U;
        s_initialized = 0U;
        return 0U;
    }

    /* 2. 零偏校准（要求静止） */
    ATT_CalibrateGyro(APP_IMU_CALIB_SAMPLES);

    s_last_sample_us = SYS_TIME_Micros();
    s_error_count = 0U;
    s_att.ready = 1U;
    s_initialized = 1U;

    return 1U;
}

void ATT_SetFilter(float lpf_hz, float deadzone_dps)
{
    s_lpf_hz = (lpf_hz > 0.0f) ? lpf_hz : 0.0f;
    s_deadzone_dps = (deadzone_dps > 0.0f) ? deadzone_dps : 0.0f;
    /* 截止频率变化时保留滤波状态，避免输出跳变；死区不需要状态 */
}

uint8_t ATT_Update(void)
{
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    uint32_t now_us;
    float dt;
    float roll_acc;
    float pitch_acc;
    float accel_norm;

    if (s_initialized == 0U)
    {
        return 0U;
    }

    now_us = SYS_TIME_Micros();
    dt = SYS_TIME_DeltaSeconds(s_last_sample_us, now_us);

    if (MPU6050_ReadRaw(accel_raw, gyro_raw) == 0U)
    {
        s_error_count++;
        s_att.error_count++;
        if (s_error_count > APP_IMU_ERROR_LIMIT)
        {
            s_att.ready = 0U; /* 连续失败：判定传感器异常 */
        }
        return 0U;
    }

    s_error_count = 0U;
    s_att.ready = 1U;
    s_last_sample_us = now_us;

    /* dt 限幅：防止首帧或因阻塞造成的异常大 dt 把积分/滤波带飞 */
    if (dt < 0.0005f)
    {
        dt = 0.0005f;
    }
    else if (dt > 0.05f)
    {
        dt = 0.05f;
    }

    /* ---- 原始值换算（陀螺先不减零偏：先低通、再减零偏+死区，避免死区被滤波"抹平"） ---- */
    s_att.accel_g[0] = (float)accel_raw[0] / APP_ACCEL_LSB_PER_G;
    s_att.accel_g[1] = (float)accel_raw[1] / APP_ACCEL_LSB_PER_G;
    s_att.accel_g[2] = (float)accel_raw[2] / APP_ACCEL_LSB_PER_G;

    s_att.gyro_dps[0] = (float)gyro_raw[0] / APP_GYRO_LSB_PER_DPS;
    s_att.gyro_dps[1] = (float)gyro_raw[1] / APP_GYRO_LSB_PER_DPS;
    s_att.gyro_dps[2] = (float)gyro_raw[2] / APP_GYRO_LSB_PER_DPS;

    /* ---- 读数软件低通（默认 30Hz，参数 imulpf 可关/可调） ---- */
    {
        uint8_t axis;
        float alpha = 1.0f;

        if (s_lpf_hz > 0.0f)
        {
            /* 一阶低通 y = a*y + (1-a)*x，a = exp(-2*pi*fc*dt) */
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

        if (s_lpf_ready == 0U)
        {
            /* 首帧用原始值初始化滤波状态，避免从 0 开始的过渡 */
            for (axis = 0U; axis < 3U; axis++)
            {
                s_gyro_lpf[axis] = s_att.gyro_dps[axis];
                s_accel_lpf[axis] = s_att.accel_g[axis];
            }
            s_lpf_ready = 1U;
        }
        else if (s_lpf_hz > 0.0f)
        {
            for (axis = 0U; axis < 3U; axis++)
            {
                s_gyro_lpf[axis] += alpha * (s_att.gyro_dps[axis] - s_gyro_lpf[axis]);
                s_accel_lpf[axis] += alpha * (s_att.accel_g[axis] - s_accel_lpf[axis]);
            }
        }
        else
        {
            /* 低通关闭：直通 */
            for (axis = 0U; axis < 3U; axis++)
            {
                s_gyro_lpf[axis] = s_att.gyro_dps[axis];
                s_accel_lpf[axis] = s_att.accel_g[axis];
            }
        }

        for (axis = 0U; axis < 3U; axis++)
        {
            s_att.gyro_dps[axis] = s_gyro_lpf[axis];
            s_att.accel_g[axis] = s_accel_lpf[axis];
        }
    }

    /* ---- 扣除陀螺零偏 + 读数死区（|角速度| < imudz 视为 0） ---- */
    {
        uint8_t axis;

        for (axis = 0U; axis < 3U; axis++)
        {
            float value = s_att.gyro_dps[axis] - (s_gyro_bias_raw[axis] / APP_GYRO_LSB_PER_DPS);

            if (fabsf(value) < s_deadzone_dps)
            {
                value = 0.0f;
            }
            s_att.gyro_dps[axis] = value;
        }
    }

    /* ---- 偏航角速度：按安装方向修正后供控制环使用 ---- */
    s_att.yaw_rate_dps = s_att.gyro_dps[2] * APP_GYRO_YAW_SIGN;

    /* ---- 航向角：角速度积分（无磁力计，长时漂移无法避免） ---- */
    s_att.yaw_deg = att_wrap_deg(s_att.yaw_deg + s_att.yaw_rate_dps * dt);

    /* ---- 横滚/俯仰：加速度计角度 + 陀螺积分做互补滤波 ---- */
    accel_norm = sqrtf((s_att.accel_g[1] * s_att.accel_g[1]) +
                       (s_att.accel_g[2] * s_att.accel_g[2]));
    roll_acc = APP_ACCEL_ROLL_SIGN * atan2f(s_att.accel_g[1], s_att.accel_g[2]) * ATT_RAD_TO_DEG;
    pitch_acc = APP_ACCEL_PITCH_SIGN * atan2f(-s_att.accel_g[0], accel_norm) * ATT_RAD_TO_DEG;

    s_att.roll_deg = APP_ATT_COMP_ALPHA * (s_att.roll_deg + s_att.gyro_dps[0] * dt) +
                     (1.0f - APP_ATT_COMP_ALPHA) * roll_acc;
    s_att.pitch_deg = APP_ATT_COMP_ALPHA * (s_att.pitch_deg + s_att.gyro_dps[1] * dt) +
                      (1.0f - APP_ATT_COMP_ALPHA) * pitch_acc;

    return 1U;
}

void ATT_CalibrateGyro(uint16_t samples)
{
    float sum_raw[3] = {0.0f, 0.0f, 0.0f};
    int16_t accel_raw[3];
    int16_t gyro_raw[3];
    uint16_t got = 0U;
    uint16_t i;

    if (samples == 0U)
    {
        samples = 1U;
    }

    for (i = 0U; i < samples; i++)
    {
        if (MPU6050_ReadRaw(accel_raw, gyro_raw) != 0U)
        {
            sum_raw[0] += (float)gyro_raw[0];
            sum_raw[1] += (float)gyro_raw[1];
            sum_raw[2] += (float)gyro_raw[2];
            got++;
        }
        delay(APP_IMU_CALIB_DELAY_MS);
    }

    if (got > 0U)
    {
        s_gyro_bias_raw[0] = sum_raw[0] / (float)got;
        s_gyro_bias_raw[1] = sum_raw[1] / (float)got;
        s_gyro_bias_raw[2] = sum_raw[2] / (float)got;
    }

    /* 校准期间船体静止，把航向与姿态角一并复位 */
    s_att.yaw_deg = 0.0f;
    s_att.roll_deg = 0.0f;
    s_att.pitch_deg = 0.0f;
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
