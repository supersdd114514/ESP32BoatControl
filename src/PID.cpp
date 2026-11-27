/**
 * @file    PID.cpp
 * @brief   通用位置式 PID 实现（含抗积分饱和与微分低通）。
 *
 * 移植说明：算法与 STM32 版逐行一致（位置式 + 条件积分 + 微分作用于测量值 +
 * 微分一阶低通 + 角度环绕处理），只把 C 文件改成 C++ 编译单元。
 */
#include "PID.h"

#include <math.h>
#include <stddef.h>

/* -------------------------------------------------------------------------- */
/* 内部小工具                                                                  */
/* -------------------------------------------------------------------------- */

static float pid_clampf(float value, float low, float high)
{
    if (value > high)
    {
        return high;
    }
    if (value < low)
    {
        return low;
    }
    return value;
}

/** 把角度折算到 [-180, 180) */
static float pid_wrap_deg(float angle)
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

void PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max)
{
    if (pid == NULL)
    {
        return;
    }

    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
    pid->out_min = out_min;
    pid->out_max = out_max;
    /* 积分项与输出同量纲，默认用输出限幅约束积分，防止积分饱和 */
    pid->integral_min = out_min;
    pid->integral_max = out_max;
    /* 微分默认轻度低通，抑制传感器噪声 */
    pid->d_lpf_alpha = 0.8f;

    PID_Reset(pid);
}

void PID_SetGains(PID_t *pid, float kp, float ki, float kd)
{
    if (pid == NULL)
    {
        return;
    }
    pid->kp = kp;
    pid->ki = ki;
    pid->kd = kd;
}

void PID_SetOutputLimits(PID_t *pid, float out_min, float out_max)
{
    if (pid == NULL)
    {
        return;
    }
    pid->out_min = out_min;
    pid->out_max = out_max;
    /* 积分限幅由 PID_SetIntegralLimits() 单独管理，这里只把已有积分夹到当前积分范围内 */
    pid->integral = pid_clampf(pid->integral, pid->integral_min, pid->integral_max);
    pid->out = pid_clampf(pid->out, pid->out_min, pid->out_max);
}

void PID_SetIntegralLimits(PID_t *pid, float integral_min, float integral_max)
{
    if (pid == NULL)
    {
        return;
    }
    pid->integral_min = integral_min;
    pid->integral_max = integral_max;
    pid->integral = pid_clampf(pid->integral, pid->integral_min, pid->integral_max);
}

void PID_SetDerivativeFilter(PID_t *pid, float alpha)
{
    if (pid == NULL)
    {
        return;
    }
    pid->d_lpf_alpha = pid_clampf(alpha, 0.0f, 1.0f);
}

void PID_SetDerivativeCutoff(PID_t *pid, float cutoff_hz, float dt_s)
{
    float alpha;

    if (pid == NULL)
    {
        return;
    }
    if ((cutoff_hz <= 0.0f) || (dt_s <= 0.0f))
    {
        /* 截止频率 <= 0：关闭微分低通（alpha = 1 即直通） */
        PID_SetDerivativeFilter(pid, 1.0f);
        return;
    }

    /* 一阶低通 y = a*y + (1-a)*x，用脉冲响应不变法 a = exp(-2*pi*fc*dt) */
    alpha = expf(-6.2831853f * cutoff_hz * dt_s);
    PID_SetDerivativeFilter(pid, alpha);
}

void PID_Reset(PID_t *pid)
{
    if (pid == NULL)
    {
        return;
    }
    pid->integral = 0.0f;
    pid->prev_meas = 0.0f;
    pid->d_state = 0.0f;
    pid->out = 0.0f;
    pid->initialized = 0U;
}

/** PID 核心运算：error 由调用者给出，微分作用于 measured */
static float pid_compute(PID_t *pid, float error, float measured, float dt)
{
    float p_term;
    float d_raw;
    float d_term;
    float integral_new;
    float output;

    if (dt <= 0.0f)
    {
        dt = 0.001f; /* 防御：dt 非法时按 1ms 处理，避免除零 */
    }

    /* ---- 比例项 ---- */
    p_term = pid->kp * error;

    /* ---- 微分项：作用于测量值，避免目标阶跃冲击；带一阶低通 ---- */
    d_raw = 0.0f;
    if (pid->initialized != 0U)
    {
        d_raw = -(measured - pid->prev_meas) / dt;
    }
    pid->d_state = pid->d_lpf_alpha * pid->d_state + (1.0f - pid->d_lpf_alpha) * d_raw;
    d_term = pid->kd * pid->d_state;
    pid->prev_meas = measured;
    pid->initialized = 1U;

    /* ---- 积分项 + 条件积分抗饱和 ---- */
    integral_new = pid->integral + pid->ki * error * dt;
    integral_new = pid_clampf(integral_new, pid->integral_min, pid->integral_max);

    output = p_term + integral_new + d_term;

    if (output > pid->out_max)
    {
        output = pid->out_max;
        /* 若本次积分仍在把输出往饱和方向推，撤销这次积分 */
        if ((pid->ki * error) > 0.0f)
        {
            integral_new = pid->integral;
        }
    }
    else if (output < pid->out_min)
    {
        output = pid->out_min;
        if ((pid->ki * error) < 0.0f)
        {
            integral_new = pid->integral;
        }
    }
    else
    {
        /* 输出未饱和，正常累积积分 */
    }

    pid->integral = integral_new;
    pid->out = output;

    return output;
}

float PID_Update(PID_t *pid, float setpoint, float measured, float dt)
{
    if (pid == NULL)
    {
        return 0.0f;
    }
    return pid_compute(pid, setpoint - measured, measured, dt);
}

float PID_UpdateAngle(PID_t *pid, float setpoint_deg, float measured_deg, float dt)
{
    if (pid == NULL)
    {
        return 0.0f;
    }
    /* 航向误差折算到 [-180,180)，避免在 ±180° 处绕远路 */
    return pid_compute(pid, pid_wrap_deg(setpoint_deg - measured_deg), measured_deg, dt);
}

float PID_GetOutput(const PID_t *pid)
{
    return (pid == NULL) ? 0.0f : pid->out;
}

float PID_GetIntegral(const PID_t *pid)
{
    return (pid == NULL) ? 0.0f : pid->integral;
}
