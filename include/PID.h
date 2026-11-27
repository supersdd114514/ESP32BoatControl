/**
 * @file    PID.h
 * @brief   通用位置式 PID 控制器（浮点、抗积分饱和、微分作用于测量值）。
 *
 * 特性（与 STM32 版完全一致，控制律移植不改行为）
 * ------------------------------------------------
 *  - 微分作用于"测量值"而不是误差，避免目标值阶跃时产生微分冲击；
 *  - 微分项带一阶低通，抑制陀螺/角度噪声被放大；
 *  - 条件积分抗饱和：输出已饱和且本次积分会让饱和更严重时，暂停积分；
 *  - 输出限幅 + 积分限幅（可选）；
 *  - 提供角度环专用接口 PID_UpdateAngle()，自动把误差折算到 [-180,180)，
 *    用于航向角这种存在周期性的输入。
 *
 * 典型用法
 * --------
 * @code
 * PID_t pid;
 * PID_Init(&pid, 2.5f, 0.8f, 0.0f, -500.0f, 500.0f);
 * float out = PID_Update(&pid, 0.0f, gyro_z_dps, dt);   // 把角速度拉向 0
 * @endcode
 */
#ifndef PID_H
#define PID_H

#include <stdint.h>

typedef struct
{
    /* ---- 可调参数 ---- */
    float kp;                 /**< 比例系数 */
    float ki;                 /**< 积分系数（每秒） */
    float kd;                 /**< 微分系数 */
    float out_min;            /**< 输出下限 */
    float out_max;            /**< 输出上限 */
    float d_lpf_alpha;        /**< 微分低通系数 0~1，1 表示不滤波；建议 0.7~0.95 */
    float integral_min;       /**< 积分项限幅下限（同时用作抗饱和参考） */
    float integral_max;       /**< 积分项限幅上限 */

    /* ---- 内部状态 ---- */
    float integral;           /**< 积分累计量（已乘 ki） */
    float prev_meas;          /**< 上一次测量值 */
    float d_state;            /**< 微分低通状态 */
    float out;                /**< 上一次输出 */
    uint8_t initialized;      /**< 是否已有历史测量值 */
} PID_t;

/** 初始化 PID（积分限幅默认取输出限幅，微分低通默认 alpha=0.8） */
void PID_Init(PID_t *pid, float kp, float ki, float kd, float out_min, float out_max);

/** 在线修改三项增益（串口调参用） */
void PID_SetGains(PID_t *pid, float kp, float ki, float kd);

/** 修改输出限幅（只改输出范围，不再连带修改积分限幅） */
void PID_SetOutputLimits(PID_t *pid, float out_min, float out_max);

/** 修改积分项限幅（抗饱和 + 限幅积分；单位与输出一致） */
void PID_SetIntegralLimits(PID_t *pid, float integral_min, float integral_max);

/** 修改微分低通系数，范围 [0,1]，1 为不滤波 */
void PID_SetDerivativeFilter(PID_t *pid, float alpha);

/**
 * @brief 按截止频率设置微分低通（内部换算成一阶 IIR 系数 alpha）
 * @param pid       控制器实例
 * @param cutoff_hz 截止频率(Hz)；<= 0 表示关闭滤波（alpha = 1）
 * @param dt_s      控制周期(秒)，用于离散化，例如 200Hz 控制环传 0.005f
 * @note  alpha = exp(-2*pi*cutoff_hz*dt_s)，对应一阶低通 y = a*y + (1-a)*x
 */
void PID_SetDerivativeCutoff(PID_t *pid, float cutoff_hz, float dt_s);

/** 清空积分与微分状态（切换模式、解锁、失效保护时调用） */
void PID_Reset(PID_t *pid);

/**
 * @brief 执行一次 PID 运算
 * @param pid       控制器实例
 * @param setpoint  目标值（单位与 measured 一致）
 * @param measured  测量值
 * @param dt        距上次调用的时间，单位秒（建议 1ms~10ms）
 * @return 限幅后的输出
 */
float PID_Update(PID_t *pid, float setpoint, float measured, float dt);

/**
 * @brief 角度环专用：误差自动折算到 [-180,180)，避免 ±180° 处的绕圈
 * @note  setpoint 与 measured 均为角度(°)
 */
float PID_UpdateAngle(PID_t *pid, float setpoint_deg, float measured_deg, float dt);

/** 读取上一次输出 */
float PID_GetOutput(const PID_t *pid);

/** 读取当前积分量（调试/遥测用） */
float PID_GetIntegral(const PID_t *pid);

#endif /* PID_H */
