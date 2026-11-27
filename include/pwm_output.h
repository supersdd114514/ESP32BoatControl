/**
 * @file    pwm_output.h
 * @brief   执行器 PWM 输出 API（油门电调 + 方向舵机，50Hz，ESP32 用 LEDC）。
 *
 * 电气约定
 * --------
 *  - 输出 3.3V 电平、50Hz、脉宽 1000~2000us 的标准航模 PWM；
 *  - 油门通道：1000us = 停转/怠速（电调解锁后的最低油门）；
 *  - 方向舵通道：1500us = 机械中位。
 *
 * ⚠️ 电平：ESP32 输出只有 3.3V。绝大多数电调/舵机在 3.3V 信号下能正常识别，
 *    但少数老式电调要求 5V 逻辑；若出现"电机不启动/舵机不动作"，优先怀疑电平，
 *    解决办法是加一路 74HCT125（3.3V→5V 缓冲）或电平转换模块，不要直接把信号
 *    接到 5V 传感器上。
 *
 * 安全约定
 * --------
 *  - 本模块初始化完成后会**立即**输出"怠速 + 回中"，不会出现上电瞬间的宽脉冲；
 *  - 任何写入都会被限幅到 [1000, 2000]us，避免超行程打坏舵机/电调；
 *  - 需要紧急停止时调用 PWM_OUTPUT_SetIdle()。
 */
#ifndef PWM_OUTPUT_H
#define PWM_OUTPUT_H

#include <stdint.h>

/** 输出通道 */
typedef enum
{
    PWM_OUTPUT_CH_THROTTLE = 0, /**< 油门（GPIO25，LEDC CH0） */
    PWM_OUTPUT_CH_RUDDER = 1,   /**< 方向舵（GPIO26，LEDC CH1） */
    PWM_OUTPUT_CH_COUNT = 2
} pwm_output_channel_t;

/** 初始化：配置 LEDC 为 50Hz / 16 位，两路立即输出安全态 */
void PWM_OUTPUT_Init(void);

/**
 * @brief 设置指定通道的脉宽（单位 us，自动限幅到 1000~2000us）
 * @note  内部只写 LEDC 占空比寄存器，不做任何阻塞操作
 */
void PWM_OUTPUT_SetPulseUs(pwm_output_channel_t channel, uint16_t pulse_us);

/** 浮点版本，便于控制律直接输出（内部四舍五入后限幅） */
void PWM_OUTPUT_SetPulseUsF(pwm_output_channel_t channel, float pulse_us);

/** 读取当前生效的脉宽（us） */
uint16_t PWM_OUTPUT_GetPulseUs(pwm_output_channel_t channel);

/** 同时更新两路输出：控制环每个周期调用一次，保证油门/方向舵同相位生效 */
void PWM_OUTPUT_WriteBothUs(uint16_t throttle_us, uint16_t rudder_us);

/** 输出安全态：油门怠速、方向舵回中 */
void PWM_OUTPUT_SetIdle(void);

/** 获取模块是否已初始化成功 */
uint8_t PWM_OUTPUT_IsReady(void);

#endif /* PWM_OUTPUT_H */
