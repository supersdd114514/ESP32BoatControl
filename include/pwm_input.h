/**
 * @file    pwm_input.h
 * @brief   接收机 PWM 信号输入 API（两路，ESP32 用 RMT 硬件采样）。
 *
 * 实现原理
 * --------
 *  ESP32 没有 STM32 那种"输入捕获"定时器外设，但有更合适的 **RMT（Remote Control
 *  Transceiver）**：它按 1MHz 时钟对输入波形逐段测量高/低电平宽度，测量结果由 DMA
 *  直接写进环形缓冲，**全程不占用 CPU、不受 WiFi/BLE 中断抖动影响**。
 *
 *  典型 50Hz 接收机波形：每帧 = 高电平 1000~2000us + 低电平补足 20ms。
 *  RMT 关闭"帧结束"判定（idle > 5ms）后，每帧会给我们一条记录：
 *      level0=1, duration0=<脉宽>, level1=0, duration1=<低电平时间>
 *  因此脉宽就是 duration0，周期就是 duration0+duration1。
 *
 *  与 STM32 版的区别：STM32 是在捕获中断里做合理性检查；
 *  这里在 PWM_INPUT_Task() 里批量取数并检查（200Hz 调用一次，延迟 ≤5ms，
 *  对 50Hz 的遥控信号完全够用，且不会在中断里做浮点/长判断）。
 *
 * 失效检测
 * --------
 * 每路通道记录最后一次成功捕获的时间，超过 APP_RC_STALE_MS 没有更新
 * （或捕获值超出有效范围被丢弃）就判定为"信号丢失"，由上层做失效保护。
 */
#ifndef PWM_INPUT_H
#define PWM_INPUT_H

#include <stdint.h>

/** 接收机输入通道（顺序需与 app_config.h 中 APP_RC_CH_* 保持一致） */
typedef enum
{
    PWM_INPUT_CH_RC1 = 0, /**< 接收机通道1，GPIO32 / RMT CH0（默认映射为油门） */
    PWM_INPUT_CH_RC2 = 1, /**< 接收机通道2，GPIO33 / RMT CH1（默认映射为方向舵） */
    PWM_INPUT_CH_COUNT = 2
} pwm_input_channel_t;

/** 单通道快照（供串口遥测/状态查询使用，一次性读取避免撕裂） */
typedef struct
{
    uint16_t pulse_us;       /**< 高电平脉宽(us)，1000~2000 为有效摇杆范围 */
    uint16_t period_us;      /**< 信号周期(us)，50Hz 时约 20000 */
    uint32_t update_count;   /**< 累计成功捕获次数 */
    uint32_t last_update_ms; /**< 最后一次成功捕获的系统时间(ms) */
    uint8_t valid;           /**< 1 = 信号有效；0 = 丢失/尚未捕获 */
} pwm_input_info_t;

/** 初始化两路 RMT 接收（含内部下拉、毛刺滤波、帧结束判定），失败返回 0 */
uint8_t PWM_INPUT_Init(void);

/** 周期性调用（建议每个控制周期一次）：取走 RMT 数据并按给定超时更新失效标志 */
void PWM_INPUT_Task(uint16_t stale_timeout_ms);

/** 读取脉宽(us)；信号丢失时返回最后一次有效值 */
uint16_t PWM_INPUT_GetPulseUs(pwm_input_channel_t channel);

/** 读取周期(us) */
uint16_t PWM_INPUT_GetPeriodUs(pwm_input_channel_t channel);

/** 该通道信号是否有效 */
uint8_t PWM_INPUT_IsValid(pwm_input_channel_t channel);

/** 两路信号是否同时有效 */
uint8_t PWM_INPUT_IsAllValid(void);

/** 读取通道快照 */
void PWM_INPUT_GetInfo(pwm_input_channel_t channel, pwm_input_info_t *info);

/** 模块是否初始化成功 */
uint8_t PWM_INPUT_IsReady(void);

#endif /* PWM_INPUT_H */
