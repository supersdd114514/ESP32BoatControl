/**
 * @file    pwm_output.cpp
 * @brief   基于 LEDC 的两路 50Hz 执行器 PWM 输出（替代 STM32 的 TIM2）。
 *
 * LEDC 配置
 * ---------
 *  - 50Hz 载波，16 位占空比分辨率：20ms / 65536 ≈ 0.3us，比航模舵机的
 *    死区（通常 1~2us）细得多，控制精度足够；
 *  - 占空比换算：duty = pulse_us / 20000 * 65536，与脉宽严格线性；
 *  - LEDC 是纯硬件外设，控制环只写寄存器，不占 CPU、不怕 WiFi/BLE 抢占。
 *
 * 与 STM32 版的差异
 * -----------------
 *  STM32 版把比较值直接当微秒写进 CCR（1MHz 时基）；LEDC 没有"微秒寄存器"，
 *  所以这里换算成占空比，对外接口仍然只暴露"脉宽 us"，上层代码零改动。
 */
#include "pwm_output.h"
#include "app_config.h"

#include <Arduino.h>

/** 当前生效脉宽（us），便于回读与调试 */
static uint16_t s_pulse_us[PWM_OUTPUT_CH_COUNT] = {0U, 0U};
static uint8_t s_ready = 0U;

/* -------------------------------------------------------------------------- */
/* 内部函数                                                                    */
/* -------------------------------------------------------------------------- */

/** 把脉宽(us)换算成 LEDC 占空比（0 ~ 2^RES-1） */
static uint32_t pwm_output_us_to_duty(uint16_t pulse_us)
{
    const uint32_t full_scale = (1UL << APP_LEDC_RES_BITS); /* 65536 */
    uint32_t duty = ((uint32_t)pulse_us * full_scale) / APP_PWM_OUT_PERIOD_US;

    /* 占空比上限留 1 个 LSB，避免 100% 占空比让某些舵机误判为丢信号 */
    if (duty >= (full_scale - 1UL))
    {
        duty = full_scale - 1UL;
    }
    return duty;
}

/** 更新一路输出并记录生效值 */
static void pwm_output_apply(pwm_output_channel_t channel, uint16_t pulse_us)
{
    uint8_t ledc_ch;

    if (channel >= PWM_OUTPUT_CH_COUNT)
    {
        return;
    }

    /* 限幅到硬件允许的脉宽范围 */
    if (pulse_us < APP_PWM_OUT_MIN_US)
    {
        pulse_us = APP_PWM_OUT_MIN_US;
    }
    else if (pulse_us > APP_PWM_OUT_MAX_US)
    {
        pulse_us = APP_PWM_OUT_MAX_US;
    }

    ledc_ch = (channel == PWM_OUTPUT_CH_THROTTLE) ? (uint8_t)APP_LEDC_CH_THROTTLE
                                                  : (uint8_t)APP_LEDC_CH_RUDDER;
    ledcWrite(ledc_ch, pwm_output_us_to_duty(pulse_us));
    s_pulse_us[channel] = pulse_us;
}

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

void PWM_OUTPUT_Init(void)
{
    uint32_t throttle_duty;
    uint32_t rudder_duty;

    /* 1. 两个通道都配成 50Hz / 16 位 */
    (void)ledcSetup(APP_LEDC_CH_THROTTLE, APP_LEDC_BASE_FREQ_HZ, APP_LEDC_RES_BITS);
    (void)ledcSetup(APP_LEDC_CH_RUDDER, APP_LEDC_BASE_FREQ_HZ, APP_LEDC_RES_BITS);
    ledcAttachPin(APP_PIN_OUT_THROTTLE, APP_LEDC_CH_THROTTLE);
    ledcAttachPin(APP_PIN_OUT_RUDDER, APP_LEDC_CH_RUDDER);

    /* 2. 先把占空比写成安全态，再启动输出序列（避免上电瞬间的宽脉冲/满油门） */
    throttle_duty = pwm_output_us_to_duty(APP_DEFAULT_OUT_THR_IDLE_US);
    rudder_duty = pwm_output_us_to_duty(APP_DEFAULT_OUT_RUD_CENTER_US);
    ledcWrite(APP_LEDC_CH_THROTTLE, throttle_duty);
    ledcWrite(APP_LEDC_CH_RUDDER, rudder_duty);

    s_pulse_us[PWM_OUTPUT_CH_THROTTLE] = APP_DEFAULT_OUT_THR_IDLE_US;
    s_pulse_us[PWM_OUTPUT_CH_RUDDER] = APP_DEFAULT_OUT_RUD_CENTER_US;
    s_ready = 1U;
}

void PWM_OUTPUT_SetPulseUs(pwm_output_channel_t channel, uint16_t pulse_us)
{
    if (channel >= PWM_OUTPUT_CH_COUNT)
    {
        return;
    }
    pwm_output_apply(channel, pulse_us);
}

void PWM_OUTPUT_SetPulseUsF(pwm_output_channel_t channel, float pulse_us)
{
    /* 四舍五入后交给整型接口做限幅 */
    float rounded = (pulse_us >= 0.0f) ? (pulse_us + 0.5f) : (pulse_us - 0.5f);
    PWM_OUTPUT_SetPulseUs(channel, (uint16_t)rounded);
}

uint16_t PWM_OUTPUT_GetPulseUs(pwm_output_channel_t channel)
{
    if (channel >= PWM_OUTPUT_CH_COUNT)
    {
        return 0U;
    }
    return s_pulse_us[channel];
}

void PWM_OUTPUT_WriteBothUs(uint16_t throttle_us, uint16_t rudder_us)
{
    /* 两路紧挨着写，中间不会插进其它逻辑，保证同一控制周期内生效 */
    pwm_output_apply(PWM_OUTPUT_CH_THROTTLE, throttle_us);
    pwm_output_apply(PWM_OUTPUT_CH_RUDDER, rudder_us);
}

void PWM_OUTPUT_SetIdle(void)
{
    PWM_OUTPUT_WriteBothUs(APP_DEFAULT_OUT_THR_IDLE_US, APP_DEFAULT_OUT_RUD_CENTER_US);
}

uint8_t PWM_OUTPUT_IsReady(void)
{
    return s_ready;
}
