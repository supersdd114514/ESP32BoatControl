/**
 * @file    sys_time.cpp
 * @brief   微秒时基实现（ESP32：esp_timer_get_time，64 位硬件定时器）。
 */
#include "sys_time.h"

#include <esp_timer.h>

void SYS_TIME_Init(void)
{
    /* ESP32 的 esp_timer 在开机时已由 IDF 初始化，这里无需额外配置。
     * 保留函数是为了让上层初始化顺序与 STM32 版保持一致（SYS_TIME_Init 先于定时器/姿态）。 */
}

uint32_t SYS_TIME_Micros(void)
{
    /* 64 位 -> 32 位截断：调用方一律用 (now - prev) 的无符号差值，回绕自动正确 */
    return (uint32_t)esp_timer_get_time();
}

uint32_t SYS_TIME_Millis(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000);
}

uint32_t SYS_TIME_UptimeSeconds(void)
{
    return (uint32_t)(esp_timer_get_time() / 1000000);
}

float SYS_TIME_DeltaSeconds(uint32_t prev_us, uint32_t now_us)
{
    return (float)(uint32_t)(now_us - prev_us) * 1.0e-6f;
}

uint8_t SYS_TIME_ElapsedUs(uint32_t prev_us, uint32_t now_us, uint32_t interval_us)
{
    return ((uint32_t)(now_us - prev_us) >= interval_us) ? 1U : 0U;
}
