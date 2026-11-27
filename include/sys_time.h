/**
 * @file    sys_time.h
 * @brief   微秒级时基（ESP32 版）：直接封装 esp_timer_get_time()。
 *
 * 与 STM32 版的区别
 * -----------------
 *  STM32 版自己读 Cortex-M3 的 DWT->CYCCNT（72MHz，59.6s 回绕）；
 *  ESP32 有 64 位硬件定时器 esp_timer_get_time()（1us 分辨率、不会回绕），
 *  这里把它截成 uint32_t 以沿用"无符号差值自动处理回绕"的旧代码习惯
 *  （71.6 分钟回绕一次，差值运算永远正确）。
 *  需要长时间绝对时间（比如遥测里的 uptime）请直接用 SYS_TIME_UptimeSeconds()。
 */
#ifndef SYS_TIME_H
#define SYS_TIME_H

#include <stdint.h>

/** 初始化（ESP32 上无需配置，保留空实现以兼容旧调用点） */
void SYS_TIME_Init(void);

/** 返回上电以来的微秒数（uint32_t，71.6 分钟回绕；仅用于差值计算） */
uint32_t SYS_TIME_Micros(void);

/** 返回上电以来的毫秒数（uint32_t，49.7 天回绕） */
uint32_t SYS_TIME_Millis(void);

/** 上电以来的秒数（64 位，不会回绕；遥测 uptime 用） */
uint32_t SYS_TIME_UptimeSeconds(void);

/** 计算两个微秒时间戳之间的秒数差（自动处理回绕） */
float SYS_TIME_DeltaSeconds(uint32_t prev_us, uint32_t now_us);

/** 判断是否已经超过给定间隔（自动处理回绕） */
uint8_t SYS_TIME_ElapsedUs(uint32_t prev_us, uint32_t now_us, uint32_t interval_us);

#endif /* SYS_TIME_H */
