/**
 * @file    telemetry.h
 * @brief   遥测帧组装与主动推送（ESP32 新增模块）。
 *
 * 设计
 * ----
 *  - 遥测跑在 **core0 的独立任务**（优先级最低），只读状态快照，绝不影响 core1 的
 *    200Hz 控制环；
 *  - 每个周期发两帧：`$HB`（**字段与 STM32 版完全一致**，旧地面站直接能用）
 *    + `$TLM`（key=value 扩展帧，含横滚/俯仰/期望角速度/RSSI/堆内存/控制周期）；
 *  - 只发给"订阅了遥测"的链路：TCP 客户端与 BLE 默认订阅，
 *    串口默认不订阅（保持即插即调，不主动刷屏），可以用 `telem on` 打开；
 *  - 频率由参数 `telemhz` 决定（0 = 关闭主动推送，仍可用 `hb` / `tlm` 查询）。
 *
 * 状态快照的一致性
 * ----------------
 *  控制任务写状态结构体，遥测任务读；用"序号锁"（seqlock）检测读写冲突，
 *  冲突就重读一次，避免读到半新半旧的值（比如油门是新的、姿态是旧的）。
 */
#ifndef TELEMETRY_H
#define TELEMETRY_H

#include <stddef.h>
#include <stdint.h>

/** 初始化（只清统计量，任务由 main.cpp 创建） */
void TELEM_Init(void);

/**
 * @brief 遥测任务主体（core0，FreeRTOS 任务）
 * @note  main.cpp 里用 xTaskCreatePinnedToCore(..., 0) 创建
 */
void TELEM_Task(void *arg);

/** 立即发一帧 `$HB` + `$TLM`（tlm 命令用；不看频率设置） */
void TELEM_SendNow(void);

/**
 * @brief 只组帧不发送：$HB（与 STM32 版 15 字段完全一致）
 * @return 写入的字符数（<=0 表示失败）
 */
int TELEM_BuildHB(char *buf, size_t size);

/**
 * @brief 只组帧不发送：$TLM（key=value 扩展遥测）
 * @return 写入的字符数（<=0 表示失败）
 */
int TELEM_BuildTLM(char *buf, size_t size);

/**
 * @brief 只组帧不发送：$IMU（传感器列表 + 融合状态，`imu` 命令应答用）
 * @return 写入的字符数（<=0 表示失败）
 */
int TELEM_BuildIMU(char *buf, size_t size);

/** 已发送的遥测帧数（统计） */
uint32_t TELEM_FrameCount(void);

#endif /* TELEMETRY_H */
