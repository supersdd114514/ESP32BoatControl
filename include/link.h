/**
 * @file    link.h
 * @brief   统一链路层：把"USB 串口 / WiFi-TCP / BLE-NUS / UDP"抽象成同一套
 *          行协议接口，上层（app.c）完全不用知道数据是从哪根线进来的。
 *
 * 结构
 * ----
 *        ┌────────────┐  命令行（ASCII，'\n' 结尾）
 *  串口 ─┤            ├──► LINK_SubmitLine() ──► FreeRTOS 队列 ──► APP_Update() 取走解析
 *  TCP  ─┤  行组装器  │
 *  BLE  ─┤            │
 *        └────────────┘
 *        LINK_Send()/LINK_SendTelemetry() ──► 广播给所有已注册的 sink（写回各链路）
 *
 * 两条发送通道的区别
 * ------------------
 *  - LINK_Send()：**命令应答**，发给所有可用 sink（谁问都能看到结果，方便多端监控）；
 *  - LINK_SendTelemetry()：**遥测帧**，只发给"订阅了遥测"的 sink。
 *    串口 sink 默认不订阅（保持 STM32 版"即插即调、不主动刷屏"的行为，
 *    旧版地面站可以原封不动继续用）；TCP/BLE sink 一连接就订阅。
 *
 * 线程模型
 * --------
 *  - 网络事件任务（WiFi/BT 协议栈）会调用 LINK_SubmitLine()/LINK_FeedBytes()；
 *  - 控制任务（core1）只读状态，不碰链路；
 *  - 遥测任务（core0）调用 LINK_SendTelemetry()；
 *  - 所有 sink 写操作由 s_tx_mutex 串行化，保证一帧不会被两条线程交叠。
 */
#ifndef LINK_H
#define LINK_H

#include <stddef.h>
#include <stdint.h>

#include "app_config.h"

/** 一个 sink 最多 6 个（串口/TCP/UDP/BLE + 预留） */
#define LINK_MAX_SINKS          (6)
/** 接收命令行队列深度（每条命令最多 APP_UART_LINE_MAX 字节） */
#define LINK_RX_QUEUE_DEPTH     (12)

/** sink 写回调：把一整帧（已含 \r\n）写到某个物理链路 */
typedef void (*link_write_fn)(const char *text, void *ctx);

/** 行组装器：每个字节流一份（串口 / 每个 TCP 客户端 / BLE 各一份），互不干扰 */
typedef struct
{
    char buf[APP_UART_LINE_MAX];
    uint16_t len;
} link_line_asm_t;

/** 初始化（建队列/互斥量 + 注册串口 sink）。必须在 Serial.begin() 之后调用 */
void LINK_Init(void);

/** 主循环周期调用：把串口收到的字节送给行组装器 */
void LINK_Task(void);

/**
 * @brief 取出一条完整命令行（已去掉 CR/LF）
 * @return 1 = 取到一行；0 = 暂无
 */
uint8_t LINK_PollLine(char *line, uint16_t size);

/**
 * @brief 提交一条完整命令行（任意线程/任务可调用，内部进队列）
 * @return 1 = 入队成功；0 = 队列满（丢弃）
 */
uint8_t LINK_SubmitLine(const char *line);

/** 行组装：喂一个字节，遇到 CR/LF 自动提交整行 */
void LINK_FeedByte(link_line_asm_t *asmr, char ch);

/** 行组装：喂一段字节（TCP/BLE 收到什么喂什么） */
void LINK_FeedBytes(link_line_asm_t *asmr, const uint8_t *data, size_t len);

/**
 * @brief 注册一个发送 sink
 * @param write_fn       写回调
 * @param ctx            回调上下文（可为 NULL）
 * @param telem_default  默认是否订阅遥测
 * @return sink 编号（>=0）；-1 = 已满
 */
int LINK_AddSink(link_write_fn write_fn, void *ctx, uint8_t telem_default);

/** 打开/关闭某个 sink 的遥测订阅（越界忽略） */
void LINK_SetSinkTelem(int id, uint8_t on);

/** 读取某个 sink 的遥测订阅状态 */
uint8_t LINK_GetSinkTelem(int id);

/** 命令应答：广播到所有 sink */
void LINK_Send(const char *text);

/** 格式化命令应答（内部 vsnprintf 到栈上，超长截断） */
void LINK_Printf(const char *format, ...);

/** 遥测帧：只广播给订阅了遥测的 sink */
void LINK_SendTelemetry(const char *text);

/** 是否有任一 sink 订阅了遥测（遥测任务可据此跳过组帧，省 CPU） */
uint8_t LINK_AnyTelemSink(void);

/** 已注册的 sink 数量 */
int LINK_SinkCount(void);

/** 累计发出的行数（调试/统计用） */
uint32_t LINK_TxLines(void);

/** 累计收到的命令行数 */
uint32_t LINK_RxLines(void);

#endif /* LINK_H */
