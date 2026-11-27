/**
 * @file    link.cpp
 * @brief   统一链路层实现：行组装、命令行队列、sink 广播。
 *
 * 为什么要有这一层
 * ----------------
 *  STM32 版只有一根 USB 串口，uart_debug.c 直接收发就行。ESP32 版同时有
 *  串口 / TCP / BLE 三条链路，如果让 app.c 自己判断"这行命令从哪来、结果发给谁"，
 *  控制逻辑会被传输细节污染。这里把"多路复用"做掉：app.c 依然只看到
 *  "读一行命令、打印一行结果"，与 STM32 版保持同样的心智模型。
 *
 * 并发注意
 * --------
 *  - 串口：只在主循环（loopTask, core1）里读；
 *  - TCP：在 loopTask 里由 NET_Task() 读（同一任务，无竞争）；
 *  - BLE：BT 协议栈任务回调里读 -> 必须用 LINK_FeedBytes()（内部只写自己那份组装器，
 *    最后 LINK_SubmitLine 进队列，FreeRTOS 队列本身线程安全）；
 *  - 发送：命令应答来自 loopTask，遥测来自 telemetry 任务 -> s_tx_mutex 串行化。
 */
#include "link.h"

#include <Arduino.h>
#include <stdarg.h>
#include <stdio.h>
#include <string.h>

#if defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#endif

/** 队列元素：一条命令行 */
typedef struct
{
    char text[APP_UART_LINE_MAX];
} link_rx_item_t;

/** sink 描述 */
typedef struct
{
    link_write_fn write_fn;
    void *ctx;
    volatile uint8_t telem;
    uint8_t used;
} link_sink_t;

static link_sink_t s_sinks[LINK_MAX_SINKS];
static int s_sink_count;

static QueueHandle_t s_rx_queue;
static SemaphoreHandle_t s_tx_mutex;

/** 串口自己的行组装器（只被 loopTask 使用） */
static link_line_asm_t s_serial_asm;

static uint32_t s_tx_lines;
static uint32_t s_rx_lines;

/* -------------------------------------------------------------------------- */
/* 内部工具                                                                    */
/* -------------------------------------------------------------------------- */

static void link_lock(void)
{
    if (s_tx_mutex != NULL)
    {
        (void)xSemaphoreTake(s_tx_mutex, portMAX_DELAY);
    }
}

static void link_unlock(void)
{
    if (s_tx_mutex != NULL)
    {
        (void)xSemaphoreGive(s_tx_mutex);
    }
}

/** 串口 sink 的写回调 */
static void link_serial_write(const char *text, void *ctx)
{
    (void)ctx;
    if (text == NULL)
    {
        return;
    }
    /* Serial.write 是带锁的，长度一次写完，不会与其它任务交叠 */
    Serial.write((const uint8_t *)text, strlen(text));
}

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

void LINK_Init(void)
{
    memset(s_sinks, 0, sizeof(s_sinks));
    memset(&s_serial_asm, 0, sizeof(s_serial_asm));
    s_sink_count = 0;
    s_tx_lines = 0U;
    s_rx_lines = 0U;

    s_rx_queue = xQueueCreate(LINK_RX_QUEUE_DEPTH, sizeof(link_rx_item_t));
    s_tx_mutex = xSemaphoreCreateMutex();

    /* 串口 sink：默认不订阅遥测（保持"即插即调"：不主动往串口刷数据） */
    (void)LINK_AddSink(link_serial_write, NULL, 0U);
}

void LINK_Task(void)
{
    /* 串口：非阻塞读，最多读一小段，避免大量数据把控制环拖住 */
    uint16_t budget = 128U;

    while ((budget-- > 0U) && (Serial.available() > 0))
    {
        int ch = Serial.read();
        if (ch < 0)
        {
            break;
        }
        LINK_FeedByte(&s_serial_asm, (char)ch);
    }
}

void LINK_FeedByte(link_line_asm_t *asmr, char ch)
{
    if (asmr == NULL)
    {
        return;
    }

    if ((ch == '\r') || (ch == '\n'))
    {
        if (asmr->len > 0U)
        {
            asmr->buf[asmr->len] = '\0';
            (void)LINK_SubmitLine(asmr->buf);
            asmr->len = 0U;
        }
        /* 连续换行：忽略空行 */
        return;
    }

    if ((ch == '\b') || (ch == 0x7F))
    {
        /* 支持退格，方便串口助手手工输入 */
        if (asmr->len > 0U)
        {
            asmr->len--;
        }
        return;
    }

    if (asmr->len < (uint16_t)(APP_UART_LINE_MAX - 1U))
    {
        asmr->buf[asmr->len++] = ch;
    }
    else
    {
        /* 超长：丢弃整行，避免后续命令错位 */
        asmr->len = 0U;
    }
}

void LINK_FeedBytes(link_line_asm_t *asmr, const uint8_t *data, size_t len)
{
    if ((asmr == NULL) || (data == NULL))
    {
        return;
    }
    for (size_t i = 0U; i < len; i++)
    {
        LINK_FeedByte(asmr, (char)data[i]);
    }
}

uint8_t LINK_SubmitLine(const char *line)
{
    link_rx_item_t item;

    if ((line == NULL) || (s_rx_queue == NULL))
    {
        return 0U;
    }
    if (line[0] == '\0')
    {
        return 0U;
    }

    memset(&item, 0, sizeof(item));
    strncpy(item.text, line, sizeof(item.text) - 1U);

    /* 不阻塞：网络/BLE 回调里绝不允许等待 */
    if (xQueueSend(s_rx_queue, &item, 0) != pdTRUE)
    {
        return 0U;
    }
    s_rx_lines++;
    return 1U;
}

uint8_t LINK_PollLine(char *line, uint16_t size)
{
    link_rx_item_t item;

    if ((line == NULL) || (size == 0U) || (s_rx_queue == NULL))
    {
        return 0U;
    }
    if (xQueueReceive(s_rx_queue, &item, 0) != pdTRUE)
    {
        return 0U;
    }

    strncpy(line, item.text, (size_t)(size - 1U));
    line[size - 1U] = '\0';
    return 1U;
}

int LINK_AddSink(link_write_fn write_fn, void *ctx, uint8_t telem_default)
{
    if ((write_fn == NULL) || (s_sink_count >= LINK_MAX_SINKS))
    {
        return -1;
    }

    link_lock();
    s_sinks[s_sink_count].write_fn = write_fn;
    s_sinks[s_sink_count].ctx = ctx;
    s_sinks[s_sink_count].telem = (telem_default != 0U) ? 1U : 0U;
    s_sinks[s_sink_count].used = 1U;
    s_sink_count++;
    link_unlock();

    return s_sink_count - 1;
}

void LINK_SetSinkTelem(int id, uint8_t on)
{
    if ((id < 0) || (id >= s_sink_count))
    {
        return;
    }
    s_sinks[id].telem = (on != 0U) ? 1U : 0U;
}

uint8_t LINK_GetSinkTelem(int id)
{
    if ((id < 0) || (id >= s_sink_count))
    {
        return 0U;
    }
    return s_sinks[id].telem;
}

void LINK_Send(const char *text)
{
    int i;

    if (text == NULL)
    {
        return;
    }

    link_lock();
    for (i = 0; i < s_sink_count; i++)
    {
        if ((s_sinks[i].used != 0U) && (s_sinks[i].write_fn != NULL))
        {
            s_sinks[i].write_fn(text, s_sinks[i].ctx);
        }
    }
    s_tx_lines++;
    link_unlock();
}

void LINK_Printf(const char *format, ...)
{
    char buffer[APP_TX_FRAME_MAX];
    va_list args;
    int length;

    if (format == NULL)
    {
        return;
    }

    va_start(args, format);
    length = vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);

    if (length <= 0)
    {
        return;
    }
    if (length >= (int)sizeof(buffer))
    {
        length = (int)(sizeof(buffer) - 1U);
    }
    LINK_Send(buffer);
}

void LINK_SendTelemetry(const char *text)
{
    int i;

    if (text == NULL)
    {
        return;
    }

    link_lock();
    for (i = 0; i < s_sink_count; i++)
    {
        if ((s_sinks[i].used != 0U) && (s_sinks[i].telem != 0U) &&
            (s_sinks[i].write_fn != NULL))
        {
            s_sinks[i].write_fn(text, s_sinks[i].ctx);
        }
    }
    s_tx_lines++;
    link_unlock();
}

uint8_t LINK_AnyTelemSink(void)
{
    int i;

    for (i = 0; i < s_sink_count; i++)
    {
        if ((s_sinks[i].used != 0U) && (s_sinks[i].telem != 0U))
        {
            return 1U;
        }
    }
    return 0U;
}

int LINK_SinkCount(void)
{
    return s_sink_count;
}

uint32_t LINK_TxLines(void)
{
    return s_tx_lines;
}

uint32_t LINK_RxLines(void)
{
    return s_rx_lines;
}
