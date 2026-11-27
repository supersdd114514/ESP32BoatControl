/**
 * @file    telemetry.cpp
 * @brief   遥测帧组装与推送实现。
 *
 * 帧格式（设备 -> 地面站，ASCII，CRLF 结尾）
 * ----------------------------------------
 *  $HB,<proto>,<tuning>,<state>,<armed>,<imu>,<rcok>,<rcT>,<rcR>,<outT>,<outR>,<gz10>,<yaw10>,<pidus>,<uptime>
 *      —— 与 STM32 版逐字段一致，老地面站不用改一行代码就能用 WiFi/BLE 读。
 *
 *  $TLM,proto=2,up=<s>,st=<0..5>,arm=<0|1>,imu=<0|1>,rc=<0|1>,
 *       thr=<us>,rud=<us>,othr=<us>,orud=<us>,gz=<dps*10>,yaw=<deg*10>,pid=<us>,
 *       roll=<deg*10>,pit=<deg*10>,sp=<dps*10>,mode=<0|1>,rssi=<dBm>,tcp=<n>,ble=<0|1>,
 *       heap=<KB>,loop=<us>,fw=<版本>
 *      —— key=value 风格：以后加字段只要追加在末尾，旧地面站按 key 取值不会坏。
 *
 * UDP 广播
 * --------
 *  每 APP_NET_UDP_DIVIDER 个周期把 `$TLM` 广播一次（默认 20Hz/4 = 5Hz），
 *  用于"只想看数据、不建立控制连接"的场景。
 */
#include "telemetry.h"

#include <Arduino.h>
#include <stdio.h>
#include <string.h>

#if defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#endif

#include "app.h"
#include "app_config.h"
#include "attitude.h"
#include "ble_link.h"
#include "imu.h"
#include "link.h"
#include "net_link.h"
#include "params.h"
#include "sys_time.h"

/** 双帧缓冲：$HB 约 80 字节 + $TLM 约 240 字节，一次发出去保证两帧同源同刻 */
static char s_frame[APP_TX_FRAME_MAX * 2U];
static uint32_t s_frame_count;
static uint32_t s_udp_divider;

/* -------------------------------------------------------------------------- */
/* 帧组装                                                                      */
/* -------------------------------------------------------------------------- */

int TELEM_BuildHB(char *buf, size_t size)
{
    app_status_t st;

    if ((buf == NULL) || (size == 0U))
    {
        return 0;
    }
    APP_GetStatusSnapshot(&st);

    return snprintf(buf, size,
                    "$HB,%u,%u,%u,%u,%u,%u,%u,%u,%u,%u,%ld,%ld,%ld,%lu\r\n",
                    (unsigned)APP_PROTOCOL_VERSION,
                    (unsigned)APP_IsHostTuning(),
                    (unsigned)st.state,
                    (unsigned)st.armed,
                    (unsigned)st.sensor_ok,
                    (unsigned)st.rc_valid,
                    (unsigned)st.rc_throttle_us,
                    (unsigned)st.rc_rudder_us,
                    (unsigned)st.out_throttle_us,
                    (unsigned)st.out_rudder_us,
                    (long)(st.yaw_rate_dps * 10.0f),
                    (long)(st.yaw_deg * 10.0f),
                    (long)st.pid_rudder_us,
                    (unsigned long)SYS_TIME_UptimeSeconds());
}

int TELEM_BuildTLM(char *buf, size_t size)
{
    app_status_t st;
    const boat_params_t *p = PARAM_Get();

    if ((buf == NULL) || (size == 0U))
    {
        return 0;
    }
    APP_GetStatusSnapshot(&st);

    return snprintf(buf, size,
                    "$TLM,proto=%u,up=%lu,st=%u,arm=%u,imu=%u,rc=%u,"
                    "thr=%u,rud=%u,othr=%u,orud=%u,"
                    "gz=%ld,yaw=%ld,pid=%ld,roll=%ld,pit=%ld,sp=%ld,"
                    "mode=%u,rssi=%d,tcp=%u,ble=%u,heap=%lu,loop=%lu,fw=%s,"
                    "imus=%u,fuse=%u,kf=%u\r\n",
                    (unsigned)APP_TELEM_PROTO_VERSION,
                    (unsigned long)SYS_TIME_UptimeSeconds(),
                    (unsigned)st.state,
                    (unsigned)st.armed,
                    (unsigned)st.sensor_ok,
                    (unsigned)st.rc_valid,
                    (unsigned)st.rc_throttle_us,
                    (unsigned)st.rc_rudder_us,
                    (unsigned)st.out_throttle_us,
                    (unsigned)st.out_rudder_us,
                    (long)(st.yaw_rate_dps * 10.0f),
                    (long)(st.yaw_deg * 10.0f),
                    (long)st.pid_rudder_us,
                    (long)(st.roll_deg * 10.0f),
                    (long)(st.pitch_deg * 10.0f),
                    (long)(st.rate_setpoint_dps * 10.0f),
                    (unsigned)p->ctrl_mode,
                    (int)NET_GetRssi(),
                    (unsigned)NET_GetClientCount(),
                    (unsigned)BLE_IsConnected(),
                    (unsigned long)(ESP.getFreeHeap() / 1024U),
                    (unsigned long)APP_GetLoopPeriodUs(),
                    APP_FW_VERSION,
                    (unsigned)ATT_GetSensorCount(),
                    (unsigned)ATT_GetFusionMode(),
                    (unsigned)ATT_IsKalmanActive());
}

int TELEM_BuildIMU(char *buf, size_t size)
{
    uint8_t slots;
    uint8_t active;
    uint8_t index;
    int len;
    int written;

    if ((buf == NULL) || (size == 0U))
    {
        return 0;
    }

    slots = IMU_GetSlotCount();
    active = IMU_GetActiveCount();

    len = snprintf(buf, size, "$IMU,n=%u,nf=%u,fuse=%u,kf=%u,sz=%u",
                   (unsigned)active,
                   (unsigned)((slots >= active) ? (slots - active) : 0U),
                   (unsigned)ATT_GetFusionMode(),
                   (unsigned)ATT_IsKalmanActive(),
                   (unsigned)slots);
    if (len <= 0)
    {
        return len;
    }

    for (index = 0U; index < slots; index++)
    {
        const imu_sensor_t *sensor = IMU_GetSensor(index);
        char pin_text[8];

        if (sensor == NULL)
        {
            continue;
        }
        if (sensor->bus == IMU_BUS_SPI)
        {
            (void)snprintf(pin_text, sizeof(pin_text), "%u", (unsigned)sensor->cs);
        }
        else
        {
            (void)snprintf(pin_text, sizeof(pin_text), "%x", (unsigned)sensor->addr);
        }

        written = snprintf(buf + len, size - (size_t)len, ",s%u=%s:%s:%s:%u",
                           (unsigned)index,
                           IMU_TypeName(sensor->type),
                           IMU_BusName(sensor->bus),
                           pin_text,
                           (unsigned)(sensor->ok != 0U ? 1U : 0U));
        if ((written <= 0) || ((size_t)written >= (size - (size_t)len)))
        {
            return len;
        }
        len += written;
    }

    written = snprintf(buf + len, size - (size_t)len, "\r\n");
    if (written > 0)
    {
        len += written;
    }
    return len;
}

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

/**
 * @brief 是否真的需要组帧/推送
 *
 * 只看 sink 的订阅标志是不够的：TCP sink 一注册就是"订阅"状态，但没有客户端连进来时
 * 组帧纯属浪费 CPU（还会在 $TLM 里带上无意义的统计）。所以这里再判断
 * "有没有具体的接收者"：串口显式打开遥测 / 有 TCP 客户端 / BLE 已连接 / UDP 广播开着。
 */
static uint8_t telem_needed(void)
{
    if (LINK_GetSinkTelem(0) != 0U)
    {
        return 1U; /* 串口被 telem on 打开了 */
    }
    if (NET_GetClientCount() > 0U)
    {
        return 1U; /* 有地面站通过 TCP 连着 */
    }
    if (BLE_IsConnected() != 0U)
    {
        return 1U; /* 手机/电脑通过 BLE 连着 */
    }
    if ((NET_UdpIsEnabled() != 0U) && (NET_IsUp() != 0U))
    {
        return 1U; /* 有人在听 UDP 广播 */
    }
    return 0U;
}

void TELEM_Init(void)
{
    s_frame_count = 0U;
    s_udp_divider = 0U;
    memset(s_frame, 0, sizeof(s_frame));
}

void TELEM_SendNow(void)
{
    int len = TELEM_BuildHB(s_frame, sizeof(s_frame));

    if ((len <= 0) || ((size_t)len >= sizeof(s_frame)))
    {
        return;
    }

    int len2 = TELEM_BuildTLM(s_frame + len, sizeof(s_frame) - (size_t)len);
    if (len2 > 0)
    {
        len += len2;
    }

    LINK_SendTelemetry(s_frame);
    s_frame_count++;
}

void TELEM_Task(void *arg)
{
    (void)arg;

    for (;;)
    {
        const boat_params_t *p = PARAM_Get();
        uint32_t period_ms;

        /* 速度设置：0 表示"不主动推送"，只保留 hb/tlm 查询 */
        if ((p->telem_hz <= 0.0f) || (telem_needed() == 0U))
        {
            vTaskDelay(pdMS_TO_TICKS(100));
            continue;
        }

        period_ms = (uint32_t)(1000.0f / p->telem_hz);
        if (period_ms == 0U)
        {
            period_ms = 1U;
        }

        /* 组帧 + 发给所有订阅了遥测的链路（TCP / BLE / 打开遥测的串口） */
        TELEM_SendNow();

        /* UDP 广播降频（默认 5Hz），只在需要时拆出 $TLM 单独发 */
        s_udp_divider++;
        if ((s_udp_divider % (uint32_t)APP_NET_UDP_DIVIDER) == 0U)
        {
            const char *tlm = strstr(s_frame, "$TLM,");
            if (tlm != nullptr)
            {
                NET_UdpSend(tlm);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(period_ms));
    }
}

uint32_t TELEM_FrameCount(void)
{
    return s_frame_count;
}
