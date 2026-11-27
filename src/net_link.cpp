/**
 * @file    net_link.cpp
 * @brief   WiFi 遥测链路实现（STA/AP + TCP 服务端 + UDP 广播）。
 *
 * 上线流程（全部非阻塞，状态机在 NET_Task 里推进）
 * ----------------------------------------------
 *   NET_Init
 *     ├─ NVS 里有 ssid/pass 且 wifi_en=1  -> WIFI_STA，WiFi.begin()（不等结果）
 *     │     ├─ 15s 内连上 -> 启动 TCP 服务端 + mDNS      （mode = sta）
 *     │     └─ 超时         -> 断开 STA，起 SoftAP        （mode = ap）
 *     └─ 没有账号                          -> 直接起 SoftAP（mode = ap）
 *
 * 为什么一定要有 SoftAP 兜底
 * --------------------------
 *  船模在户外，路由器密码改了/不在覆盖范围时，如果只会 STA 模式，设备就变成"没有
 *  任何遥测的砖"。SoftAP 让手机/笔记本直连（10.42.0.x 风格的 192.168.4.x）随时能改
 *  参数、看遥测；连上后再用 `wifi <ssid> <pass>` 命令切回 STA。
 */
#include "net_link.h"

#include <Arduino.h>
#include <ESPmDNS.h>
#include <Preferences.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include <string.h>

#include "app_config.h"
#include "link.h"

/* -------------------------------------------------------------------------- */
/* 内部状态                                                                    */
/* -------------------------------------------------------------------------- */

#define NET_NS_NAME     "boatnet"
#define NET_KEY_SSID    "ssid"
#define NET_KEY_PASS    "pass"
#define NET_KEY_WIFI    "wifi_on"
#define NET_KEY_UDP     "udp_on"

static Preferences s_prefs;
static WiFiServer s_server(APP_NET_TCP_PORT);
static WiFiUDP s_udp;

static char s_ssid[33];
static char s_pass[65];
static char s_ip_str[16];
static net_mode_t s_mode = NET_MODE_OFF;
static uint8_t s_wifi_enabled;
static uint8_t s_udp_enabled;
static uint8_t s_server_started;
static uint32_t s_connect_start_ms;
static int s_tcp_sink = -1;

/** TCP 客户端表（每个客户端独立的行组装器，互不串行） */
static WiFiClient s_clients[APP_NET_MAX_CLIENTS];
static link_line_asm_t s_client_asm[APP_NET_MAX_CLIENTS];
static uint32_t s_client_conn_ms[APP_NET_MAX_CLIENTS];
static uint8_t s_client_count;

/* -------------------------------------------------------------------------- */
/* 内部工具                                                                    */
/* -------------------------------------------------------------------------- */

/** 读 NVS 配置（首次上电用默认值：无 SSID -> 直接开热点） */
static void net_load_config(void)
{
    s_ssid[0] = '\0';
    s_pass[0] = '\0';
    s_wifi_enabled = (uint8_t)APP_NET_WIFI_ENABLE_DEFAULT;
    s_udp_enabled = (uint8_t)APP_NET_UDP_ENABLE_DEFAULT;

    if (!s_prefs.begin(NET_NS_NAME, false))
    {
        return;
    }

    String ssid = s_prefs.getString(NET_KEY_SSID, "");
    String pass = s_prefs.getString(NET_KEY_PASS, "");
    strncpy(s_ssid, ssid.c_str(), sizeof(s_ssid) - 1U);
    strncpy(s_pass, pass.c_str(), sizeof(s_pass) - 1U);
    s_wifi_enabled = s_prefs.getUChar(NET_KEY_WIFI, (uint8_t)APP_NET_WIFI_ENABLE_DEFAULT);
    s_udp_enabled = s_prefs.getUChar(NET_KEY_UDP, (uint8_t)APP_NET_UDP_ENABLE_DEFAULT);
}

/** 启动 TCP 服务端（幂等） */
static void net_start_server(void)
{
    if (s_server_started != 0U)
    {
        return;
    }
    s_server.begin();
    s_server.setNoDelay(true);
    s_server_started = 1U;
}

/** 清空所有 TCP 客户端（断开/关闭网络时调用） */
static void net_drop_clients(void)
{
    uint8_t i;

    for (i = 0U; i < (uint8_t)APP_NET_MAX_CLIENTS; i++)
    {
        if (s_clients[i])
        {
            s_clients[i].stop();
        }
        memset(&s_client_asm[i], 0, sizeof(s_client_asm[i]));
        s_client_conn_ms[i] = 0U;
    }
    s_client_count = 0U;
}

/** TCP sink 写回调：把一整帧发给所有已连接的客户端 */
static void net_tcp_write(const char *text, void *ctx)
{
    uint8_t i;
    int len;
    (void)ctx;

    if (text == NULL)
    {
        return;
    }
    len = (int)strlen(text);
    if (len <= 0)
    {
        return;
    }

    for (i = 0U; i < (uint8_t)APP_NET_MAX_CLIENTS; i++)
    {
        if (!s_clients[i])
        {
            continue;
        }
        /* 关键：客户端不读数据时绝不能阻塞遥测任务（否则整船遥测全卡住）。
         * availableForWrite() 返回发送缓冲剩余空间，不够就丢掉这一帧给这个客户端。 */
        if (s_clients[i].availableForWrite() < len)
        {
            continue;
        }
        if (s_clients[i].write((const uint8_t *)text, (size_t)len) != (size_t)len)
        {
            /* 写失败通常是对方已断开，下次 NET_Task 会回收 */
            continue;
        }
    }
}

/** 切换到 SoftAP（STA 连不上时的兜底） */
static void net_start_ap(void)
{
    WiFi.mode(WIFI_AP);
    (void)WiFi.softAP(APP_WIFI_AP_SSID, APP_WIFI_AP_PASS, APP_WIFI_AP_CHANNEL,
                      (bool)APP_WIFI_AP_HIDDEN);
    s_mode = NET_MODE_AP;
    net_start_server();

    IPAddress ip = WiFi.softAPIP();
    snprintf(s_ip_str, sizeof(s_ip_str), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
    LINK_Printf("$WIFI,mode=ap,ssid=%s,ip=%s,port=%u\r\n", APP_WIFI_AP_SSID, s_ip_str,
                (unsigned)APP_NET_TCP_PORT);
    LINK_Send("OK wifi: no station config, SoftAP started (connect and send 'wifi <ssid> <pass>')\r\n");
}

/** 启动 STA 连接（不阻塞） */
static void net_start_sta(void)
{
    WiFi.persistent(false);
    WiFi.mode(WIFI_STA);
    WiFi.setHostname(APP_NET_HOSTNAME);
    /* 省电模式关掉：船模遥测要低延迟，也不差那点电 */
    WiFi.setSleep(false);
    WiFi.begin(s_ssid, s_pass);
    s_mode = NET_MODE_CONNECTING;
    s_connect_start_ms = millis();
}

/** 停止 WiFi（关闭 wifi 命令 / 初始化时禁用） */
static void net_stop(void)
{
    net_drop_clients();
    if (s_server_started != 0U)
    {
        s_server.stop();
        s_server_started = 0U;
    }
    s_udp.stop();
    WiFi.disconnect(true);
    WiFi.mode(WIFI_OFF);
    s_mode = NET_MODE_OFF;
    s_ip_str[0] = '\0';
}

/** 连接状态机（每次 NET_Task 调用） */
static void net_poll_connection(void)
{
    if (s_wifi_enabled == 0U)
    {
        return;
    }

    if (s_mode == NET_MODE_CONNECTING)
    {
        if (WiFi.status() == WL_CONNECTED)
        {
            IPAddress ip = WiFi.localIP();
            snprintf(s_ip_str, sizeof(s_ip_str), "%u.%u.%u.%u", ip[0], ip[1], ip[2], ip[3]);
            s_mode = NET_MODE_STA;
            net_start_server();
            /* mDNS：地面站可以直接填 esp32-boat.local */
            if (MDNS.begin(APP_NET_MDNS_NAME))
            {
                MDNS.addService("boat", "tcp", APP_NET_TCP_PORT);
            }
            LINK_Printf("$WIFI,mode=sta,ssid=%s,ip=%s,port=%u,rssi=%d\r\n", s_ssid, s_ip_str,
                        (unsigned)APP_NET_TCP_PORT, WiFi.RSSI());
            LINK_Send("OK wifi connected\r\n");
        }
        else if ((uint32_t)(millis() - s_connect_start_ms) > (uint32_t)APP_WIFI_STA_TIMEOUT_MS)
        {
            /* 超时降级：断开 STA，起热点，保证现场永远有入口 */
            LINK_Send("WARN wifi: station connect timeout, falling back to SoftAP\r\n");
            WiFi.disconnect(true);
            net_start_ap();
        }
        else
        {
            /* 还在连，继续等 */
        }
    }
    else if (s_mode == NET_MODE_STA)
    {
        if (WiFi.status() != WL_CONNECTED)
        {
            /* 掉线：重新开始连接（不重启，避免清掉配置） */
            LINK_Send("WARN wifi: station lost, reconnecting\r\n");
            s_mode = NET_MODE_CONNECTING;
            s_connect_start_ms = millis();
            WiFi.reconnect();
        }
    }
    else
    {
        /* AP 模式：保持 */
    }
}

/** 接受新客户端 + 收发 + 清理（每次 NET_Task 调用） */
static void net_poll_clients(void)
{
    uint8_t i;
    uint8_t buf[APP_NET_READ_CHUNK];

    if (s_server_started == 0U)
    {
        return;
    }

    /* 1. 接受新连接 */
    if (s_server.hasClient())
    {
        WiFiClient client = s_server.available();
        if (client)
        {
            int slot = -1;
            for (i = 0U; i < (uint8_t)APP_NET_MAX_CLIENTS; i++)
            {
                if (!s_clients[i])
                {
                    slot = (int)i;
                    break;
                }
            }
            if (slot >= 0)
            {
                s_clients[slot] = client;
                s_clients[slot].setNoDelay(true);
                memset(&s_client_asm[slot], 0, sizeof(s_client_asm[slot]));
                s_client_conn_ms[slot] = millis();
                s_client_count++;
                LINK_Printf("$LINK,event=tcp_connect,ip=%s,slot=%d\r\n",
                            client.remoteIP().toString().c_str(), slot);
            }
            else
            {
                /* 满了：直接拒绝，避免把 RAM 耗光 */
                client.stop();
            }
        }
    }

    /* 2. 收数据 / 检测断线 */
    for (i = 0U; i < (uint8_t)APP_NET_MAX_CLIENTS; i++)
    {
        if (!s_clients[i])
        {
            continue;
        }

        if (!s_clients[i].connected())
        {
            s_clients[i].stop();
            memset(&s_client_asm[i], 0, sizeof(s_client_asm[i]));
            s_client_conn_ms[i] = 0U;
            if (s_client_count > 0U)
            {
                s_client_count--;
            }
            LINK_Printf("$LINK,event=tcp_disconnect,slot=%u\r\n", (unsigned)i);
            continue;
        }

        int avail = s_clients[i].available();
        if (avail > 0)
        {
            int want = (avail > (int)sizeof(buf)) ? (int)sizeof(buf) : avail;
            int got = (int)s_clients[i].read(buf, (size_t)want);
            if (got > 0)
            {
                /* 注意：这里只做行组装，命令会被主循环取走执行（不会在 WiFi 上下文跑控制逻辑） */
                LINK_FeedBytes(&s_client_asm[i], buf, (size_t)got);
            }
        }
    }
}

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

uint8_t NET_Init(void)
{
    net_load_config();

    /* TCP sink：一连上就订阅遥测（地面站的 WiFi 模式靠它拿数据） */
    s_tcp_sink = LINK_AddSink(net_tcp_write, NULL, 1U);

    if (s_wifi_enabled == 0U)
    {
        net_stop();
        return 0U;
    }

    if (s_ssid[0] != '\0')
    {
        net_start_sta();
    }
    else
    {
        net_start_ap();
    }

    return (s_mode != NET_MODE_OFF) ? 1U : 0U;
}

void NET_Task(void)
{
    if (s_wifi_enabled == 0U)
    {
        return;
    }

    net_poll_connection();
    net_poll_clients();

    /* UDP 广播只在网络就绪时绑定一次 */
    if ((s_mode == NET_MODE_STA) || (s_mode == NET_MODE_AP))
    {
        if (s_udp_enabled != 0U)
        {
            /* begin() 是幂等的：重复调用不会泄漏 socket */
            (void)s_udp.begin(APP_NET_UDP_PORT);
        }
    }
}

uint8_t NET_IsUp(void)
{
    return ((s_mode == NET_MODE_STA) || (s_mode == NET_MODE_AP)) ? 1U : 0U;
}

net_mode_t NET_GetMode(void)
{
    return s_mode;
}

const char *NET_ModeName(void)
{
    switch (s_mode)
    {
        case NET_MODE_AP:
            return "ap";
        case NET_MODE_STA:
            return "sta";
        case NET_MODE_CONNECTING:
            return "connecting";
        case NET_MODE_OFF:
        default:
            return "off";
    }
}

IPAddress NET_GetIp(void)
{
    if (s_mode == NET_MODE_AP)
    {
        return WiFi.softAPIP();
    }
    if (s_mode == NET_MODE_STA)
    {
        return WiFi.localIP();
    }
    return IPAddress(0, 0, 0, 0);
}

int NET_GetRssi(void)
{
    if (s_mode != NET_MODE_STA)
    {
        return 0;
    }
    return WiFi.RSSI();
}

uint8_t NET_GetClientCount(void)
{
    return s_client_count;
}

uint8_t NET_IsEnabled(void)
{
    return s_wifi_enabled;
}

void NET_SetEnabled(uint8_t on)
{
    uint8_t value = (on != 0U) ? 1U : 0U;

    if (value == s_wifi_enabled)
    {
        return;
    }
    s_wifi_enabled = value;

    if (s_prefs.begin(NET_NS_NAME, false))
    {
        (void)s_prefs.putUChar(NET_KEY_WIFI, value);
    }

    if (value != 0U)
    {
        if (s_ssid[0] != '\0')
        {
            net_start_sta();
        }
        else
        {
            net_start_ap();
        }
    }
    else
    {
        net_stop();
    }
}

uint8_t NET_UdpIsEnabled(void)
{
    return s_udp_enabled;
}

void NET_UdpSetEnabled(uint8_t on)
{
    s_udp_enabled = (on != 0U) ? 1U : 0U;
    if (s_prefs.begin(NET_NS_NAME, false))
    {
        (void)s_prefs.putUChar(NET_KEY_UDP, s_udp_enabled);
    }
    if (s_udp_enabled == 0U)
    {
        s_udp.stop();
    }
}

void NET_SaveCredentials(const char *ssid, const char *pass)
{
    if (ssid == NULL)
    {
        return;
    }

    strncpy(s_ssid, ssid, sizeof(s_ssid) - 1U);
    s_ssid[sizeof(s_ssid) - 1U] = '\0';
    if (pass != NULL)
    {
        strncpy(s_pass, pass, sizeof(s_pass) - 1U);
        s_pass[sizeof(s_pass) - 1U] = '\0';
    }
    else
    {
        s_pass[0] = '\0';
    }

    if (s_prefs.begin(NET_NS_NAME, false))
    {
        (void)s_prefs.putString(NET_KEY_SSID, s_ssid);
        (void)s_prefs.putString(NET_KEY_PASS, s_pass);
    }

    /* 立刻按新账号重连（不重启设备） */
    net_drop_clients();
    net_start_sta();
}

const char *NET_GetSsid(void)
{
    return s_ssid;
}

uint16_t NET_GetPort(void)
{
    return (uint16_t)APP_NET_TCP_PORT;
}

void NET_UdpSend(const char *text)
{
    if ((text == NULL) || (s_udp_enabled == 0U) || (NET_IsUp() == 0U))
    {
        return;
    }

    if (s_udp.beginPacket(IPAddress(255, 255, 255, 255), APP_NET_UDP_PORT) == 0)
    {
        return;
    }
    (void)s_udp.write((const uint8_t *)text, strlen(text));
    (void)s_udp.endPacket();
}
