/**
 * @file    net_link.h
 * @brief   WiFi 链路：STA 连接路由器（连不上自动降级 SoftAP）+ TCP 服务端 + UDP 广播遥测。
 *
 * 为什么用 TCP 而不是 WebSocket
 * ----------------------------
 *  地面站本来就是"行协议 + 心跳"，TCP 是字节流，天然就是这个形状；WebSocket 还要
 *  额外做握手/掩码/分片，对船模控制没有收益。TCP 服务端让设备当 server（固定端口
 *  5765），地面站/手机 App 主动连上来，现场不用配 IP、也不受路由器 DHCP 影响。
 *
 * 备用通道：UDP 广播
 * ------------------
 *  有些场景只想"看数据"不想连控制链路（比如手机装个 UDP 监视器、或者多台电脑同时看）。
 *  NET_Task 里以 5Hz 把 $TLM 广播到 255.255.255.255:5766，**只发不收**。
 *
 * 线程模型
 * --------
 *  WiFi 协议栈跑在 core0，本模块的 socket 操作全部在 loopTask（core1）的 NET_Task()
 *  里完成；lwIP 的 socket API 是线程安全的，跨核调用没问题。
 */
#ifndef NET_LINK_H
#define NET_LINK_H

#include <stdint.h>

#include <IPAddress.h>

/** 网络模式 */
typedef enum
{
    NET_MODE_OFF = 0, /**< WiFi 关闭 */
    NET_MODE_AP = 1,  /**< 热点模式（设备自己当 AP，IP 192.168.4.1） */
    NET_MODE_STA = 2, /**< 已连上路由器 */
    NET_MODE_CONNECTING = 3
} net_mode_t;

/** 初始化：读 NVS 里的 WiFi 账号/开关，非阻塞启动连接；注册 TCP sink */
uint8_t NET_Init(void);

/** 主循环周期调用（建议 200Hz 里每拍都调，内部很快返回）：连接状态机 + 收发 */
void NET_Task(void);

/** 网络是否已就绪（STA 已连上或 AP 已启动） */
uint8_t NET_IsUp(void);

/** 当前模式 */
net_mode_t NET_GetMode(void);

/** 模式字符串："off" / "ap" / "sta" / "connecting" */
const char *NET_ModeName(void);

/** 本机 IP（未就绪返回 0.0.0.0） */
IPAddress NET_GetIp(void);

/** 信号强度 dBm（AP 模式或未连接时返回 0） */
int NET_GetRssi(void);

/** 当前 TCP 客户端数量 */
uint8_t NET_GetClientCount(void);

/** WiFi 总开关（关掉会断开 STA/AP 并停止 TCP 服务） */
uint8_t NET_IsEnabled(void);
void NET_SetEnabled(uint8_t on);

/** UDP 广播遥测开关（存 NVS） */
uint8_t NET_UdpIsEnabled(void);
void NET_UdpSetEnabled(uint8_t on);

/** 保存 WiFi 账号（存 NVS，自动重启连接） */
void NET_SaveCredentials(const char *ssid, const char *pass);

/** 当前 STA 的 SSID（AP 模式或未配置时返回空串） */
const char *NET_GetSsid(void);

/** TCP 端口 */
uint16_t NET_GetPort(void);

/** 把一帧文本以 UDP 广播发出去（未就绪时静默失败） */
void NET_UdpSend(const char *text);

#endif /* NET_LINK_H */
