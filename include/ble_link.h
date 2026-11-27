/**
 * @file    ble_link.h
 * @brief   BLE 链路：Nordic UART Service（NUS）透传，手机 App / 电脑都能直接连。
 *
 * 为什么用 NUS
 * ------------
 *  自定义 GATT 虽然也能做，但手机端要自己写解析；NUS 是"BLE 串口"的事实标准
 *  （nRF Connect、Serial Bluetooth Terminal、pyserial 的 BLE 扩展、bleak 都支持），
 *  地面站只要把它当"一个字节流"用，行协议原封不动就能跑。
 *
 *  UUID  service : 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
 *        RX(写)  : 6E400002-B5A3-F393-E0A9-E50E24DCCA9E  （手机 -> 设备，命令）
 *        TX(通知): 6E400003-B5A3-F393-E0A9-E50E24DCCA9E  （设备 -> 手机，应答/遥测）
 *
 * 说明
 * ----
 *  - 连接后先协商 MTU（默认 23 字节，协商到 517 后 $TLM 一帧一包）；
 *    没协商成功时自动按 20 字节分片，地面站按 '\n' 重组即可；
 *  - BLE 吞吐有限，遥测帧内部限速到约 22Hz（丢帧不影响控制，也不影响 hb 应答）；
 *  - `ble off` 只停广播/断开连接，不释放协议栈内存（重新 init 在 Bluedroid 上不稳），
 *    真正省电请用 wifi off + ble off 并降低 telemhz。
 */
#ifndef BLE_LINK_H
#define BLE_LINK_H

#include <stdint.h>

/** NUS 服务与特征 UUID（对外暴露，方便地面站/手机端引用） */
#define BLE_NUS_SERVICE_UUID    "6E400001-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_NUS_RX_CHAR_UUID    "6E400002-B5A3-F393-E0A9-E50E24DCCA9E"
#define BLE_NUS_TX_CHAR_UUID    "6E400003-B5A3-F393-E0A9-E50E24DCCA9E"

/** 初始化 BLE 并开始广播（阻塞约 100~200ms，建议在 setup 里调用） */
uint8_t BLE_Init(void);

/** 周期调用（当前实现为空，保留以匹配其它链路的生命周期） */
void BLE_Task(void);

/** BLE 协议栈是否已初始化并处于启用状态 */
uint8_t BLE_IsEnabled(void);

/** 开关 BLE（false = 停止广播并断开现有连接；true = 重新开始广播） */
void BLE_SetEnabled(uint8_t on);

/** 是否有手机/电脑已连接 */
uint8_t BLE_IsConnected(void);

/** 状态字符串："off" / "advertising" / "connected" */
const char *BLE_StateName(void);

#endif /* BLE_LINK_H */
