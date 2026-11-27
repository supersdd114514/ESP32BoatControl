/**
 * @file    ble_link.cpp
 * @brief   BLE NUS 透传链路实现（Bluedroid，Arduino-ESP32 2.0.x）。
 *
 * 数据路径
 * --------
 *   手机写 RX 特征 -> onWrite 回调（BT 协议栈任务）-> LINK_FeedBytes() -> 命令队列
 *   遥测任务 -> LINK_SendTelemetry -> ble_sink_write() -> TX 特征 notify -> 手机
 *
 * 关键实现点
 * ----------
 *  1. **分片**：BLE 单包载荷 = MTU-3。协商到 517 时 $TLM 一包发完；
 *     只有 23 字节默认 MTU 时切成 20 字节/片，地面站按 '\n' 重组（协议本身是行协议）；
 *  2. **限速（自适应）**：notify 是有流控的，发太快会 ESP_GATT_CONGESTED 丢包。
 *     MTU 协商成功（一帧 1~2 片）时最小间隔 40ms（≈22Hz）；
 *     只有默认 23 字节 MTU（一帧要切十几片）时降到 250ms（≈4Hz），
 *     宁可丢遥测帧也不阻塞控制、不堵住控制指令的下行；
 *  3. **订阅检查**：没有写 CCCD（没点"订阅通知"）时不发，省电也避免日志刷屏；
 *  4. **断线重广播**：Bluedroid 连接后会自动停止广播，断线必须手动 startAdvertising，
 *     否则"连过一次就再也搜不到设备"。
 */
#include "ble_link.h"

#include <Arduino.h>
#include <BLE2902.h>
#include <BLECharacteristic.h>
#include <BLEDevice.h>
#include <BLEServer.h>
#include <BLEUtils.h>
#include <string.h>

#include "app_config.h"
#include "link.h"

/* -------------------------------------------------------------------------- */
/* 内部状态                                                                    */
/* -------------------------------------------------------------------------- */

static BLEServer *s_server = nullptr;
static BLECharacteristic *s_tx_char = nullptr;
static BLE2902 *s_tx_cccd = nullptr;
static link_line_asm_t s_ble_asm;
static bool s_connected = false;
static uint8_t s_enabled = 0U;
static uint32_t s_last_notify_ms = 0U;
static int s_sink = -1;

/** BLE 遥测最小间隔（ms）：40ms ≈ 22Hz，超过这个速率 notify 会拥塞丢包 */
#define BLE_NOTIFY_MIN_INTERVAL_MS  (40U)
/** 小 MTU（未协商，默认 23 字节）时一帧要切十几片，必须降速，否则把 BLE 链路塞死 */
#define BLE_NOTIFY_SLOW_INTERVAL_MS (250U)

/* -------------------------------------------------------------------------- */
/* 回调                                                                        */
/* -------------------------------------------------------------------------- */

/** 服务器事件：连接/断开 */
class BleServerCallbacks : public BLEServerCallbacks
{
public:
    void onConnect(BLEServer *server) override
    {
        (void)server;
        s_connected = true;
        LINK_Send("$BLE,event=connect\r\n");
    }

    void onConnect(BLEServer *server, esp_ble_gatts_cb_param_t *param) override
    {
        (void)server;
        (void)param;
        s_connected = true;
        LINK_Send("$BLE,event=connect\r\n");
    }

    void onDisconnect(BLEServer *server) override
    {
        (void)server;
        s_connected = false;
        /* 关键：断线后必须重新广播，否则手机再也搜不到 */
        if (s_enabled != 0U)
        {
            BLEDevice::startAdvertising();
        }
        LINK_Send("$BLE,event=disconnect\r\n");
    }

    void onDisconnect(BLEServer *server, esp_ble_gatts_cb_param_t *param) override
    {
        (void)param;
        onDisconnect(server);
    }
};

/** 特征事件：手机写入命令 */
class BleRxCallbacks : public BLECharacteristicCallbacks
{
public:
    void onWrite(BLECharacteristic *characteristic, esp_ble_gatts_cb_param_t *param) override
    {
        if ((characteristic == nullptr) || (param == nullptr))
        {
            return;
        }
        /* param->write.value 指向协议栈的临时缓冲，必须马上拷走（FeedBytes 是逐字节处理） */
        LINK_FeedBytes(&s_ble_asm, param->write.value, param->write.len);
    }

    void onWrite(BLECharacteristic *characteristic) override
    {
        if (characteristic == nullptr)
        {
            return;
        }
        std::string value = characteristic->getValue();
        if (!value.empty())
        {
            LINK_FeedBytes(&s_ble_asm, (const uint8_t *)value.data(), value.size());
        }
    }
};

/* -------------------------------------------------------------------------- */
/* 内部工具                                                                    */
/* -------------------------------------------------------------------------- */

/** 取当前协商的 MTU（未连接/未协商时按 BLE 默认 23） */
static uint16_t ble_peer_mtu(void)
{
    if (s_server == nullptr)
    {
        return 23U;
    }
    uint16_t mtu = s_server->getPeerMTU(s_server->getConnId());
    if ((mtu < 23U) || (mtu > (uint16_t)APP_BLE_MTU))
    {
        mtu = (mtu < 23U) ? 23U : (uint16_t)APP_BLE_MTU;
    }
    return mtu;
}

/** BLE sink 写回调：把一整帧分片 notify 给手机 */
static void ble_sink_write(const char *text, void *ctx)
{
    size_t length;
    size_t chunk;
    size_t offset;
    size_t chunks;
    uint16_t mtu;
    uint32_t now_ms;
    uint32_t min_interval;

    (void)ctx;

    if ((s_connected == false) || (s_tx_char == nullptr))
    {
        return;
    }
    /* 没订阅通知就不发（省电，也避免 BLE 层不断报错） */
    if ((s_tx_cccd != nullptr) && (s_tx_cccd->getNotifications() == false))
    {
        return;
    }
    if (text == nullptr)
    {
        return;
    }
    length = strlen(text);
    if (length == 0U)
    {
        return;
    }

    mtu = ble_peer_mtu();
    chunk = (size_t)(mtu - 3U);
    if (chunk < (size_t)APP_BLE_CHUNK_MIN)
    {
        chunk = (size_t)APP_BLE_CHUNK_MIN;
    }
    chunks = (length + chunk - 1U) / chunk;

    /* 限速：BLE 吞吐有限，遥测帧宁可丢也不能把协议栈塞满。
     * 大 MTU（协商成功，一帧 1~2 片）走 22Hz；小 MTU（默认 23 字节，要切十几片）降到 4Hz，
     * 这样手机上照样能看实时姿态，控制指令的时延也不会被遥测堵住。 */
    min_interval = (chunks <= 2U) ? BLE_NOTIFY_MIN_INTERVAL_MS : BLE_NOTIFY_SLOW_INTERVAL_MS;
    now_ms = millis();
    if ((uint32_t)(now_ms - s_last_notify_ms) < min_interval)
    {
        return;
    }
    s_last_notify_ms = now_ms;

    for (offset = 0U; offset < length; offset += chunk)
    {
        size_t remain = length - offset;
        size_t send_len = (remain < chunk) ? remain : chunk;

        /* setValue 只保存指针，notify() 内部立刻拷进 GATT 属性，不需要额外 malloc */
        s_tx_char->setValue((uint8_t *)(text + offset), send_len);
        s_tx_char->notify();

        /* 分片之间给协议栈一点时间；一包能装下（大 MTU）时完全不延时 */
        if (length > chunk)
        {
            delay(3);
        }
    }
}

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

uint8_t BLE_Init(void)
{
    if (s_enabled != 0U)
    {
        return 1U;
    }

    /* 1. 协议栈 + 设备名 + 期望 MTU */
    BLEDevice::init(APP_BLE_DEVICE_NAME);
    (void)BLEDevice::setMTU((uint16_t)APP_BLE_MTU);

    /* 2. 服务器 */
    s_server = BLEDevice::createServer();
    if (s_server == nullptr)
    {
        return 0U;
    }
    s_server->setCallbacks(new BleServerCallbacks());

    /* 3. NUS 服务与两个特征 */
    BLEService *service = s_server->createService(BLEUUID::fromString(BLE_NUS_SERVICE_UUID));
    if (service == nullptr)
    {
        return 0U;
    }

    s_tx_char = service->createCharacteristic(
        BLEUUID::fromString(BLE_NUS_TX_CHAR_UUID), BLECharacteristic::PROPERTY_NOTIFY);
    if (s_tx_char == nullptr)
    {
        return 0U;
    }
    s_tx_cccd = new BLE2902();
    s_tx_char->addDescriptor(s_tx_cccd);

    BLECharacteristic *rx_char = service->createCharacteristic(
        BLEUUID::fromString(BLE_NUS_RX_CHAR_UUID),
        BLECharacteristic::PROPERTY_WRITE | BLECharacteristic::PROPERTY_WRITE_NR);
    if (rx_char == nullptr)
    {
        return 0U;
    }
    rx_char->setCallbacks(new BleRxCallbacks());

    service->start();

    /* 4. 广播（带 NUS 服务 UUID，nRF Connect 里能直接看到它是串口设备） */
    BLEAdvertising *adv = BLEDevice::getAdvertising();
    adv->addServiceUUID(BLEUUID::fromString(BLE_NUS_SERVICE_UUID));
    adv->setScanResponse(true);
    adv->setMinPreferred(0x06); /* iOS 连接间隔建议值 */
    adv->setMinPreferred(0x12);
    BLEDevice::startAdvertising();

    /* 5. 注册 sink（BLE 客户端连上并订阅后就会收到遥测） */
    if (s_sink < 0)
    {
        s_sink = LINK_AddSink(ble_sink_write, NULL, 1U);
    }

    s_enabled = 1U;
    return 1U;
}

void BLE_Task(void)
{
    /* 目前完全由回调驱动，无轮询任务；保留接口以便将来接 OTA/配对状态机 */
    (void)s_connected;
}

uint8_t BLE_IsEnabled(void)
{
    return s_enabled;
}

void BLE_SetEnabled(uint8_t on)
{
    uint8_t value = (on != 0U) ? 1U : 0U;

    if (value != 0U)
    {
        if (s_enabled == 0U)
        {
            (void)BLE_Init();
        }
        else
        {
            BLEDevice::startAdvertising();
        }
        return;
    }

    /* 关闭：断开连接 + 停止广播（不释放协议栈内存，见 ble_link.h 说明） */
    if (s_enabled != 0U)
    {
        if ((s_server != nullptr) && (s_server->getConnectedCount() > 0U))
        {
            s_server->disconnect(s_server->getConnId());
        }
        BLEDevice::stopAdvertising();
        s_connected = false;
        s_enabled = 0U;
    }
}

uint8_t BLE_IsConnected(void)
{
    if ((s_server != nullptr) && (s_server->getConnectedCount() > 0U))
    {
        return 1U;
    }
    return (s_connected != false) ? 1U : 0U;
}

const char *BLE_StateName(void)
{
    if (s_enabled == 0U)
    {
        return "off";
    }
    if (BLE_IsConnected() != 0U)
    {
        return "connected";
    }
    return "advertising";
}
