/**
 * @file    main.cpp
 * @brief   ESP32 版入口：外设初始化 + 双核任务划分。
 *
 * 为什么把控制循环单独放到一个任务里
 * ---------------------------------
 *  Arduino 的 loop() 跑在 core1 的 loopTask（优先级 1），WiFi/BLE 协议栈、TCP 收发、
 *  命令解析、NVS 写入都在它里面，一次 NVS 写入或一次 dump 就可能占用几毫秒。
 *  200Hz 控制（每 5ms 一拍）如果跟着 loop() 走，dt 抖动会直接变成积分/微分误差。
 *
 *  所以这里把控制环钉在 **core1 的独立高优先级任务**（优先级 19）：
 *   - WiFi/BLE/遥测都在 core0，不抢 core1 的 CPU；
 *   - 控制任务每 5ms 由 vTaskDelayUntil 唤醒，dt 仍然用 esp_timer 实测（不假设 5ms）；
 *   - loop() 只做"后台事务"（链路收发/命令/存储/灯），被抢占也不影响控制。
 *
 * 任务划分
 * --------
 *   core1  control_task  (prio 19)  200Hz：采样接收机+IMU、状态机、PID、PWM 输出
 *   core1  loopTask      (prio  1)  后台：LINK_Task / 命令解析 / NET_Task / NVS / 状态灯
 *   core0  TELEM_Task    (prio  2)  遥测：按 telemhz 组帧推送（$HB + $TLM）
 *   core0  WiFi/BT 协议栈（IDF 自带）
 */
#include <Arduino.h>
#include <esp_timer.h>

#include "app.h"
#include "app_config.h"
#include "telemetry.h"

/* -------------------------------------------------------------------------- */
/* 内部                                                                        */
/* -------------------------------------------------------------------------- */

/** 控制任务（core1） */
static void control_task(void *arg)
{
    TickType_t last_wake = xTaskGetTickCount();
    uint32_t last_us = (uint32_t)esp_timer_get_time();

    (void)arg;

    for (;;)
    {
        uint32_t now_us;
        float dt;

        /* 绝对周期等待：5ms = 200Hz（ESP32 的 configTICK_RATE_HZ 默认 1000，故 1 tick = 1ms） */
        vTaskDelayUntil(&last_wake, pdMS_TO_TICKS(1000U / APP_LOOP_HZ));

        now_us = (uint32_t)esp_timer_get_time();
        dt = (float)(uint32_t)(now_us - last_us) * 1.0e-6f;
        last_us = now_us;

        /* dt 限幅：首次调度、NVS 写入、BLE 初始化等造成的长间隔不参与积分 */
        if (dt < 0.0005f)
        {
            dt = 0.0005f;
        }
        else if (dt > 0.05f)
        {
            dt = 0.05f;
        }

        APP_ControlStep(dt);
    }
}

/* -------------------------------------------------------------------------- */
/* Arduino 入口                                                                */
/* -------------------------------------------------------------------------- */

void setup(void)
{
    /* 1. 调试串口（USB-UART0，GPIO1/GPIO3）。115200 8N1，与 STM32 版一致 */
    Serial.begin(115200);
    /* 主机没打开串口时不要卡住（某些 USB 桥会在缓冲满时阻塞） */
    Serial.setDebugOutput(false);
    delay(50);

    Serial.println();
    Serial.println("==================================================");
    Serial.println(" ESP32BoatControl (ESP32-WROOM-32 port)");
    Serial.print(" fw=");
    Serial.print(APP_FW_VERSION);
    Serial.println("  loop=200Hz  core: ctrl=1 telem=0");
    Serial.println(" pins: RC1=GPIO32 RC2=GPIO33 ESC=GPIO25 RUD=GPIO26");
    Serial.println("       I2C SDA=GPIO21 SCL=GPIO22 | SPI SCK=18 MISO=19 MOSI=23 CS=4/13");
    Serial.println("       LED=GPIO2");
    Serial.println("==================================================");

    /* 2. 全部外设与应用的初始化（含 0.5s 陀螺校准、WiFi 非阻塞启动、BLE 初始化） */
    APP_Init();

    /* 3. 建立双核任务 */
    xTaskCreatePinnedToCore(control_task, "boat_ctrl", 8192, NULL, APP_CTRL_TASK_PRIORITY, NULL, 1);
    xTaskCreatePinnedToCore(TELEM_Task, "boat_telem", 6144, NULL, APP_TELEM_TASK_PRIORITY, NULL, 0);

    Serial.println("OK: control task (core1) + telemetry task (core0) started");
}

void loop(void)
{
    /* 后台事务：链路收发、命令解析、WiFi/TCP 轮询、参数自动保存、调参超时、状态灯 */
    APP_Update();

    /* 让出 CPU 给 IDF 的 idle 任务与 WiFi 任务；1ms 的粒度对后台事务足够 */
    delay(1);
}
