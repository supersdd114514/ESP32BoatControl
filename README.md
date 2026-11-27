# ESP32BoatControl — 气垫船 PID 增稳系统（ESP32 移植版 + WiFi/BLE 遥测）

基于 **YwRobot ESP32 EZ 开发板（ESP32-WROOM-32 双核，4MB Flash）** 的气垫船增稳控制固件，
是从 **STM32F103C8T6 版 [STM32BoatControl](../../STM32BoatControl)** 逐模块移植而来，控制律与
调参协议保持兼容，并新增了 **WiFi（TCP + UDP 广播）与 BLE（NUS 串口）遥测**。

- 一路油门直通、方向舵叠加 PID 增稳；两种控制模式：**单环角速度阻尼（默认）** / **串级航向保持**；
- **同一套 ASCII 行协议**可走 USB 串口 / WiFi-TCP / BLE-NUS / UDP 广播四条链路，地面站不用改协议；
- **多 IMU 兼容**：MPU6050 / MPU6500 / MPU9250（I2C）与 MPU6500 / LSM6DS3 / LSM6DS3TR-C（**SPI**），
  I2C + SPI 最多同时挂 **4 个**；上电**自动探测**，探测不到可以用地面站 `imu add` 手工指定（掉电保存）；
- **卡尔曼融合**：接 2 个以上传感器时自动切到"陀螺预测 + 加速度计观测"的两状态卡尔曼
  （每轴估计角度与陀螺零偏），单传感器时保持原来的互补滤波（PID 参数不用重调）；
- **即插即调**：不接上位机就是普通遥控船；接上后发心跳即进入调参模式，拔线 1 s 自动退出并回安全态；
- **遥测**：`$HB`（与 STM32 版逐字段一致）+ `$TLM`（扩展帧：横滚/俯仰/期望角速度/RSSI/堆内存/控制周期）；
- **参数掉电保存**：改完参数 2 s 自动写入 NVS（ESP32 的 Flash 键值区，自带磨损均衡），上电自动载入；
- **双核分工**：200 Hz 控制环钉在 core1 独立高优先级任务，WiFi/BLE/遥测在 core0，互不干扰；
- **零第三方库依赖**：BLE/WiFi/RMT/LEDC/Preferences 全部用 Arduino-ESP32 自带组件，离线可编译。

> 当前状态：固件编译通过（`-Wall -Wextra` 无告警），RAM 19.1%（62.6 KB / 320 KB），
> Flash 51.2%（1.61 MB / 3 MB app 分区）；Python 地面站 94 项无硬件自测全部通过。
> **尚未在实物上闭环验证**，首次下水前请按第 11 节在台架上走一遍。

---

## 目录

1. [快速开始](#1-快速开始)
2. [硬件与引脚分配](#2-硬件与引脚分配)
3. [接线图与供电](#3-接线图与供电)
4. [目录结构](#4-目录结构)
5. [构建与烧录](#5-构建与烧录)
6. [软件架构（双核/任务/模块）](#6-软件架构双核任务模块)
7. [控制律与状态机](#7-控制律与状态机)
8. [通信协议：四条链路同一套命令](#8-通信协议四条链路同一套命令)
9. [遥测：WiFi / BLE / UDP 怎么用](#9-遥测wifi--ble--udp-怎么用)
10. [参数表与掉电保存](#10-参数表与掉电保存)
11. [首次上电自检（台架流程）](#11-首次上电自检台架流程)
12. [与 STM32 版的对应关系](#12-与-stm32-版的对应关系)
13. [关键实现与踩坑记录](#13-关键实现与踩坑记录)
14. [已知限制](#14-已知限制)
15. [排障 FAQ](#15-排障-faq)
16. [版本与文件清单](#16-版本与文件清单)

---

## 1. 快速开始

```bash
# 1) 编译（首次会下载/校验 espressif32 平台，需要联网）
pio run -e esp32ez

# 2) 烧录（USB 线接开发板；若没自动下载，按住 BOOT 再点一下 EN 释放）
pio run -e esp32ez -t upload

# 3) 看串口日志（115200 8N1）
pio device monitor -b 115200
```

上电后串口会打印引脚表与自检结果；输入 `help` 看命令，`status` 看实时状态。
**没有任何 WiFi 配置时，板子会自己开热点** `ESP32BoatControl`（密码 `boat1234`，IP `192.168.4.1`），
手机/电脑连上后即可用地面站走 TCP 遥测。

```bash
# 地面站（照抄自 STM32 版，新增了链路选择与遥测面板）
python host/gui.py                                   # 串口（默认，和原来一样）
python host/gui.py --mock                            # 无硬件演示
python host/cli.py --tcp 192.168.4.1:5765 --monitor   # WiFi 遥测
python host/cli.py --ble ESP32BoatControl             # BLE（需 pip install bleak）
python host/cli.py --udp 5766 --monitor               # UDP 只监听
```

---

## 2. 硬件与引脚分配

开发板：**YwRobot ESP32 EZ**（ESP32-WROOM-32 / 240 MHz 双核 / 4 MB Flash / 30 针排针，
板载 USB-UART 桥 + 蓝色 LED 接 GPIO2）。同一张表也适用于常见 ESP32 DevKitC、NodeMCU-32S。

### 2.1 引脚表（编译期固定，全部在 `include/app_config.h` 第三节）

| 功能 | ESP32 引脚 | 外设/模式 | 电平常量 | 说明 |
| --- | --- | --- | --- | --- |
| 接收机 CH1（油门） | **GPIO32** | RMT RX CH0，1 MHz 硬件采样 | 3.3 V | 50 Hz，1000~2000 µs |
| 接收机 CH2（方向舵） | **GPIO33** | RMT RX CH1，1 MHz 硬件采样 | 3.3 V | 50 Hz，1500 µs 中位 |
| 油门电调（ESC） | **GPIO25** | LEDC CH0，50 Hz / 16 bit | 3.3 V | 1000 µs = 怠速 |
| 方向舵机 | **GPIO26** | LEDC CH1，50 Hz / 16 bit | 3.3 V | 1500 µs = 机械中位 |
| MPU6050（或 MPU6500/9250） | **GPIO21=SDA / GPIO22=SCL** | I2C（Wire）400 kHz | 3.3 V | 模块 VCC 接 3V3；AD0 接地 → 0x68 |
| SPI 传感器 SCK | **GPIO18** | SPI（VSPI）1 MHz，mode 3 | 3.3 V | MPU6500 / LSM6DS3TR-C 走 SPI |
| SPI 传感器 MISO | **GPIO19** | 同上 | 3.3 V | 建议 10k 上拉到 3V3 |
| SPI 传感器 MOSI | **GPIO23** | 同上 | 3.3 V | |
| SPI 片选 CS0 / CS1 | **GPIO4 / GPIO13** | GPIO 输出（平时高） | 3.3 V | 最多 2 片 SPI 传感器 |
| 状态指示灯 | **GPIO2** | GPIO 输出 | — | 板载蓝色 LED，高电平点亮 |
| USB 调参串口 | GPIO1 / GPIO3 | UART0（USB-UART 桥） | 3.3 V | 115200 8N1 |
| 预留第三路 PWM | GPIO27 | LEDC CH2（未启用） | 3.3 V | 云台/第二推进器备用 |
| 预留模拟输入 | GPIO34 / GPIO35 | ADC1（只输入） | 3.3 V | 电池电压/电流采样备用 |

**被占用的引脚不要接其它东西**：GPIO6~11（SPI Flash，一动就死机）、GPIO1/3（USB 串口）。

### 2.2 为什么选这些引脚

| 选择 | 理由 |
| --- | --- |
| 接收机 → GPIO32/33 | 这两个脚**支持内部下拉**：接收机没插时引脚不会浮空捡噪声（不会出现"油门乱跳"的假信号）；同时是 ADC1 通道，将来采电池电压方便 |
| SPI 片选 → GPIO4/13 | 不用 GPIO5/12/15（strapping，上电电平会影响启动模式）；CS 平时拉高，正好满足 strapping 要求 |
| 两片 SPI 共用一条总线 | SCK/MISO/MOSI 并联，各自独立 CS；I2C 还能再挂 2 个，一共 4 个传感器 |
| 执行器 → GPIO25/26 | 无 strapping 功能、支持 LEDC、远离 Flash 与 UART0；上电瞬间不会影响启动模式 |
| 状态灯 → GPIO2 | 开发板出厂接法（经限流电阻到地），作为低电流输出不影响启动 |
| 避开 GPIO0/2/5/12/15 做大电流输出 | 这些是 strapping 引脚，上电电平会决定启动模式（0=下载模式，12/15=Flash 电压） |
| 不用 GPIO34~39 做输出 | 它们是**只输入**引脚，没有输出驱动能力 |

### 2.3 电平警告（最容易烧板的一条）

ESP32 的 IO **只耐 3.3 V**，而航模接收机、老式电调、大扭矩舵机的信号线常常是 5 V 电平：

- 接收机信号 → GPIO32/33：若接收机是 5 V 输出，必须 **串 1 kΩ + 对地 2 kΩ 分压**（或 3.3 V 电平转换模块）。
- 电调/舵机信号 ← GPIO25/26：ESP32 **输出** 3.3 V，大多数电调/舵机能识别；少数要求 5 V 逻辑的，
  加一片 **74HCT125**（3.3 V→5 V 缓冲）或电平转换模块，**不要把 5 V 直接怼进 IO**。
- MPU6050 模块：VCC 必须接 **3V3**。很多模块带 5 V 输入 + 板载 LDO，但它的 SCL/SDA 上拉常接到 5 V，
  会经 GPIO21/22 灌电流，长期损坏 IO。

---

## 3. 接线图与供电

```
                      ┌──────────────────────────────┐
   5V BEC ────────────┤ VIN (5V)            ESP32     │
   (电调 BEC 或        │ 3V3 ─────────────► MPU6050 VCC│
    独立 UBEC)         │ GND ──┬──────────► MPU6050 GND│
                      │       │                       │
   接收机 CH1 ────────┤ GPIO32│  (RMT 采样)           │
   接收机 CH2 ────────┤ GPIO33│                       │
                      │       │                       │
   电调信号   ◄───────┤ GPIO25│  (LEDC 50Hz)          │
   舵机信号   ◄───────┤ GPIO26│                       │
                      │       │                       │
   MPU6050 SDA ───────┤ GPIO21│  (400kHz, 4.7k 上拉)  │
   MPU6050 SCL ───────┤ GPIO22│                       │
                      │       │                       │
   ┌─ SPI 传感器（可选，最多 2 片）────────────────────┐│
   │ SCK  ────────────┤ GPIO18│                        ││
   │ MISO ────────────┤ GPIO19│  (10k 上拉)            ││
   │ MOSI ────────────┤ GPIO23│                        ││
   │ CS0  ────────────┤ GPIO4 │                        ││
   │ CS1  ────────────┤ GPIO13│                        ││
   └──────────────────┤       │                        ││
                      │       │                       │
   板载 LED           │ GPIO2 │                       │
                      │ GND ──┴─ 所有 GND 必须共地    │
                      └──────────────────────────────┘
```

供电要点：

1. **所有 GND 必须连在一起**（接收机、电调、舵机、MPU6050、ESP32）。共地不良是"信号乱跳"的头号原因。
2. **舵机/电调不要从 ESP32 的 3V3 取电**：堵转电流能到 2 A，会把 ESP32 拉复位。用 BEC/UBEC 供电，
   只把信号线接到 GPIO25/26。
3. ESP32 用 USB 供电即可（开发板自带 LDO）；船上建议 5 V BEC → VIN，同时给接收机供电。
4. MPU6050 尽量远离电调与大电流走线，I2C 线超过 20 cm 时把上拉降到 2.2 kΩ 或降速到 200 kHz。

---

## 4. 目录结构

```
ESP32BoatControl/
├── platformio.ini              构建配置（板型、分区表、编译开关）
├── include/
│   ├── app_config.h            ★ 引脚分配 + 外设参数 + 网络/遥测默认值 + 参数出厂值
│   ├── app.h                   状态机/状态结构/控制任务接口
│   ├── PID.h                   位置式 PID（抗饱和 + 微分低通 + 角度环绕）
│   ├── attitude.h              姿态解算与融合（互补 / 卡尔曼）
│   ├── imu.h                   ★ 多 IMU 抽象层（I2C/SPI、5 种型号、自动探测、手工配置）
│   ├── pwm_input.h             接收机 PWM 输入（RMT）
│   ├── pwm_output.h            执行器 PWM 输出（LEDC）
│   ├── params.h / param_store.h 运行期参数表 / NVS 掉电保存
│   ├── link.h                  ★ 统一链路层（串口/TCP/BLE 多路复用）
│   ├── net_link.h              WiFi（STA/AP + TCP 服务端 + UDP 广播）
│   ├── ble_link.h              BLE NUS 透传
│   ├── telemetry.h             $HB / $TLM / $IMU 遥测帧
│   └── sys_time.h              esp_timer 微秒时基
├── src/                        同名 .cpp 实现 + main.cpp（setup/loop + 双核任务）
├── host/                       ★ Python 地面站（后端 boatlink.py + 前端 gui.py + CLI + mock + 自测）
├── docs/PORTING.md             ★ 移植说明：模块映射、RTOS/时序设计、踩坑细节
├── docs/PCB_DESIGN_GUIDE.md    ★ PCB 设计思路：怎么从芯片手册读出画法、布局/布线/检查清单
├── hardware/                   ★ 载板 KiCad 工程（导入立创EDA专业版即可）+ 生成/检查脚本
├── test/                       PlatformIO 单元测试目录（预留）
└── lib/                        PlatformIO 私有库目录（未使用）
```

---

## 5. 构建与烧录

### 5.1 platformio.ini 关键项

| 配置 | 值 | 原因 |
| --- | --- | --- |
| `platform` | `espressif32@7.0.1` | 固定版本，避免换版本后 RMT/BLE 行为漂移 |
| `board` | `esp32dev` | ESP32-WROOM-32 / DevKitC 同款定义（4 MB、240 MHz） |
| `framework` | `arduino` | Arduino-ESP32 v2.0.17（ESP-IDF 4.4.7） |
| `board_build.partitions` | **`huge_app.csv`** | WiFi + Bluedroid BLE 两个协议栈就占 ~1.6 MB，默认 1.31 MB 分区**放不下**；huge_app 给 app 3 MB |
| `build_flags` | `-Wall -Wextra`、`-DCORE_DEBUG_LEVEL=0`、`-DAPP_FW_VERSION=...` | 打开告警、关内核调试打印、版本号从构建系统注入 |

> `huge_app.csv` 没有 OTA 分区（app 独占 3 MB）。本工程不用 OTA；若要 OTA，请改用
> `default.csv` 并关掉 BLE（或换 NimBLE）以把固件压到 1.3 MB 以内。

### 5.2 编译结果（本机实测）

```
RAM:   [==        ]  19.1% (used 62620 bytes from 327680 bytes)
Flash: [=====     ]  51.2% (used 1610453 bytes from 3145728 bytes)
========================= [SUCCESS] =========================
```

`-Wall -Wextra` 下无任何告警。RAM 里剩下的 ~260 KB 堆供 WiFi(~50 KB)+BLE(~100 KB)+
任务栈（控制 8 KB + 遥测 6 KB）使用，实测余量充足。

### 5.3 烧录

- 正常情况：USB 线插上，`pio run -t upload` 自动进下载模式。
- 若提示 "Failed to connect / Timed out waiting for packet header"：
  **按住 BOOT（GPIO0）不放 → 点一下 EN → 松开 BOOT**，再烧。
- 烧完按 EN 复位；串口 115200 看到 `ESP32BoatControl ready. type 'help'` 即正常。
- 想整片擦除（恢复出厂分区）：`pio run -t erase`。

---

## 6. 软件架构（双核/任务/模块）

### 6.1 任务划分

| 核 | 任务 | 优先级 | 周期 | 干什么 |
| --- | --- | --- | --- | --- |
| core1 | `boat_ctrl` | 19 | 200 Hz（5 ms） | 采样接收机（RMT）+ IMU、状态机、PID、PWM 输出 |
| core1 | Arduino `loopTask` | 1 | ~1 kHz | 链路收发、命令解析、`NET_Task`（TCP 收发）、NVS 自动保存、状态灯 |
| core0 | `boat_telem` | 2 | `telemhz`（默认 20 Hz） | 组 `$HB`+`$TLM` 帧并推送给订阅了遥测的链路 |
| core0 | WiFi / BT 协议栈 | IDF 内置 | — | 802.11、lwIP、Bluedroid |

**为什么控制环要单独一个任务**：Arduino 的 `loop()` 里一次 NVS 写入、一次 `dump`、
一次 TCP 发送都可能占用几毫秒；如果 200 Hz 控制跟着 `loop()` 走，dt 抖动会直接变成
积分/微分误差。把控制钉在 core1 的高优先级任务，WiFi/BLE 在 core0，互不抢占；
`dt` 仍然用 `esp_timer` **实测**（不假设 5 ms），并在 `$TLM.loop` 里如实上报。

### 6.2 模块与数据流

```
        ┌─────────────── core1: boat_ctrl (200Hz) ───────────────┐
GPIO32/33 │ pwm_input(RMT) ─┐                                   │
 MPU6050  │ attitude(I2C)  ─┼─► app 状态机 ─► PID ─► pwm_output(LEDC) ─► GPIO25/26
          └─────────────────┘         ▲                        │
                                      │ 状态快照（读）           │
        ┌─────────────── core0: boat_telem ─────────────────────┐
        │ telemetry ─► $HB + $TLM ─► LINK_SendTelemetry()        │
        └──────────────────────────┬────────────────────────────┘
                                   │
   ┌───────────────────────────────┼───────────────────────────────┐
   │  link.cpp（统一链路层：行组装 / 命令队列 / sink 广播）          │
   └───┬───────────────┬───────────────────┬───────────────────────┘
   USB 串口(GPIO1/3)  WiFi-TCP:5765      BLE-NUS           UDP:5766 广播
                                     （6E400001…）        （只发）
```

- 命令从任意一条链路进来都进同一个队列，由 `loopTask` 解析；
- 命令应答广播给**所有**链路（多端同时看结果）；遥测只发给**订阅了遥测**的链路
  （TCP/BLE 一连接就订阅，串口默认不订阅，用 `telem on` 打开）。

---

## 7. 控制律与状态机

控制律与 STM32 版**逐行一致**（只在 `PID.cpp` 里换成 C++ 编译单元，算法没改）：

- 油门：摇杆直接映射到 `idle~thrmax`；
- 方向舵：`中心 + 方向符号 ×(中位微调 + 摇杆前馈 + PID)`
  - **SINGLE**：内环把偏航角速度拉到 0（纯阻尼），摇杆直接叠舵量；
  - **CASCADE**：摇杆积分成目标航向角，外环（角度）输出期望角速度，内环（角速度）输出舵量；
- PID：位置式 + **条件积分抗饱和** + **微分作用于测量值**（避免目标阶跃冲击）+ 微分一阶低通；
  内外环的 `kp/ki/kd`、积分上下限、微分低通截止频率都是运行期参数；
- 状态机：`INIT → WAIT_ARM → ARMED ⇄ FAILSAFE`，IMU 掉线进 `SENSOR_FAULT`（每 2 s 自动重试），
  任意状态可切 `BENCH`（台架直控）。

| 状态码 | 名称 | 含义 | 状态灯（GPIO2） |
| --- | --- | --- | --- |
| 0 | INIT | 初始化 | 常亮 |
| 1 | WAIT_ARM | 等油门回最低并保持 | 5 Hz 闪 |
| 2 | ARMED | 已解锁，PID 工作 | 常亮 |
| 3 | FAILSAFE | 接收机丢信号 | 10 Hz 快闪 |
| 4 | BENCH | 台架调试 | 1 Hz 慢闪 |
| 5 | FAULT | IMU 异常 | 2 Hz |

安全策略：接收机丢帧超过 `fsms`（默认 120 ms）→ 立即 FAILSAFE（油门怠速、舵回中）；
上电/复位瞬间硬件输出就已经是安全态（LEDC 先写占空比再启动）；
`stop` 命令、心跳超时、拔掉上位机都会让输出回到安全态。

### 7.1 多 IMU 与融合（ESP32 新增）

| 环节 | 做法 |
| --- | --- |
| 探测 | I2C 扫 0x68/0x69/0x6A/0x6B（读 WHO_AM_I）；SPI 对 CS0/CS1 分别按两种协议试探 |
| 零偏 | `cal` 时**逐个传感器**各自校准（装机方向、器件个体差异都在这里吸收） |
| 后处理 | 每个传感器独立做软件低通（`imulpf`）→ 扣自己的零偏 → 死区（`imudz`） |
| 陀螺融合 | 所有可用传感器**等权平均**（N 个独立噪声，平均后噪声降 √N，这是控制环真正受益的地方） |
| 姿态融合 | 每个传感器的加速度计算 roll/pitch，模长超出 0.6~1.6 g 的剔除；剩下的取平均 |
| 互补滤波 | `fuse=0` 或只有 1 个传感器：θ = α(θ+ωdt) + (1−α)θ_acc（**与 STM32 版一致，PID 参数不用重调**） |
| 卡尔曼 | `fuse=2` 或 `fuse=1` 且 ≥2 个传感器：每轴 2 状态（角度 + 零偏），陀螺预测、加速度计观测，观测噪声 `R/n` |

卡尔曼参数（`fuse/kfqa/kfqb/kfr`）都可在线调：

- `kfqa`（Q_angle，默认 3.0 deg²/s）：调大 → 更信任加速度计，收敛快但抗震动差；
- `kfqb`（Q_bias，默认 10.0 deg²/s³）：调大 → 允许零偏漂移更快；
- `kfr`（R，默认 80.0 deg²）：调大 → 更信任陀螺（姿态更平滑，但修正慢）。

> 提示：船体增稳只用到 **偏航角速度**（陀螺 Z 轴），所以"多传感器融合"对控制最直接的收益是
> **陀螺噪声降到 1/√N**；roll/pitch 的卡尔曼融合主要用于地面站显示和将来的横滚增稳。

---

## 8. 通信协议：四条链路同一套命令

**ASCII 文本，每行以 `\n` 结束（兼容 `\r\n`），不区分大小写，空格或逗号分隔。**
串口 115200 8N1；TCP 端口 5765；BLE 走 NUS 特征；UDP 5766 只发不收。

### 8.1 即插即调

| 事件 | 设备行为 |
| --- | --- |
| 没有任何上位机数据 | **静默**，正常工作（普通遥控船），不主动发数据 |
| 收到任意一行命令（含 `hello`/`hb`） | 进入**调参模式**，回 `$READY` 握手帧 + `OK tuning mode on` |
| 调参模式下每 1 s 内有数据 | 保持调参模式（上位机每 0.2 s 发一次 `hb`） |
| 超过 `APP_HOST_TIMEOUT_MS`（1 s）无数据 | 退出调参模式：撤销台架、输出回安全态，回 `$BYE,heartbeat timeout` |
| 收到 `bye` | 立即退出调参模式，回 `$BYE,host bye` |

> 注意：**遥测推送与调参模式是两个独立开关**。TCP/BLE 连上后设备就主动推 `$HB/$TLM`
> （否则"只连上看数据"就没意义了）；调参模式只决定"台架命令是否被接受"。
> 串口链路为了保持 STM32 版的"不刷屏"行为，默认**不**主动推送，需要 `telem on`。

### 8.2 机器可读帧

| 帧 | 方向 | 格式 |
| --- | --- | --- |
| `$READY` | 设备→上位机 | `$READY,<proto>,<fw>,<参数个数>,esp32` |
| `$HB` | 设备→上位机 | `$HB,<proto>,<tuning>,<state>,<armed>,<imu>,<rcok>,<rcT>,<rcR>,<outT>,<outR>,<gz×10>,<yaw×10>,<pidus>,<运行秒>`（**与 STM32 版逐字段一致**） |
| `$TLM` | 设备→上位机 | key=value 扩展帧，见第 9.2 节 |
| `$NET` | 设备→上位机 | `$NET,<mode>,<ip>,<port>,<clients>,<rssi>,<ble_on>,<ble_conn>,<ssid>`（`mode`=off/ap/sta/connecting，`ssid` 在最后） |
| `$IMU` | 设备→上位机 | `$IMU,n=<可用>,nf=<失败>,fuse=<0\|1\|2>,kf=<0\|1>,sz=<槽位>,s0=<type>:<bus>:<pin>:<ok>,...`，见 [docs/IMU_PROTOCOL.md](docs/IMU_PROTOCOL.md) |
| `$P` | 设备→上位机 | `$P,<参数名>,<数值>`（`dump` 的响应，末尾跟 `OK dump <个数>`） |
| `$F` | 设备→上位机 | `$F,stored=..,loaded=..,count=..,saves=..`（参数存储状态） |
| `$BYE` | 设备→上位机 | `$BYE,<原因>` |
| `OK …` / `ERR …` | 设备→上位机 | 命令应答 |
| `$WIFI` / `$LINK` / `$BLE` | 设备→上位机 | 异步事件：`$WIFI,mode=sta,ssid=..,ip=..`、`$LINK,event=tcp_connect,...`、`$BLE,event=connect` |

`$HB` 示例：`$HB,1,1,2,1,1,1,1520,1480,1600,1512,-123,456,78,37`
（proto1，调参中，ARMED，已解锁，IMU 在线，接收机有效，rc 1520/1480 µs，输出 1600/1512 µs，
角速度 −12.3 °/s，航向 45.6°，PID 修正 78 µs，运行 37 s）。

### 8.3 命令表

| 命令 | 作用 |
| --- | --- |
| `help` / `version` / `status` | 帮助 / 版本与引脚 / 实时状态 |
| `hello` | 握手，回 `$READY` |
| `hb` | 心跳，回 `$HB`（同时维持调参模式） |
| `tlm` | 立即回一帧 `$TLM` |
| `dump` / `get <n>` / `set <n> <v>` | 参数读全部 / 读一个 / 写一个（也支持直接 `<n> <v>`） |
| `save` / `load` / `defaults` / `flash` | 存 NVS / 从 NVS 读 / 恢复出厂 / 查看存储状态 |
| `mode single\|cascade` | 控制模式 |
| `kp ki kd`、`kimin kimax klpf` | 内环增益、积分限幅、微分低通 |
| `akp aki akd`、`akimin akimax aklpf` | 外环增益、积分限幅、微分低通 |
| `imulpf`、`imudz` | IMU 读数低通、陀螺死区 |
| `maxrate` / `ff` / `trim` / `deadband` | 目标角速度 / 前馈 / 中位微调 / 死区 |
| `rcmin rcmax rcmid rchalf` | 接收机行程标定 |
| `idle thrmax rudmid rudhalf` | 执行器行程标定 |
| `rudinv <0\|1>` | 舵机反转（绕中位镜像，掉电保存） |
| `armus` / `armms` / `fsms` | 解锁油门上限 / 保持时间 / 丢信号判定 |
| **`net`** | 网络状态，回 `$NET` |
| **`wifi <ssid> <pass>`** | 保存 WiFi 账号并重连（存 NVS） |
| **`wifi on\|off\|status`** | WiFi 开关/状态 |
| **`ble on\|off\|status`** | BLE 广播开关/状态 |
| **`telem <0~50>` / `telem on\|off`** | 遥测推送频率（0=关闭主动推送） |
| **`udpb on\|off`** | UDP 广播遥测开关 |
| **`imu`** | 传感器列表 + 融合状态，回 `$IMU` 帧 |
| **`imu scan`** | 重新探测（I2C 扫描 + 两个 SPI 片选试探） |
| **`imu auto`** | 清除手工配置，回到自动探测 |
| **`imu add i2c <addr> <type>`** | 手工添加 I2C 传感器（`0x6a`、`6a`、`68` 都按十六进制；`106` 这种三位按十进制） |
| **`imu add spi <cs> <type>`** | 手工添加 SPI 传感器（cs 是 GPIO 号） |
| **`imu del <index>` / `imu info <index>`** | 删除手工项 / 查看单个传感器原始值与零偏 |
| **`fuse <0\|1\|2>`、`kfqa/kfqb/kfr`** | 融合方式与卡尔曼参数（也是普通参数，可用 `set`） |
| `zero` / `cal` | 航向清零 / 陀螺零偏校准（必须静止且未解锁） |
| `bench on\|off` | 台架调试（忽略接收机，上位机直接控制） |
| `thr <us>` / `rud <us>` | 台架模式下直接给输出脉宽 |
| `stop` | 立即安全态并退出解锁 |
| `bye` / `reset` | 退出调参模式 / 软复位 ESP32 |

> `bench` 同时接受 `on/off`、`1/0`、`true/false`（原 STM32 版只认数字，
> 地面站发 `bench on` 会被 `atoi` 解析成 0 反而关掉台架——这个 bug 在本次移植中修掉了）。

---

## 9. 遥测：WiFi / BLE / UDP 怎么用

### 9.1 三种链路

| 链路 | 默认 | 地面站连法 | 特点 |
| --- | --- | --- | --- |
| **WiFi-TCP** | 开 | `--tcp 192.168.4.1:5765`（或 `esp32-boat.local:5765`） | 双向：遥测 + 调参；多客户端（最多 4 个）同时看 |
| **BLE-NUS** | 开 | `--ble ESP32BoatControl`（需 `pip install bleak`） | 双向；手机 nRF Connect / Serial Bluetooth Terminal 可直接用 |
| **UDP 广播** | 开 | `--udp 5766 --monitor` | **只发不收**，5 Hz；只想看数据/多机同时监控时用 |

WiFi 默认行为：**没有配置过账号时自动开热点**（`ESP32BoatControl` / `boat1234` / `192.168.4.1`）；
配置过账号则先连路由器，**15 s 连不上自动降级成热点**（现场永远不会失去入口）。
连上路由器后支持 mDNS：`esp32-boat.local:5765`。

```text
# 让设备连上现场路由器（SSID/密码不能有空格）
wifi MyRouter 12345678
net                 # 看 $NET：mode=sta ip=192.168.1.37 ...
```

改回热点：`wifi off` 再 `wifi on`（没有账号时会开热点）；或 `wifi <ssid> <pass>` 重新配置。
`ble off` 可以关掉 BLE（省电、降低射频共存干扰），`ble on` 恢复广播。

> ⚠️ **安全**：TCP/BLE 是**明文、无鉴权**的链路，同网段任何人都能发控制命令。
> 只在比赛/自有场地使用；不要把 5765 端口映射到公网。

### 9.2 `$TLM` 扩展帧字段

```
$TLM,proto=2,up=<秒>,st=<0..5>,arm=<0|1>,imu=<0|1>,rc=<0|1>,
     thr=<us>,rud=<us>,othr=<us>,orud=<us>,
     gz=<dps×10>,yaw=<deg×10>,pid=<us>,roll=<deg×10>,pit=<deg×10>,sp=<dps×10>,
     mode=<0|1>,rssi=<dBm>,tcp=<客户端数>,ble=<0|1>,heap=<KB>,loop=<控制周期µs>,fw=<版本>
```

| 字段 | 含义 | 单位/换算 |
| --- | --- | --- |
| `proto` | 遥测协议版本（当前 2） | — |
| `up` | 运行秒数 | s |
| `st` / `arm` | 状态码 / 是否解锁 | 见 7 节状态表 |
| `imu` / `rc` | IMU 在线 / 接收机有效 | 0/1 |
| `thr` / `rud` | 接收机脉宽 | µs |
| `othr` / `orud` | 实际输出脉宽 | µs |
| `gz` / `yaw` | 偏航角速度 / 航向角 | ÷10 得 °/s、° |
| `pid` | PID 输出的舵量修正 | µs |
| `roll` / `pit` | 横滚 / 俯仰角 | ÷10 得 ° |
| `sp` | 内环期望角速度（串级模式下是外环输出） | ÷10 得 °/s |
| `mode` | 0=single，1=cascade | — |
| `rssi` | WiFi 信号强度（AP 模式/未连接为 0） | dBm |
| `tcp` | TCP 客户端数量 | 个 |
| `ble` | BLE **是否已有连接**（开关状态在 `$NET.ble_on`） | 0/1 |
| `heap` | 剩余堆内存 | KB |
| `loop` | 控制环实测周期滑动平均 | µs（200 Hz ≈ 5000） |
| `fw` | 固件版本 | — |
| `imus` | 参与融合的传感器个数 | 个 |
| `fuse` | 融合方式参数（0/1/2） | — |
| `kf` | 本周期实际是否在用卡尔曼 | 0/1 |

地面站按 key 解析：**未知 key 忽略、缺 key 保留旧值**，所以以后加字段不会把旧上位机搞崩。

### 9.3 推送规则与频率

| 链路 | 默认是否推送 | 频率 | 说明 |
| --- | --- | --- | --- |
| USB 串口 | **否** | — | 保持即插即调；`telem on`（=20 Hz）或 `telem 10` 打开 |
| TCP | 是 | `telemhz`（默认 20 Hz） | 有客户端连上才组帧 |
| BLE | 是 | 约 22 Hz（大 MTU）/ 约 4 Hz（默认 23 字节 MTU） | 小 MTU 时自动降速，避免堵住控制指令 |
| UDP | 是 | 5 Hz（20 Hz ÷ 4） | 只广播 `$TLM` |

`telem 0` 关闭主动推送（仍可用 `hb` / `tlm` 查询）。频率是参数 `telemhz`，会掉电保存。

---

## 10. 参数表与掉电保存

- 参数表共 **37 项**（STM32 版的 32 项 + 遥测 `telemhz` + 融合 `fuse/kfqa/kfqb/kfr`），名字与 `dump` 输出的键名一致；
- 改动后 **静默 2 s 自动写入 NVS**（`autosave=1`，默认开），也可以 `save` 立即写；
- 上电自动载入；`defaults` 恢复出厂并写回；`load` 丢弃未保存改动重新读；
- 存储格式：`magic('BOAT') + 版本 + 参数个数 + CRC32 + 按参数表顺序的 float 数组`，
  校验不过就用出厂默认值；**新参数只能追加在表尾**（按序号存储，中间插入会让旧参数错位）；
- NVS 自带磨损均衡；写入前比对新旧镜像，内容没变就不写，省擦写次数。

```text
flash                 # $F,stored=1,loaded=1,count=33,saves=4
set kp 2.8            # 下一控制周期立即生效
save                  # 立刻落盘（不等 2s）
```

> 担心频繁调参磨损 Flash：`set autosave 0`，改成手动 `save`。

---

## 11. 首次上电自检（台架流程）

**务必先拆桨/垫空船体**，按顺序做：

1. **只上 USB，不接电调**：串口应看到引脚表 + `ESP32BoatControl ready`；`status` 里 `imu=1`。
   接着发 `imu` 确认传感器列表（`s0=mpu6050:i2c:68:1` 这种）。若 `n=0`，看第 15 节；
   如果传感器接的是非默认 CS/地址，用 `imu add ...` 手工指定后 `cal` 重新校准。
2. **接接收机（先不接电调/舵机）**：给接收机上电、对码，`status` 里应看到
   `rc: thr=1000us (period 20000us) rud=1500us`，`rc=1`。摇杆动，数值跟着变。
   周期不是 20 ms（50 Hz）也正常，100~250 Hz 都支持。
3. **校准陀螺**：船体静止，发 `cal`（约 0.4 s）。之后 `status` 的 `gz` 应稳定在 0 附近。
4. **标定执行器行程**（不接桨）：`idle 1000`、`thrmax 2000`、`rudmid 1500`、`rudhalf 500`，
   然后 `bench on` → `thr 1100` / `rud 1600` 看舵机/电调响应；`bench off`。
   - `bench` 模式下 1 s 没有新命令会自动回安全态（防拔线狂奔）。
5. **确认 FAILSAFE**：断开接收机电源，1 s 内 `$HB` 的 `st` 变 3、`othr` 回到 `idle`。
6. **确认方向**：轻推方向舵摇杆，船头应往摇杆方向偏；反了就用 `rudinv 1`（立即生效、掉电保存），
   只偏一点用 `trim` 微调。
7. **确认陀螺符号**：手持船体快速转一圈，`gz` 的正负要与实际转向一致；反了改
   `include/app_config.h` 的 `APP_GYRO_YAW_SIGN`（−1/+1）后重烧。
8. **遥测联调**：`net` 看 IP；地面站 `--tcp <ip>:5765` 连上，确认遥测面板有数据、
   `loop` 在 5000 µs 左右（WiFi 满速时也不应超过 7000）。
9. **最后**接电调（拆桨！），确认上电油门在最低、解锁后电机才转。

---

## 12. 与 STM32 版的对应关系

| 功能 | STM32F103 版 | ESP32 版 | 兼容性 |
| --- | --- | --- | --- |
| 控制律 / PID | `PID.c`，200 Hz | `PID.cpp`，逐行一致 | ✅ 行为不变 |
| 姿态 | MPU6050 + 14 字节突发读 | **5 种型号 × I2C/SPI，最多 4 个**；单传感器仍用原互补滤波，≥2 个自动卡尔曼融合 | ✅ 单传感器行为不变 |
| 接收机输入 | TIM1/TIM3 输入捕获（1 µs） | **RMT 硬件采样**（1 µs，环形缓冲） | ✅ 数值语义一致 |
| 执行器输出 | TIM2 双路 PWM（1 µs 比较值） | **LEDC 50 Hz/16 bit**（0.3 µs 分辨率） | ✅ 对外 API 不变 |
| 参数存储 | Flash 最后一页 + CRC32 | **NVS（Preferences）+ 同一套镜像格式/CRC** | ✅ 参数表顺序兼容 |
| 串口 | USART1 + DMA 双缓冲 | UART0（USB 桥）+ 行缓冲 + 多 sink | ✅ 115200 8N1 |
| 命令/协议 | ASCII + `$HB/$P/$F/$READY/$BYE` | 完全相同 + 新增 `$TLM/$NET` 与 6 组命令 | ✅ 旧地面站可直接用 |
| 上位机 | `host/`（串口） | 照抄 + 四链路 + 遥测面板 + CSV 记录 | ✅ 串口行为不变 |
| 遥测 | 无（只有应答式心跳） | **WiFi-TCP / BLE / UDP 广播主动推送** | ➕ 新增 |
| 多核 | 单核 | 控制 core1 / 遥测 core0 | ➕ 新增 |

需要注意的行为差异：

1. `reset` 变成 `ESP.restart()`（不再复位 STM32），语义一致；
2. `flash` 命令仍在，返回 `$F`，但底层是 NVS（`saves` 计数保留）；
3. 串口上**不会**再有"设备主动发遥测"的行为，除非 `telem on`；
4. `dump` 不再阻塞几十毫秒（没有 DMA 忙等），但仍是逐行发送；

---

## 13. 关键实现与踩坑记录

1. **RMT 环形缓冲而不是 ISR 计数**：ESP32 没有 STM32 那种输入捕获定时器。
   用 `rmt_driver_install()` 建 RX 环形缓冲，驱动在"低电平超过 5 ms"时把整帧 item
   交给我们（`xRingbufferReceive`）。全程硬件计时，抖动 12.5 ns，且不怕 WiFi/BLE 中断延迟。
   1 MHz 时钟分频让 `duration` 直接就是微秒数，和 STM32 版的 1 µs 时基完全同语义。
2. **LEDC 占空比换算**：没有"微秒寄存器"，`duty = pulse_us × 65536 / 20000`；
   16 bit 分辨率下每 LSB ≈ 0.3 µs，比舵机死区还细。先写占空比再启动，杜绝上电竞态宽脉冲。
3. **RMT 下拉顺序**：`rmt_config()` 内部会调 `gpio_set_direction()`，个别 IDF 版本会顺带
   复位上下拉配置，所以 `pinMode(INPUT_PULLDOWN)` 必须放在 `rmt_config()` **之后**。
4. **NVS 替代 Flash 页**：省掉解锁/擦页/写半字/回读比对，且 NVS 有磨损均衡与掉电原子性；
   仍然保留 `magic + version + count + CRC32` 的镜像格式，参数表按序号存，升级固件不丢参数。
5. **双核与实时性**：控制任务 core1/优先级 19，遥测 core0/优先级 2。WiFi/BLE 的协议栈
   回调都在 core0，`LINK_SubmitLine()` 用 `xQueueSend(..., 0)` 非阻塞投递，
   **绝不在协议栈上下文里跑控制逻辑**。
6. **TCP 反压**：`net_tcp_write()` 用 `availableForWrite()` 预判，客户端不读数据时**直接丢帧**，
   不允许遥测任务卡在 `write()` 上（否则整船遥测被一个死客户端拖死）。
7. **BLE 分片与自适应限速**：单包载荷 = MTU−3；协商到大 MTU 时一帧一包（22 Hz），
   只有默认 23 字节时一帧要切十几片，自动降到 4 Hz，并把 `delay(3)` 放在分片之间。
8. **断线重广播**：Bluedroid 连接后会自动停止广播，断线必须在回调里 `startAdvertising()`，
   否则"连过一次就再也搜不到设备"。
9. **SoftAP 兜底**：STA 15 s 连不上自动开热点；`WIFI_OFF` 时把 TCP 服务端/UDP 都停掉，
   避免"关了 WiFi 还在监听端口"的怪现象。
10. **状态快照**：控制任务写、遥测任务读。结构体成员都是 ≤32 位且对齐的标量，
    ESP32 上单条指令原子访问，最多出现"字段之间差一拍"，对遥测显示无影响（不做重量级加锁）。
11. **`bench on` 的 `atoi` 坑**（原项目也中招）：`atoi("on") == 0`，于是 `bench on` 实际是
    **关闭**台架模式，随后 `thr/rud` 全部报 `ERR bench mode required`。现已同时接受
    `on/off/1/0/true/false`。
12. **分区表**：WiFi + Bluedroid 两个协议栈把固件顶到 1.61 MB，默认 1.31 MB app 分区
    直接链接失败；换 `huge_app.csv`（3 MB app）解决。
13. **两个芯片族的寄存器差异**：MPU6050 的 `0x1D` 是 **FF_THR（自由落体阈值）**，
    只有 MPU6500/9250 才是 `ACCEL_CONFIG2`；LSM6DS3TR-C 的数据从 `0x22` 起是
    **陀螺在前、加速度在后**（与 InvenSense 相反）且为小端。按型号分支处理，写错会得到
    "能读出数但完全不正确"的怪现象。
14. **SPI 无地址，探测靠 CS**：只能对配置里的 CS（默认 GPIO4/13）试探；CS 接了别的脚就
    探测不到，此时用 `imu add spi <cs> <type>` 指定。MISO 必须上拉（内置已开），否则
    没插传感器时读到随机值可能被误判成"未知器件"。
15. **扫描不能阻塞控制环**：`imu scan` 要几十毫秒，感知路径用 `try-lock`，
    拿不到锁就跳过这一拍（`dt` 实测、$TLM 的 `loop` 会体现），绝不把 5 ms 的控制周期拖成 50 ms。
16. **扫描后保留零偏**：重新扫描时按 (总线,引脚) 把已校准的零偏接回去，
    否则 `imu add` 之后船会立刻开始漂。

---

## 14. 已知限制

- **没有磁力计**：MPU6050/MPU6500/MPU9250（AK8963 未使用）与 LSM6DS3TR-C 都没有可用的
  航向参考，`cascade` 模式的航向角是陀螺积分出来的，会缓慢漂移（通常每分钟几度）。
  串级适合"保持当前航向"的短时机动，不能当绝对罗盘；长时间跑直线用
  `single` 模式，或定期 `zero` 清零。**多装几个 IMU 也不会修正这个漂移**（它们测的都是角速度），
  只会把噪声降下来。
- **上电校准时间随传感器数线性增加**：每个传感器 400 点 × 1 ms，2 个约 0.8 s、4 个约 1.6 s，
  期间船必须静止（`cal` 同理）。
- **SPI 默认只探测 2 片**（CS0/CS1）。要接第 3 片 SPI，需在 `app_config.h` 增加 CS 宏
  并扩展 `src/imu.cpp` 里的 `spi_cs[]` 表（I2C 侧最多 2 个地址）。
- **不同型号混装时按"同向安装"处理**：融合层不做安装方向矩阵，装反了就是反的
  （可改 `APP_GYRO_YAW_SIGN`/`APP_ACCEL_*_SIGN`，但那是对全部传感器生效）。
- **WiFi + BLE 同时开**：ESP32 单射频，两者共存会分时占用，功耗与延迟都会上升。
  只用一个时建议关掉另一个（`ble off` 或 `wifi off`），遥测频率也别开太高。
- **BLE 吞吐**：默认 MTU 下遥测只有 ~4 Hz（见 9.3）；手机上把 MTU 协商到 200+ 才有 20 Hz。
- **无 OTA**：`huge_app` 分区没有 OTA 槽位。需要 OTA 请换分区表并压缩固件（关 BLE 或换 NimBLE）。
- **明文链路**：TCP/BLE 无加密无鉴权，仅限自有局域网。
- **未在实物上闭环验证**：本文所有引脚/协议/时序都在编译与逻辑层面验证过
  （固件编译通过、上位机 94 项自测通过、TCP 端到端跑通），但**没有上真船飞过**。
  首次务必按第 11 节台架流程逐项确认。
- **参数表 33 项上限 48 槽**：再加参数仍有余量；超过 48 项需要改 `param_store.cpp` 的
  `STORE_MAX_PARAMS`（同时旧板子的参数会因长度不符而回落默认值）。

---

## 15. 排障 FAQ

| 现象 | 排查方向 |
| --- | --- |
| 状态灯 2 Hz 慢闪（FAULT），`imu=0` | 先发 `imu` 看 `$IMU`：`n=0` 说明一个都没探到 → 查 I2C 供电/接线（GPIO21=SDA、GPIO22=SCL、AD0 接地）、SPI 的 CS 是否接了 4/13；接的不是默认脚就用 `imu add spi <cs> <type>` |
| `$IMU` 里出现 `unknown` | 器件应答了但 WHO_AM_I 不认识（例如 0x68 上挂的是 DS3231 时钟）。换正确型号或用 `imu add` 明确指定；若型号确实不在支持列表，需要改 `src/imu.cpp` 的识别表 |
| `imu add` 后该槽位 `ok=0` | 地址/CS 或型号写错；`imu info <i>` 看 err 计数；确认 SPI 模式 3、1 MHz，以及 CS 平时为高 |
| 接了 2 个传感器但 `kf=0` | `fuse=1` 且只有 1 个读数正常时本来就不用卡尔曼；`set fuse 2` 可强制；再不行看 `$IMU` 里是否有 `ok=0` 的槽位 |
| 卡尔曼姿态抖 / 反应慢 | `kfr` 调大更信任陀螺（更平滑但修正慢），`kfqa` 调大更信任加速度计；先保证船体静止时 `gz` 稳定 |
| 上电要等 1~2 秒才有数据 | 正常：每个传感器 400 点零偏校准（约 0.4 s/个），4 个就要 1.6 s；期间船必须静止 |
| `rc=0`、`rc: thr=0` | 接收机没对码/信号线没插；确认接 **GPIO32(CH1) / GPIO33(CH2)**；若用了 5 V 接收机，检查分压电阻 |
| 摇杆方向反 | 接收机两路对调（GPIO32↔GPIO33），或改 `app_config.h` 的通道映射 |
| 舵机方向反（打舵方向与船头偏转相反） | `rudinv 1`（立即生效、掉电保存）；只偏一点用 `trim` 微调 |
| 船体自转时越修越偏 | 陀螺符号反了：改 `APP_GYRO_YAW_SIGN`（−1/+1）后重烧 |
| 上电电调一直响/不启动 | 电调需要 1000 µs 低速信号解锁：确认 `idle` 与实际一致，且上电时油门摇杆在最低；少数电调要求 5 V 逻辑，加 74HCT125 |
| 连不上 WiFi | `net` 看 `mode`：`connecting` 说明在连路由器（15 s 超时会自动转 `ap`）；`ap` 模式请连热点 `ESP32BoatControl`/`boat1234`，地面站填 `192.168.4.1:5765` |
| TCP 连上了但看不到遥测 | 串口链路默认不推（正常）；TCP 一连接就推。若 `telemhz=0`（被 `telem 0` 关过）就只应答 `hb`/`tlm`：`telem 20` |
| 地面站显示"等待心跳应答" | 串口选错/被占用；或设备正卡在 `cal`（0.4 s）；WiFi 模式下检查 IP 与 5765 端口、路由器是否开启了 AP 隔离 |
| BLE 搜不到设备 | `ble status` 看是否 `advertising`；连过一次后断线会自动重广播（已处理）；手机端先"忘记设备"再重扫 |
| BLE 遥测很慢（~4 Hz） | 正常：默认 MTU 23 字节，一帧要切十几片。用支持 MTU 协商的 App（nRF Connect 里 Request MTU 247）或改用 WiFi |
| `loop` 远大于 5000 µs | WiFi/BLE 抢占或 NVS 写入；把 `telemhz` 降到 10、`ble off`，或检查是否有大量 `dump` |
| 烧录报 "Failed to connect" | 按住 BOOT → 点 EN → 松 BOOT 再烧；换条能传数据的 USB 线（有些线只有电） |
| 烧录后不断重启 | 看串口 panic 信息；多数是供电不足（舵机从 3V3 取电）或 GPIO 接了 strapping 脚 |
| 参数被改乱 / 想回出厂 | `defaults`（RAM + NVS 都回默认），或用地面站「从文件写入…」灌回备份的参数表 |
| `save` 报 `ERR nvs save failed` | NVS 分区满/损坏：`pio run -t erase` 整片擦除后重烧（参数会丢） |

---

## 16. 版本与文件清单

- 固件版本：`1.0.0-esp32`（`version` 命令查看；`platformio.ini` 的 `-DAPP_FW_VERSION` 可改）
- 调参协议：**proto 1**（与 STM32 版一致：ASCII 命令 + `$READY/$HB/$P/$F/$BYE`）
- 遥测协议：**proto 2**（`$TLM` 扩展帧 + `$NET` + `$IMU` 传感器列表）
- IMU：MPU6050 / MPU6500 / MPU9250（I2C）/ MPU6500、LSM6DS3、LSM6DS3TR-C（SPI），最多 4 个，
  自动探测 + 手工指定，单传感器互补滤波 / 多传感器卡尔曼融合（`fuse` 切换）
- 硬件：YwRobot ESP32 EZ / ESP32-WROOM-32，4 MB Flash，Arduino-ESP32 v2.0.17（IDF 4.4.7）
- 地面站：`host/`（`boatlink.py` 后端 + `gui.py` 前端 + `cli.py` + `mock_device.py` + `selftest.py`）
  参数表文件格式仍为 `STM32BoatControl.params` v1（JSON），可与 STM32 版互相导入导出
- 参考资料：
  - 控制律/协议/参数的原始设计见 [../../STM32BoatControl/README.md](../../STM32BoatControl/README.md)
  - 移植细节（模块映射、时序、取舍）见 [docs/PORTING.md](docs/PORTING.md)
  - 多 IMU 帧格式与命令契约见 [docs/IMU_PROTOCOL.md](docs/IMU_PROTOCOL.md)
  - 载板硬件（引脚定义/BOM/导入步骤）见 [hardware/ESP32BoatControl_Carrier/README_PCB.md](hardware/ESP32BoatControl_Carrier/README_PCB.md)
  - PCB 设计思路（怎么从手册读出画法）见 [docs/PCB_DESIGN_GUIDE.md](docs/PCB_DESIGN_GUIDE.md)
  - 地面站用法见 [host/README.md](host/README.md)
