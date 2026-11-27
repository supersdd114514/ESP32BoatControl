# 移植说明：STM32F103 → ESP32（WROOM-32）

本文记录 **STM32BoatControl → ESP32BoatControl** 的移植决策、模块映射与工程细节，
面向"要改这块固件的人"。使用说明见仓库根目录 [README.md](../README.md)。

---

## 1. 移植目标与约束

| 目标 | 约束 |
| --- | --- |
| 控制律、参数含义、调参协议**行为不变** | 不允许改 PID 数学、不允许改参数名与默认值 |
| 地面站可以**照抄** | 同一个 ASCII 行协议；`$HB` 字段顺序一个都不能变 |
| 新增 BLE 或 WiFi 遥测 | 两条都做，且**不破坏**"即插即调"的串口体验 |
| 硬件是普通 ESP32-WROOM-32 开发板 | 不用 PSRAM、不用外扩 Flash、不依赖任何第三方库 |
| 离线可编译 | 只用 Arduino-ESP32（IDF 4.4）自带组件 |

因此移植策略是：**保留 `app` / `pid` / `params` 三层与协议，替换"外设层"，再加"链路层"**。

---

## 2. 模块映射表

| STM32 文件 | ESP32 文件 | 处理方式 | 关键差异 |
| --- | --- | --- | --- |
| `Core/Inc/app_config.h` | `include/app_config.h` | 改写 | 引脚全部集中于此；新增网络/遥测默认值；参数默认值原样保留 |
| `Core/Src/app.c`（1459 行） | `src/app.cpp` | 移植 + 扩展 | 状态机/控制律/命令原样；收发改走 `LINK_*`；新增 `net/wifi/ble/telem/udpb/tlm` |
| `Core/Src/PID.c` | `src/PID.cpp` | **逐行照搬** | 只改成 C++ 编译单元 |
| `Core/Src/params.c` | `src/params.cpp` | 照搬 | 描述表末尾追加 `telemhz`（33 项） |
| `Core/Src/flash_param.c` | `src/param_store.cpp` | 重写实现 | Flash 页擦写 → NVS `Preferences`；镜像格式与 CRC32 保留 |
| `Core/Src/attitude.c` | `src/attitude.cpp` | 移植 + 扩展 | 单传感器互补滤波保留；新增多传感器融合与每轴 2 状态卡尔曼 |
| `third/MPU6050-master` | `src/imu.cpp` | **重写并扩展** | 去掉第三方驱动与 Kalman 实现；支持 MPU6050/6500/9250 + LSM6DS3/DS3TR-C，I2C 与 SPI，自动探测 + 手工配置 |
| `Core/Src/pwm_input.c` | `src/pwm_input.cpp` | 重写 | TIM 输入捕获 → RMT 环形缓冲（1 MHz 时基） |
| `Core/Src/pwm_output.c` | `src/pwm_output.cpp` | 重写 | TIM2 PWM → LEDC（50 Hz / 16 bit，µs API 不变） |
| `Core/Src/uart_debug.c` | `src/link.cpp` | 重写为多链路 | 单串口 DMA → 行组装 + 命令队列 + 多 sink 广播 |
| `Core/Src/sys_time.c` | `src/sys_time.cpp` | 重写 | DWT 周期计数 → `esp_timer_get_time()` |
| `Core/Src/main.c` | `src/main.cpp` | 重写 | `while(1)` 调度 → 双核 FreeRTOS 任务 |
| （无） | `src/net_link.cpp` | 新增 | WiFi STA/AP + TCP 服务端 + UDP 广播 + mDNS |
| （无） | `src/ble_link.cpp` | 新增 | BLE NUS（Nordic UART Service）透传 |
| （无） | `src/telemetry.cpp` | 新增 | `$HB` + `$TLM` 组帧与推送任务 |
| `host/*.py` | `host/*.py` | 照抄 + 扩展 | 新增 TCP/UDP/BLE 传输、遥测面板、CSV 记录；串口行为不变 |

---

## 3. 外设层替换细节

### 3.1 接收机输入：TIM 输入捕获 → RMT

STM32 的做法是 PWM Input 模式：上升沿复位计数器，CCR1=周期、CCR2=脉宽，
每帧一次中断。ESP32 没有等价的捕获定时器，但有 **RMT（Remote Control Transceiver）**：

```text
rmt_config(RX, clk_div=80 → 1MHz, idle_threshold=5000µs, filter=100µs)
      ↓
rmt_driver_install(ringbuf = 1000 items)
      ↓
每帧（高 1000~2000µs + 低 ~18ms）→ 一条 ringbuffer item
      ↓
控制任务里 xRingbufferReceive(非阻塞) → 解析 (level0,duration0)(level1,duration1)
```

- `clk_div = 80` 让 `duration` 单位就是 **µs**，与 STM32 的 1 µs 时基同语义，
  所以 `APP_RC_PULSE_MIN_US` 等常量、合理性检查代码可以原样保留；
- 帧结束由**硬件空闲判定**（>5 ms 无跳变），不依赖软件超时；
- 毛刺滤波 100 µs（比 STM32 的 IC 滤波 1.8 µs 更狠），正好滤掉电机 PWM 串扰；
- 每 2 s 检查一次"完全没有新数据就重启一次 RMT"，等价于 STM32 重新挂中断的兜底。

一个容易踩的坑：`rmt_config()` 会调 `gpio_set_direction()`，某些 IDF 版本会顺带复位
上下拉配置，所以 `pinMode(INPUT_PULLDOWN)` 要放在 `rmt_config()` **之后**。

### 3.2 执行器输出：TIM2 → LEDC

STM32 把比较值直接当微秒写进 CCR（1 MHz 时基）。LEDC 没有"微秒寄存器"：

```c
duty = (pulse_us * 65536) / 20000;   // 50Hz、16bit → 0.3µs/LSB
ledcSetup(ch, 50, 16); ledcAttachPin(pin, ch); ledcWrite(ch, duty);
```

对外接口仍然只暴露"脉宽 µs"（`PWM_OUTPUT_WriteBothUs`），所以 `app.cpp` 零改动。
上电顺序保持"先写占空比 → 再启动输出"，避免第一个周期输出 0 µs 或满油门。

### 3.3 参数存储：Flash 页 → NVS

STM32 版要自己解锁、擦 1 KB 页、按半字编程、回读比对。ESP32 的 NVS 自带磨损均衡与
掉电原子性，直接用 `Preferences` 存一个 blob 即可，且**不用关心分区表里代码占多大**。

保留了原设计的两个好性质：

1. 镜像格式 `magic('BOAT') + version + count + CRC32 + float[]`（按参数表顺序），
   所以新参数只能追加在表尾；
2. 写前比对新旧镜像，内容没变就不写（调参时反复 `set` 同一值是常态）。

### 3.4 时基

`esp_timer_get_time()` 是 64 位、1 µs、不回绕。为了复用"无符号差值自动处理回绕"的老代码，
`SYS_TIME_Micros()` 把它截成 `uint32_t`（71.6 min 回绕一次）；需要绝对时间时用
`SYS_TIME_UptimeSeconds()`（64 位换算，不回绕）。

---

## 4. 并发与实时性

### 4.1 为什么控制环要独立任务

Arduino `loop()` 跑在 core1 的 `loopTask`（优先级 1），里面要做：链路收发、命令解析、
TCP 收发、NVS 写入、状态灯。任何一项都可能占用几毫秒；200 Hz 控制（5 ms 一拍）
若跟着 `loop()` 走，`dt` 抖动会直接变成积分/微分误差。

```text
core1  boat_ctrl   prio 19   vTaskDelayUntil(5ms)  → APP_ControlStep(dt)
core1  loopTask    prio  1   APP_Update()          → LINK/NET/NVS/LED
core0  boat_telem  prio  2   TELEM_Task            → $HB + $TLM
core0  WiFi/BT 协议栈（IDF 自带）
```

`dt` 仍然用 `esp_timer` **实测**（不是假设 5 ms），并在 `$TLM.loop` 里上报滑动平均，
地面站据此判断控制环是否被拖慢。

### 4.2 跨任务/跨核数据

| 共享对象 | 写者 | 读者 | 保护方式 |
| --- | --- | --- | --- |
| 命令队列 | 串口(loopTask)、TCP(loopTask)、BLE(BT 任务) | loopTask | FreeRTOS `Queue`（`xQueueSend(...,0)` 非阻塞） |
| 参数表 `boat_params_t` | loopTask（命令） | 控制任务/遥测 | 32 位对齐标量，单指令原子；`revision` 计数触发重配置 |
| 状态快照 `app_status_t` | core1 控制任务 | core0 遥测 | 同上（每字段原子；允许"字段差一拍"） |
| sink 表 / 发送 | loopTask、遥测任务 | — | `s_tx_mutex` 串行化，一次一帧 |
| WiFi 客户端表 | loopTask（只在 `NET_Task` 里） | 遥测任务（只读计数） | 计数为 8 位原子量；写操作只在 loopTask |

设计原则：**协议栈回调里只做"进队列"，绝不跑控制逻辑**。

### 4.3 反压（backpressure）

- **TCP**：`availableForWrite()` 不够就**丢掉这一帧给该客户端**，绝不阻塞遥测任务
  （否则一个不读数据的客户端能把整船遥测拖死）；
- **BLE**：`notify` 有流控，按 MTU 自适应限速（大 MTU 22 Hz / 小 MTU 4 Hz）；
- **命令应答**：同步写，但应答都很短（1~2 个 BLE 分片）。

---

## 5. 遥测设计

### 5.1 为什么保留 `$HB` 再新增 `$TLM`

`$HB` 是旧地面站唯一的实时数据源，字段顺序被硬编码解析（15 段）。
直接扩展它会让旧地面站解析错位，所以：

- `$HB` **原样保留**（15 字段，旧地面站不改一行就能用 WiFi/BLE 读）；
- 新增 `$TLM`，用 **key=value** 风格：加字段只要追加，旧上位机按 key 取值不受影响；
- 每帧 `$HB`+`$TLM` 一次性写进缓冲再发出，保证两帧"同源同刻"。

### 5.2 订阅模型

| 链路 | 默认订阅遥测 | 打开方式 |
| --- | --- | --- |
| 串口 | ❌ | `telem on` / `telem <hz>`（同时把 `telemhz` 设为该值） |
| TCP | ✅（有客户端就连上即推） | `telem 0` 关闭 |
| BLE | ✅（订阅了 CCCD 才真正发） | `ble off` |
| UDP | ✅（5 Hz 广播） | `udpb off` |

"设备默认不发数据"的原始承诺只对**串口**保留——因为串口是"插上电脑调参"的链路，
刷屏会干扰手工敲命令；而 TCP/BLE 连接本身就是"我要看数据"的明确意图。

### 5.3 `telem_needed()` 的作用

`LINK_AnyTelemSink()` 只看 sink 的订阅标志，而 TCP sink 一注册就是"订阅"状态。
若直接用它，没有客户端时也会以 20 Hz 空转组帧。所以遥测任务再判断一次
"有没有具体接收者"（串口开遥测 / 有 TCP 客户端 / BLE 已连 / UDP 广播开），
没有就 100 ms 睡一觉。

---

### 5.4 多 IMU 抽象层与融合（后续追加）

**为什么要抽象层**：原实现 `attitude.cpp` 直接调 `MPU6050_ReadRaw()`。要多支持 5 种型号 × 2 种
总线之后，两个芯片族的差异会污染姿态算法：

| 项 | InvenSense（6050/6500/9250） | ST（LSM6DS3 / DS3TR-C） |
| --- | --- | --- |
| WHO_AM_I | 0x75 → 0x68/0x70/0x71 | 0x0F → 0x69/0x6A |
| 数据起点 | 0x3B，14 字节（加速度+温度+陀螺） | 0x22，12 字节（**陀螺+加速度**，顺序相反） |
| 字节序 | 大端 | **小端** |
| 陀螺刻度 | 16.4 LSB/(°/s) | 0.070 (°/s)/LSB |
| 加速度刻度 | 16384 LSB/g | 0.000061 g/LSB |
| 配置陷阱 | 0x1D 在 6050 上是 FF_THR，只有 6500/9250 是 ACCEL_CONFIG2 | FS 编码非单调（FS_XL=01 是 ±16g） |

所以 `imu.cpp` 把"总线 + 寄存器 + 刻度"全部收敛成一张表，向外只暴露
`gyro_dps[] / accel_g[]`；`attitude.cpp` 只依赖这个接口。

**探测策略**：I2C 能扫地址，一定自动；SPI 没有地址，只能对**已知 CS**（默认 GPIO4/13）
按两种协议试探。接的不是默认 CS 时自动探测会漏，用 `imu add spi <cs> <type>` 指定，
配置存 NVS。手工模式下列表里**只会**用用户指定的槽位（不会和自动探测混在一起）。

**融合设计**：

```text
每个传感器: 低通(imulpf) → 扣自己的零偏 → 死区(imudz)
陀螺:      N 个等权平均  → 噪声降 √N（控制环真正受益的点）
加速度:    各自算 roll/pitch，模长 0.6~1.6g 之外的剔除 → 平均
融合:       n=1 或 fuse=0 → 互补滤波（与 STM32 版逐行一致）
            n≥2 且 fuse≠0 → 每轴 2 状态卡尔曼，观测噪声 R/n
```

**卡尔曼实现**（`kf_update()`，经典两状态模型）：

```text
预测: angle += dt*(gyro - bias)
      P00 += dt*(dt*P11 - P01 - P10 + Q_angle)
      P01 -= dt*P11 ; P10 -= dt*P11 ; P11 += Q_bias*dt
更新: y = meas - angle ; S = P00 + R/n ; K = P/S
      angle += K0*y ; bias += K1*y ; P = (I - K) P
```

`n` 同时承担"多传感器融合"与"观测可信度"两个角色：R/n 等价于先做逆方差加权再做卡尔曼更新，
数学一致但实现简单，且某个传感器被剔除时 n 自动变小、滤波器自然降低对观测的信任。

**并发**：扫描由命令任务发起（持锁改表），感知路径用 **try-lock**：
拿不到锁就跳过这一拍（返回 0），绝不把 5 ms 控制周期拖成几十毫秒；
`IMU_GetActiveCount()` 读的是缓存字节，无锁安全。扫描结束按 (总线,引脚) 把旧零偏接回去。

---

## 6. 安全相关的取舍

1. **上电即安全态**：`PWM_OUTPUT_Init()` 先写占空比再启动；`PWM_OUTPUT_SetIdle()` 在参数载入前
   就调用（不依赖 NVS 里可能被改坏的值）。
2. **心跳超时退出调参模式**：拔掉上位机 1 s 后撤销台架模式并把输出收回安全态，
   与原设计一致——这条在 WiFi 掉线时同样生效（因为"收到数据"才算在线）。
3. **SoftAP 兜底**：STA 连不上 15 s 自动开热点，避免现场"没有入口的砖"。
4. **TCP 客户端上限 4**：满了直接 `stop()` 新连接，防止 RAM 被连接占满。
5. **`wifi off`/`ble off` 真的停**：停 TCP 服务端/UDP socket、断包头、停广播，
   不留"关了还在监听"的幽灵端口。
6. **`bench on` 解析修复**：原代码 `atoi("on")==0` 会把台架**关掉**，地面站的台架按钮实际无效。
   现在接受 `on/off/1/0/true/false`。

---

## 7. 资源占用（本机实测）

```text
RAM:   63 124 / 327 680 B  (19.3%)   ← 静态 + 全局，不含运行时堆
Flash: 1 623 677 / 3 145 728 B (51.6%) ← WiFi + Bluedroid 是大头
```

- 控制任务栈 8 KB，遥测任务栈 6 KB；
- 运行时典型剩余堆 ~140 KB（WiFi ~50 KB + BLE ~100 KB 已占）；
- 分区表必须换 `huge_app.csv`（app 3 MB），默认 1.31 MB 会链接失败。

---

## 8. 如果要继续改

| 想做的事 | 改哪里 |
| --- | --- |
| 换引脚 | `include/app_config.h` 第三节（`APP_PIN_*`），并在 README 引脚表同步 |
| 加参数 | `params.h` 结构体**末尾**加字段 → `params.cpp` 描述表末尾加一行 → `app_config.h` 加默认值 → `params.cpp` 的 `PARAM_ResetDefaults()` 加赋值 |
| 加命令 | `src/app.cpp` 的 `app_console_handle()`（前缀常量不要和参数名冲突） |
| 加遥测字段 | `src/telemetry.cpp` 的 `TELEM_BuildTLM()` 末尾追加 `key=value`；地面站按 key 解析，无需改旧代码 |
| 换传感器（ICM20602 等） | 在 `src/imu.cpp` 里加一个型号分支：`imu_identify()` 的 ID 映射 + `imu_configure()` 的寄存器序列 + `imu_read_sample()` 的字节布局与量程换算；`attitude.cpp` 完全不用动 |
| 加第 3 片 SPI 传感器 | `app_config.h` 加 `APP_PIN_IMU_CS2`，并在 `src/imu.cpp` 的 `spi_cs[]` 表里加一项 |
| 换 BLE 栈省 Flash | 用 NimBLE-Arduino 替换 `ble_link.cpp` 的 Bluedroid 实现（接口不变），固件可压到 ~1.1 MB，就能用默认分区 + OTA |
| 支持 SBUS/PPM | 仿照 `pwm_input.cpp` 写一个串口/边沿解析，在 `app.cpp` 里替换 `PWM_INPUT_GetPulseUs()` 的数据源 |

---

## 9. 参考资料

- MPU6050 寄存器与量程：数据手册 RM-MPU-6000A / PS-MPU-6000A
  （`docs/` 目录下的 PDF 是同类 IMU 的规格书，寄存器布局基本兼容，仅作参考，不参与编译）
- ESP-IDF 4.4 RMT 驱动：`driver/rmt.h`、`driver/include/driver/rmt.h`
- Arduino-ESP32 2.0.17：`libraries/BLE`（NUS 透传）、`libraries/WiFi`、`libraries/Preferences`
- 原 STM32 工程的设计说明：`../../STM32BoatControl/README.md`（控制律、协议、参数逐项解释）
