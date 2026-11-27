/**
 * @file    app_config.h
 * @brief   ESP32 版全局编译期配置：引脚分配、外设参数、控制周期、
 *          遥测/BLE/WiFi 网络默认值，以及所有运行期参数的出厂默认值。
 *
 * 与 STM32 版的区别
 * -----------------
 *  1. 引脚不再由 CubeMX 决定，而是全部集中在本文件（见第三节表格），
 *     改接线只改这里，不用碰其它文件；
 *  2. 接收机 PWM 输入由 TIM 输入捕获改成 **RMT 硬件采样**（1MHz 分辨率，
 *     不占用 CPU、不受 WiFi/BLE 中断影响）；
 *  3. 执行器 PWM 输出由 TIM2 改成 **LEDC**（硬件 PWM，50Hz/16 位，0.3us 分辨率）；
 *  4. 参数掉电保存由"Flash 最后一页 + CRC32"改成 **NVS（Preferences）**，
 *     ESP32 的 NVS 自带磨损均衡与掉电保护，不用自己擦页；
 *  5. 新增 **WiFi + BLE 遥测**：同一套 ASCII 行协议可以走 USB 串口 / TCP /
 *     UDP 广播 / BLE NUS 四种链路（见 link.h），地面站不用改协议。
 *
 * 设计约定
 * --------
 *  - 所有控制运算使用单精度 float（ESP32 有硬件单精度 FPU，比 double 快很多）；
 *  - 运行期可调参数的出厂默认值集中在本文件 APP_DEFAULT_* 宏里，
 *    上电由 params.c 拷贝到可读写结构体，之后可通过串口/地面站在线修改；
 *  - 只把"需要用户现场标定"的量做成运行期参数，硬件接线相关的放这里。
 */
#ifndef APP_CONFIG_H
#define APP_CONFIG_H

#include <stdint.h>

/* ==========================================================================
 * 一、固件标识与时基
 * ========================================================================== */
/** 固件版本（version 命令 / $READY 帧上报）。APP_FW_VERSION 可由 platformio.ini 覆盖 */
#ifndef APP_FW_VERSION
#define APP_FW_VERSION              "1.0.0-esp32"
#endif
/** 硬件描述（version 命令打印，方便现场确认接线） */
#define APP_HW_NAME                 "YwRobot ESP32 EZ (ESP32-WROOM-32, 4MB flash)"
/** 调参协议版本：$HB / $READY 沿用 1，保持与 STM32 版地面站二进制兼容 */
#define APP_PROTOCOL_VERSION        (1U)
/** 遥测协议版本：$TLM 扩展帧的版本号（地面站据此判断字段集） */
#define APP_TELEM_PROTO_VERSION     (2U)

/* ==========================================================================
 * 二、控制循环
 * ========================================================================== */
/** 姿态/控制主循环频率。50Hz 接收机 + 200Hz 控制足够，再高对气垫船无收益 */
#define APP_LOOP_HZ                 (200U)
#define APP_LOOP_PERIOD_US          (1000000U / APP_LOOP_HZ)
#define APP_LOOP_DT_S               (1.0f / (float)APP_LOOP_HZ)
/** 控制任务优先级（FreeRTOS，数值越大越高；WiFi/BLE 在 core0，控制钉在 core1） */
#define APP_CTRL_TASK_PRIORITY      (19U)
/** 遥测任务优先级（低于控制与网络协议栈，丢帧也不能影响控制） */
#define APP_TELEM_TASK_PRIORITY     (2U)
/** 状态灯刷新周期 */
#define APP_LED_PERIOD_MS           (50U)
/** 每次主循环最多处理的串口/网络命令行数，避免大量命令阻塞控制环 */
#define APP_CONSOLE_BURST           (4U)
/** 控制周期统计窗口（用于 $TLM 的 loop 字段） */
#define APP_LOOP_STAT_SAMPLES       (32U)

/* ==========================================================================
 * 三、引脚分配（YwRobot ESP32 EZ / ESP32-WROOM-32 30 针板）
 * --------------------------------------------------------------------------
 *   GPIO32  RMT_RX_CH0   接收机通道1（油门）   PWM 输入   ← 需 3.3V 电平
 *   GPIO33  RMT_RX_CH1   接收机通道2（方向舵） PWM 输入
 *   GPIO25  LEDC_CH0     油门电调 PWM 输出     50Hz，1000~2000us
 *   GPIO26  LEDC_CH1     方向舵机 PWM 输出     50Hz，1500us 中位
 *   GPIO21  I2C_SDA      MPU6050 SDA（400kHz）
 *   GPIO22  I2C_SCL      MPU6050 SCL（400kHz）
 *   GPIO2   GPIO_OUT     状态指示灯（多数 ESP32 开发板板载蓝色 LED，高电平点亮）
 *   GPIO27  LEDC_CH2     预留：第三路 PWM（云台/第二推进器，默认不启用）
 *   GPIO34/35            预留：只输入引脚（可做电流/电压 ADC 采样）
 *
 * 为什么这么选
 * ------------
 *  - 避开 GPIO6~11（SPI Flash 专用，一动就死机）；
 *  - 避开 GPIO0/2/12/15 这类 strapping 引脚做大电流输出（0/2/12/15 上电电平会影响启动模式）；
 *    状态灯接 GPIO2 是开发板出厂接法，LED 经限流电阻到地，不会影响启动；
 *  - 接收机输入选 GPIO32/33：这两个脚**支持内部下拉**，接收机没插时不会浮空捡噪声，
 *    而且它们是 ADC1 通道，将来要采电池电压也方便；
 *  - 执行器输出选 GPIO25/26：无 strapping 功能、支持 LEDC、远离 Flash 与 UART0；
 *  - UART0（GPIO1=TX / GPIO3=RX）保留给 USB 串口调试，不接其它东西。
 *
 * ⚠️ 电平：ESP32 的 IO 只耐 3.3V。接收机/电调/舵机若是 5V 信号，
 *    信号线必须串 1kΩ + 并 2kΩ 分压（或电平转换），否则会打穿 IO。
 * ========================================================================== */
#define APP_PIN_RC1                 (32)   /**< 接收机通道1：油门 */
#define APP_PIN_RC2                 (33)   /**< 接收机通道2：方向舵 */
#define APP_PIN_OUT_THROTTLE        (25)   /**< 油门电调输出 */
#define APP_PIN_OUT_RUDDER          (26)   /**< 方向舵机输出 */
#define APP_PIN_I2C_SDA             (21)   /**< MPU6050 SDA */
#define APP_PIN_I2C_SCL             (22)   /**< MPU6050 SCL */
#define APP_PIN_LED                 (2)    /**< 状态指示灯 */
#define APP_PIN_AUX_PWM             (27)   /**< 预留第三路 PWM（未使用） */
/** 状态灯电平极性：1 = 高电平点亮（板载 LED 接法） */
#define APP_LED_ACTIVE_HIGH         (1)

/** 接收机通道映射（与 pwm_input.h 中枚举顺序一致：0 = RC1/GPIO32，1 = RC2/GPIO33） */
#define APP_RC_CH_THROTTLE          (0U)
#define APP_RC_CH_RUDDER            (1U)

/** RMT 通道号（ESP32 有 8 个 RMT 通道，这里用 0/1 两个做接收） */
#define APP_RMT_CH_RC1              (0)
#define APP_RMT_CH_RC2              (1)
/** RMT 时钟分频：80MHz / 80 = 1MHz，即 1 tick = 1us（与 STM32 版的 1MHz 时基一致） */
#define APP_RMT_CLK_DIV             (80)
/** RMT 空闲判定（tick=1us）：>5ms 无跳变即认为一帧结束 */
#define APP_RMT_IDLE_THRESHOLD      (5000U)
/** RMT 输入毛刺滤波（tick=1us）：窄于 100us 的脉冲直接丢弃 */
#define APP_RMT_GLITCH_FILTER_US    (100U)
/** RMT 接收环形缓冲（item 数），50Hz 下每帧 2 个 item，1000 个够撑 10s */
#define APP_RMT_RX_BUF_ITEMS        (1000U)

/** LEDC 通道分配 */
#define APP_LEDC_CH_THROTTLE        (0)
#define APP_LEDC_CH_RUDDER          (1)
/** LEDC 时基分辨率（位）：50Hz 下 16 位 => 20ms/65536 ≈ 0.3us 的脉宽分辨率 */
#define APP_LEDC_RES_BITS           (16U)
#define APP_LEDC_BASE_FREQ_HZ       (50U)

/* ==========================================================================
 * 四、接收机 PWM 输入
 * ========================================================================== */
/** 单路 PWM 信号的物理有效范围（用于剔除毛刺/其它信号） */
#define APP_RC_PULSE_MIN_US         (500U)
#define APP_RC_PULSE_MAX_US         (2500U)
/** 信号周期有效范围：250Hz ~ 33Hz，覆盖常见遥控器 50Hz/100Hz/200Hz/250Hz */
#define APP_RC_PERIOD_MIN_US        (4000U)
#define APP_RC_PERIOD_MAX_US        (30000U)
/** 超过该时间没有新的上升沿，判定该通道信号丢失（50Hz 信号约丢 6 帧） */
#define APP_RC_STALE_MS             (120U)

/* ==========================================================================
 * 五、执行器 PWM 输出（油门电调 + 方向舵机，50Hz）
 * ========================================================================== */
#define APP_PWM_OUT_PERIOD_US       (20000U)                 /* 50Hz */
#define APP_PWM_OUT_MIN_US          (1000U)                  /* 硬件极限，软件限幅用 */
#define APP_PWM_OUT_MAX_US          (2000U)

/* ==========================================================================
 * 六、IMU（MPU6050 / MPU6500 / MPU9250 / LSM6DS3 / LSM6DS3TR-C）
 * --------------------------------------------------------------------------
 *  I2C 总线（所有型号都支持）
 *    GPIO21 = SDA, GPIO22 = SCL, 400kHz；地址 0x68/0x69（InvenSense）
 *    或 0x6A/0x6B（ST，SA0 决定 0x6A/0x6B）
 *
 *  SPI 总线（MPU6500/MPU9250/LSM6DS3/LSM6DS3TR-C 支持；MPU6050 只有 I2C）
 *    GPIO18 = SCK, GPIO19 = MISO, GPIO23 = MOSI（ESP32 VSPI 默认脚）
 *    GPIO4  = CS0（第一片 SPI 传感器）
 *    GPIO13 = CS1（第二片 SPI 传感器）
 *
 *  ⚠️ SPI 的 CS 平时必须为高电平；ESP32 启动时会读 strapping 脚，
 *     所以这里刻意避开 GPIO0/2/5/12/15 做 CS（GPIO4/13 没有 strapping 功能）。
 *  ⚠️ MISO 建议 10k 上拉到 3V3（内置上拉也开了），否则没插传感器时读到随机值。
 *
 *  自动探测：I2C 一定能扫到；SPI 只能对上面这两个 CS 试探。
 *  CS 接了别的脚 / 传感器地址被改过时，用 `imu add ...` 手工指定（见 README）。
 * ========================================================================== */
/** I2C 7 位地址（Arduino Wire 用 7 位；AD0/SA0 接地 = 0x68 / 0x6A） */
#define APP_IMU_I2C_ADDR            (0x68U)
/** I2C 总线频率：400kHz（14 字节突发读约 0.4ms） */
#define APP_IMU_I2C_HZ              (400000U)
/** 单次 I2C 事务超时 */
#define APP_IMU_I2C_TIMEOUT_MS      (10U)

/** SPI 引脚（ESP32 VSPI） */
#define APP_PIN_IMU_SCK             (18)
#define APP_PIN_IMU_MISO            (19)
#define APP_PIN_IMU_MOSI            (23)
/** 两片 SPI 传感器的片选（最多 2 片；I2C 还能再挂 2 个，共 4 个） */
#define APP_PIN_IMU_CS0             (4)
#define APP_PIN_IMU_CS1             (13)
/** SPI 时钟：MPU6500 寄存器访问上限 1MHz，LSM6DS3 上限 10MHz，统一用 1MHz 最稳 */
#define APP_IMU_SPI_HZ              (1000000U)
/** SPI 模式：两颗芯片都支持 mode 3（CPOL=1, CPHA=1；LSM6DS3TR-C 只支持 mode 3）。
 *  这里写数值 3 而不是 SPI_MODE3，避免 app_config.h 被不含 Arduino.h 的文件先包含时报未定义。 */
#define APP_IMU_SPI_MODE            (3U)

/** 陀螺量程 FS_SEL：0=±250, 1=±500, 2=±1000, 3=±2000 (°/s) */
#define APP_GYRO_FS_SEL             (3U)
/** 与 FS_SEL 对应的换算系数（LSB/(°/s)）：131 / 65.5 / 32.8 / 16.4（InvenSense） */
#define APP_GYRO_LSB_PER_DPS        (16.4f)
/** 加速度量程：0=±2g, 1=±4g, 2=±8g, 3=±16g */
#define APP_ACCEL_FS_SEL            (0U)
#define APP_ACCEL_LSB_PER_G         (16384.0f)
/** ST 芯片的量程选择（与 InvenSense 的编码不同，别混用） */
#define APP_ST_GYRO_FS_SEL          (3U)   /* 3 = ±2000 dps → 70 mdps/LSB */
#define APP_ST_ACCEL_FS_SEL         (0U)   /* 0 = ±2g → 0.061 mg/LSB */
#define APP_ST_GYRO_DPS_PER_LSB     (0.070f)
#define APP_ST_ACCEL_G_PER_LSB      (0.000061f)

/** 数字低通滤波：3 = 44Hz 带宽（陀螺内部采样率 1kHz） */
#define APP_IMU_DLPF_CFG            (3U)
/** MPU6500 的加速度数字低通（ACCEL_CONFIG2，0x1D）：3 = 41Hz */
#define APP_IMU_ACCEL_DLPF_CFG      (3U)
/** MPU6050/6500 采样分频：1kHz / (1+4) = 200Hz，与主循环同频 */
#define APP_IMU_SMPLRT_DIV          (4U)
/** LSM6DS3TR-C 输出速率编码（0x5 = 208Hz，贴近 200Hz 控制环） */
#define APP_ST_ODR_208HZ            (0x5U)
/** 上电陀螺零偏校准采样点数与采样间隔（校准时船必须静止） */
#define APP_IMU_CALIB_SAMPLES       (400U)
#define APP_IMU_CALIB_DELAY_MS      (1U)
/** 连续读失败多少次判定传感器掉线 */
#define APP_IMU_ERROR_LIMIT         (50U)
/** 加速度模长健康区间（g）：超出这个范围说明该传感器在剧烈震动/饱和，本轮不参与融合 */
#define APP_IMU_ACCEL_NORM_MIN      (0.60f)
#define APP_IMU_ACCEL_NORM_MAX      (1.60f)
/** 姿态角互补滤波系数（越大越信任陀螺，越小越信任加速度计）——仅 fuse=0/单传感器时使用 */
#define APP_ATT_COMP_ALPHA          (0.98f)
/** 安装方向修正（硬件级）：只在接线/机械方向整体反了时才改；日常反转请用运行期参数 rudinv */
#define APP_GYRO_YAW_SIGN           (-1.0f)
#define APP_ACCEL_ROLL_SIGN         (+1.0f)
#define APP_ACCEL_PITCH_SIGN        (+1.0f)

/* ---- 卡尔曼融合默认参数（单位都是"度"，已由经典弧度值换算而来） ---- */
/** 融合模式默认：0=只用互补滤波，1=自动（≥2 个传感器才用卡尔曼），2=强制卡尔曼 */
#define APP_DEFAULT_FUSE_MODE       (1U)
/** 过程噪声 Q_angle（deg²/s）：越大越信任加速度计 */
#define APP_DEFAULT_KF_Q_ANGLE      (3.0f)
/** 陀螺零偏过程噪声 Q_bias（deg²/s³）：越大允许零偏漂移越快 */
#define APP_DEFAULT_KF_Q_BIAS       (10.0f)
/** 测量噪声 R（deg²）：越大越信任陀螺；多传感器时实际用 R/活跃数 */
#define APP_DEFAULT_KF_R            (80.0f)

/**
 * 舵机方向的**硬件级**修正：一般为 +1.0f。
 * 日常使用请用运行期参数 `rudinv`（0=正常 / 1=反转），它可通过串口/地面站/参数表修改并掉电保存，
 * 不需要重新编译固件。这里的宏和 rudinv 会相乘，作为最后一道兜底。
 */
#define APP_RUDDER_SIGN             (+1.0f)
/** 舵机反转参数出厂默认值：0 = 正常，1 = 反转（输出绕中位镜像） */
#define APP_DEFAULT_RUDDER_INVERT   (0U)

/* ---- PID 积分限幅 / 微分低通默认值（都可在串口/地面站在线改） ---- */
/** 内环积分限幅 (us)：默认与输出限幅一致（±500us） */
#define APP_DEFAULT_RATE_I_MIN_US       (-500.0f)
#define APP_DEFAULT_RATE_I_MAX_US       (500.0f)
/** 内环微分低通截止频率 (Hz)，0 = 关闭；默认 20Hz */
#define APP_DEFAULT_RATE_D_LPF_HZ       (20.0f)
/** 外环积分限幅 (dps)：默认与输出限幅一致（±maxrate） */
#define APP_DEFAULT_ANGLE_I_MIN_DPS     (-180.0f)
#define APP_DEFAULT_ANGLE_I_MAX_DPS     (180.0f)
/** 外环微分低通截止频率 (Hz)；默认 10Hz */
#define APP_DEFAULT_ANGLE_D_LPF_HZ      (10.0f)
/** MPU6050 读数软件低通截止频率 (Hz)；默认 30Hz，0 = 关闭（只用芯片内部 DLPF） */
#define APP_DEFAULT_IMU_LPF_HZ          (30.0f)
/** MPU6050 陀螺读数死区 (°/s)：|角速度| 小于该值视为 0，抑制零漂噪声；默认 0.05 */
#define APP_DEFAULT_IMU_DEADZONE_DPS    (0.05f)

/* ==========================================================================
 * 七、链路与调参模式（即插即调）
 * ========================================================================== */
/** 命令行最大长度（USB 串口 / TCP / BLE 共用） */
#define APP_UART_LINE_MAX           (96U)
/** 单帧最大发送长度（$TLM 约 200 字节，留余量） */
#define APP_TX_FRAME_MAX            (320U)
/** 调参协议版本，握手/心跳时上报，上位机必须匹配 */
#define APP_PROTOCOL_VERSION_STR    "proto 1 (ASCII cmd + $HB heartbeat, plug-and-tune)"
/**
 * 参数自动保存防抖时间：参数改动后静默这么久没有新改动，就把参数写入 NVS。
 * 设为 0 则关闭自动保存（仍可用 save 命令手动保存）。
 */
#define APP_PARAM_SAVE_DELAY_MS     (2000U)
/**
 * 调参模式保持时间（心跳超时）
 *
 * 设备默认**不发送任何数据**（即插即调，不插上位机就是普通遥控船）。
 * 一旦收到上位机任意一行数据即进入调参模式，之后必须靠上位机周期发心跳(hb)维持；
 * 超过该时间没有任何数据就自动退出调参模式：撤销台架模式、输出回安全态。
 * 建议上位机每 100~250ms 发一次心跳。
 */
#define APP_HOST_TIMEOUT_MS         (1000U)
/** 网络链路（TCP/BLE）接入后会主动推遥测，这条超时用于判断"上位机是否还在" */
#define APP_NET_IDLE_TIMEOUT_MS     (3000U)

/* ==========================================================================
 * 八、遥测与网络
 * ========================================================================== */
/** 遥测默认推送频率（Hz）。0 = 关闭主动推送（只应答 hb/tlm 查询） */
#define APP_DEFAULT_TELEM_HZ        (20.0f)
/** 遥测频率上限（BLE 链路建议 ≤20Hz；$HB+$TLM 两帧约 260 字节） */
#define APP_TELEM_HZ_MAX            (50.0f)
/** WiFi 未配置/连不上时自动开的热点（SoftAP） */
#define APP_WIFI_AP_SSID            "ESP32BoatControl"
#define APP_WIFI_AP_PASS            "boat1234"
#define APP_WIFI_AP_CHANNEL         (6)
#define APP_WIFI_AP_HIDDEN          (0)
/** 连接路由器的超时：超时后自动降级为 SoftAP，避免现场连不上就变砖 */
#define APP_WIFI_STA_TIMEOUT_MS     (15000U)
/** 网络遥控/遥测 TCP 端口（地面站连这个口） */
#define APP_NET_TCP_PORT            (5765U)
/** UDP 遥测广播端口（单向监听，地面站 bind 这个口即可看数据） */
#define APP_NET_UDP_PORT            (5766U)
/** UDP 广播降频系数：每 N 个遥测周期发一次（20Hz / 4 = 5Hz） */
#define APP_NET_UDP_DIVIDER         (4U)
/** TCP 最大同时连接数（一个地面站 + 一个手机 App 之类） */
#define APP_NET_MAX_CLIENTS         (4U)
/** 单个 TCP 客户端单次最多读多少字节（防止一个客户端饿死其它客户端） */
#define APP_NET_READ_CHUNK          (128U)
/** WiFi 主机名（部分路由器/工具里显示这个名字） */
#define APP_NET_HOSTNAME            "esp32-boat"
/** mDNS 主机名（访问 http://esp32-boat.local 或用 esp32-boat.local:5765 连地面站） */
#define APP_NET_MDNS_NAME           "esp32-boat"

/** BLE 设备名（地面站/手机 App 扫描到这个名称） */
#define APP_BLE_DEVICE_NAME         "ESP32BoatControl"
/** BLE 期望 MTU（BLE 默认只有 23 字节，$TLM 需要分片；协商到 517 后一帧一包） */
#define APP_BLE_MTU                 (517U)
/** BLE TX 特征的 notify 分片上限（未协商大 MTU 时按 20 字节切） */
#define APP_BLE_CHUNK_MIN           (20U)

/** 上电默认是否启用 WiFi / BLE 遥测（可在运行时用 wifi/ble 命令开关，并持久保存） */
#define APP_NET_WIFI_ENABLE_DEFAULT (1)
#define APP_NET_BLE_ENABLE_DEFAULT  (1)
/** 上电默认是否开 UDP 广播遥测 */
#define APP_NET_UDP_ENABLE_DEFAULT  (1)

/* ==========================================================================
 * 九、运行期参数出厂默认值（上电由 params.c 载入，可串口在线修改）
 * ========================================================================== */
/** 控制模式出厂默认：0 = 单环角速度阻尼（默认），1 = 串级(航向角 + 角速度) */
#define APP_DEFAULT_CTRL_MODE           (0U)
/** 内环（角速度环）PID：输入 °/s，输出 us 舵量 */
#define APP_DEFAULT_RATE_KP             (2.5f)
#define APP_DEFAULT_RATE_KI             (0.8f)
#define APP_DEFAULT_RATE_KD             (0.0f)
/** 外环（航向角环）PID：输入 °，输出期望角速度 °/s */
#define APP_DEFAULT_ANGLE_KP            (2.0f)
#define APP_DEFAULT_ANGLE_KI            (0.1f)
#define APP_DEFAULT_ANGLE_KD            (0.0f)
/** 摇杆满舵对应的目标角速度（°/s），越大转向越灵活 */
#define APP_DEFAULT_MAX_YAW_RATE        (180.0f)
/** 摇杆前馈系数：摇杆量直接转换成舵量的比例（0~1） */
#define APP_DEFAULT_RUDDER_FF           (0.8f)
/** 方向舵机械中位微调（us），用于抵消舵机/连杆的安装偏差 */
#define APP_DEFAULT_RUDDER_TRIM_US      (0.0f)
/** 接收机通道标定 */
#define APP_DEFAULT_RC_THR_MIN_US       (1000U)
#define APP_DEFAULT_RC_THR_MAX_US       (2000U)
#define APP_DEFAULT_RC_RUD_CENTER_US    (1500U)
#define APP_DEFAULT_RC_RUD_HALF_US      (500U)
#define APP_DEFAULT_RC_DEADBAND_US      (15U)
/** 执行器输出标定 */
#define APP_DEFAULT_OUT_THR_IDLE_US     (1000U)
#define APP_DEFAULT_OUT_THR_MAX_US      (2000U)
#define APP_DEFAULT_OUT_RUD_CENTER_US   (1500U)
#define APP_DEFAULT_OUT_RUD_HALF_US     (500U)
/** 安全策略 */
#define APP_DEFAULT_FS_TIMEOUT_MS       (120U)               /* 接收机丢失判定时间 */
#define APP_DEFAULT_ARM_THROTTLE_US     (1050U)              /* 低于该油门才允许解锁 */
#define APP_DEFAULT_ARM_HOLD_MS         (500U)               /* 油门保持最低的时间 */
/** 参数自动保存开关出厂默认值：1 = 参数改动后自动写入 NVS */
#define APP_DEFAULT_PARAM_AUTOSAVE      (1U)

/* ==========================================================================
 * 十、通用小工具
 * ========================================================================== */
#define APP_ARRAY_LEN(a)            (sizeof(a) / sizeof((a)[0]))

#endif /* APP_CONFIG_H */
