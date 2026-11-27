/**
 * @file    app.h
 * @brief   应用层：状态机 + 控制调度 + 命令解析 + 调参模式（ESP32 版）。
 *
 * 分层
 * ----
 *   main.cpp          初始化外设、创建双核任务（控制 core1 / 遥测 core0）
 *   app.cpp           状态机、控制律、参数热更新、命令解析
 *   pwm_input.cpp     接收机两路 PWM 输入（RMT 硬件采样）
 *   pwm_output.cpp    油门/方向舵两路 PWM 输出（LEDC）
 *   attitude.cpp      MPU6050 姿态解算
 *   PID.cpp           通用 PID
 *   params.cpp        运行期参数表
 *   param_store.cpp   参数掉电保存（NVS）
 *   link.cpp          统一链路层（串口 / TCP / BLE 多路复用）
 *   net_link.cpp      WiFi（STA/AP + TCP 服务端 + UDP 广播）
 *   ble_link.cpp      BLE（NUS 透传）
 *   telemetry.cpp     $HB / $TLM 遥测帧
 *
 * 运行状态
 * --------
 *  INIT -> WAIT_ARM -> ARMED <-> FAILSAFE
 *                  \-> SENSOR_FAULT（IMU 掉线）
 *  任意状态可用命令切到 BENCH（台架调试，直接由上位机给油门/舵量）。
 *
 * 调参模式（即插即调）
 * --------------------
 *  设备默认不向上位机发送任何数据，链路只用来被动接收命令。
 *  收到上位机任意一行数据 -> 进入"调参模式"并回一帧 $READY；
 *  之后靠上位机周期发 `hb` 心跳维持，设备用 $HB 心跳应答（内含调参模式标志与实时状态）；
 *  超过 APP_HOST_TIMEOUT_MS 没收到任何数据 -> 自动退出调参模式（台架模式立即回安全态）。
 *  这样"不插上位机就是普通遥控船，插上即可调参，拔掉自动恢复"。
 *
 *  注意：**遥测推送与调参模式是两个独立开关**。
 *  TCP/BLE 连上后即主动推 $HB/$TLM（地面站 WiFi 模式的用法），
 *  这与"调参模式"是否维持无关；调参模式只影响台架命令是否被接受。
 */
#ifndef APP_H
#define APP_H

#include <stdint.h>

/** 应用状态机 */
typedef enum
{
    APP_STATE_INIT = 0,         /**< 初始化中 */
    APP_STATE_WAIT_ARM = 1,     /**< 等待接收机有效 + 油门最低，输出安全态 */
    APP_STATE_ARMED = 2,        /**< 已解锁，PID 增稳运行 */
    APP_STATE_FAILSAFE = 3,     /**< 接收机信号丢失，输出安全态 */
    APP_STATE_BENCH = 4,        /**< 台架调试：上位机直接控制输出，忽略接收机与 PID */
    APP_STATE_SENSOR_FAULT = 5, /**< IMU 异常，禁止解锁 */
    APP_STATE_COUNT
} app_state_t;

/** 运行状态快照（遥测/调试用） */
typedef struct
{
    app_state_t state;        /**< 当前控制状态 */
    uint8_t armed;            /**< 1 = 已解锁 */
    uint8_t rc_valid;         /**< 两路接收机信号是否有效 */
    uint8_t sensor_ok;        /**< MPU6050 是否在线 */
    uint8_t host_tuning;      /**< 1 = 上位机在线，处于调参模式（靠心跳维持） */
    uint16_t rc_throttle_us;  /**< 接收机油门脉宽 */
    uint16_t rc_rudder_us;    /**< 接收机方向舵脉宽 */
    uint16_t out_throttle_us; /**< 实际输出油门脉宽 */
    uint16_t out_rudder_us;   /**< 实际输出方向舵脉宽 */
    float yaw_rate_dps;       /**< 偏航角速度 (°/s) */
    float yaw_deg;            /**< 航向角 (°) */
    float rate_setpoint_dps;  /**< 内环目标角速度 (°/s) */
    float pid_rudder_us;      /**< PID 输出的方向舵修正量 (us) */
    float roll_deg;           /**< 横滚角 (°)，遥测用 */
    float pitch_deg;          /**< 俯仰角 (°)，遥测用 */
    uint32_t loop_period_us;  /**< 控制环实测周期 (us) 的滑动平均 */
} app_status_t;

/** 初始化全部应用模块（在 Serial.begin / Wire.begin 之后调用）。会阻塞约 0.5s 做陀螺校准 */
void APP_Init(void);

/**
 * @brief 控制任务：按 dt 执行一个控制周期（200Hz，由 main.cpp 的 core1 任务调用）
 * @param dt 距上次调用的时间（秒）
 */
void APP_ControlStep(float dt);

/**
 * @brief 后台任务：链路收发、命令解析、自动保存、调参超时、状态灯、网络轮询
 *        由 Arduino loop()（core1，优先级 1）调用，内部不阻塞
 */
void APP_Update(void);

/** 读取运行状态快照（返回内部结构体指针，只读；跨任务读取请用 APP_GetStatusSnapshot） */
const app_status_t *APP_GetStatus(void);

/** 拷贝一份状态快照（跨任务/跨核读取用，避免读到半更新的结构） */
void APP_GetStatusSnapshot(app_status_t *out);

/** 状态名（遥测/日志用） */
const char *APP_StateName(app_state_t state);

/** 紧急停止：立即输出安全态并退出解锁 */
void APP_EmergencyStop(void);

/** 是否处于调参模式（遥测 $HB 的 tuning 字段） */
uint8_t APP_IsHostTuning(void);

/** 控制环实测周期的滑动平均（us） */
uint32_t APP_GetLoopPeriodUs(void);

/** 串级模式的目标航向角（调试/遥测用） */
float APP_GetYawTargetDeg(void);

#endif /* APP_H */
