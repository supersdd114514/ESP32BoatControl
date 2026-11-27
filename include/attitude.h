/**
 * @file    attitude.h
 * @brief   姿态解算：多 IMU 读数后处理 + 互补滤波 / 卡尔曼融合。
 *
 * 能力与限制
 * ----------
 *  - 陀螺 Z 轴角速度（°/s）是增稳控制的主输入；
 *  - 航向角 yaw 由 Z 轴角速度积分得到。没有磁力计（MPU6050/6500/9250 的 AK8963 本工程
 *    未使用；LSM6DS3TR-C 根本没有磁力计），因此 yaw 只能做短期参考，长时间会缓慢漂移
 *    （这是物理限制，不是算法问题）。串级模式用于"保持当前航向"，不能当绝对罗盘；
 *  - roll/pitch 由加速度计 + 陀螺融合得到。
 *
 * 两种融合方式（运行期参数 `fuse` 切换）
 * --------------------------------------
 *  - **互补滤波**（fuse=0，或只有一个传感器时）：θ = α(θ + ω·dt) + (1-α)·θ_accel。
 *    这就是 STM32 版原来的算法，PID 参数可以原样沿用；
 *  - **卡尔曼融合**（fuse=2，或 fuse=1 且传感器数 ≥2）：每个轴一个 2 状态卡尔曼
 *    （角度 + 陀螺零偏），陀螺做预测、加速度计做观测；
 *    多个传感器的角速度先做等权平均（降噪 √N 倍），加速度计角度也平均后再作为观测，
 *    观测噪声 R 自动除以传感器个数（`kfr / n`）。
 *
 *  所以"接一个传感器"和"接多个传感器"走的是同一套代码：1 个时退化成原来的互补滤波，
 *  2 个以上时自动切到卡尔曼融合（`fuse=1` 默认值就是这个行为）。
 */
#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdint.h>

/** 姿态状态快照 */
typedef struct
{
    float gyro_dps[3];    /**< 融合后的三轴角速度 (°/s)，已扣除零偏 */
    float accel_g[3];     /**< 融合后的三轴加速度 (g) */
    float yaw_deg;        /**< 航向角 (°)，积分得到，会漂移 */
    float roll_deg;       /**< 横滚角 (°) */
    float pitch_deg;      /**< 俯仰角 (°) */
    float yaw_rate_dps;   /**< 已按安装方向修正的偏航角速度 (°/s) */
    uint32_t error_count; /**< 累计 I2C/SPI 通信失败次数 */
    uint8_t ready;        /**< 1 = 至少一个传感器可用 */
    uint8_t sensor_count; /**< 参与融合的传感器个数 */
    uint8_t kalman;       /**< 1 = 当前正在用卡尔曼融合 */
} attitude_state_t;

/**
 * @brief 初始化 IMU 层（自动探测/手工配置）并做上电零偏校准
 * @return 1 = 至少一个传感器可用；0 = 一个都没有（此时控制不会解锁）
 * @note  阻塞约 0.4s（逐传感器校准），要求船体静止
 */
uint8_t ATT_Init(void);

/**
 * @brief 配置读数软件低通与陀螺死区（由参数表驱动，改参数后实时生效）
 * @param lpf_hz      低通截止频率(Hz)，默认 30Hz；<= 0 表示只用芯片内部 DLPF
 * @param deadzone_dps 陀螺读数死区(°/s)：|角速度| 小于该值按 0 处理；0 = 关闭
 */
void ATT_SetFilter(float lpf_hz, float deadzone_dps);

/**
 * @brief 配置融合方式与卡尔曼参数（由参数表驱动）
 * @param mode     0=只用互补滤波，1=自动(≥2 个传感器才用卡尔曼)，2=强制卡尔曼
 * @param q_angle  过程噪声 Q_angle (deg²/s)
 * @param q_bias   陀螺零偏过程噪声 Q_bias (deg²/s³)
 * @param r_meas   观测噪声 R (deg²)，多传感器时实际用 R/个数
 */
void ATT_SetFusion(uint8_t mode, float q_angle, float q_bias, float r_meas);

/** 融合方式参数原值（0/1/2） */
uint8_t ATT_GetFusionMode(void);

/** 当前是否真的在用卡尔曼（受参数与传感器个数共同决定） */
uint8_t ATT_IsKalmanActive(void);

/** 参与融合的传感器个数 */
uint8_t ATT_GetSensorCount(void);

/**
 * @brief 采样一次并更新姿态（建议每个控制周期调用一次）
 * @return 1 = 本次至少一个传感器采样成功
 * @note  连续失败达到阈值后会把 ready 清 0，上层据此进入传感器故障保护
 */
uint8_t ATT_Update(void);

/**
 * @brief 重新校准陀螺零偏（逐个传感器分别校准）
 * @param samples 采样点数（每点间隔 APP_IMU_CALIB_DELAY_MS），要求静止
 */
void ATT_CalibrateGyro(uint16_t samples);

/** 把当前航向角清零或设置为指定值（串级模式下作为"当前航向"基准） */
void ATT_ResetYaw(float yaw_deg);

/** 偏航角速度 (°/s，已扣除零偏并按安装方向修正) */
float ATT_GetYawRateDps(void);

/** 航向角 (°)，范围 [-180, 180) */
float ATT_GetYawDeg(void);

/** 横滚角 / 俯仰角 (°) */
float ATT_GetRollDeg(void);
float ATT_GetPitchDeg(void);

/** 至少一个传感器是否可用 */
uint8_t ATT_IsReady(void);

/** 读取完整状态快照 */
const attitude_state_t *ATT_GetState(void);

#endif /* ATTITUDE_H */
