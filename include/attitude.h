/**
 * @file    attitude.h
 * @brief   MPU6050 姿态传感器封装：陀螺/加速度读取、零偏校准、航向角积分。
 *
 * 能力与限制
 * ----------
 *  - 陀螺 Z 轴角速度（°/s）是增稳控制的主输入；
 *  - 航向角 yaw 由 Z 轴角速度积分得到。MPU6050 **没有磁力计**，
 *    因此 yaw 只能做短期参考，长时间会缓慢漂移（这是物理限制，不是算法问题）。
 *    所以串级模式用于"保持当前航向"，不适合当作绝对罗盘使用；
 *  - roll/pitch 由加速度计 + 陀螺做互补滤波得到，供调试观察或扩展横滚增稳。
 *
 * 量程
 * ----
 *  陀螺量程与换算系数在 app_config.h 中配置（默认 ±2000°/s，16.4 LSB/°/s），
 *  上电时写入 GYRO_CONFIG 寄存器；读取用一次 14 字节突发读，
 *  保证加速度、温度、陀螺来自同一采样时刻。
 */
#ifndef ATTITUDE_H
#define ATTITUDE_H

#include <stdint.h>

/** 姿态状态快照 */
typedef struct
{
    float gyro_dps[3];    /**< 三轴角速度 (°/s)，已扣除零偏 */
    float accel_g[3];     /**< 三轴加速度 (g) */
    float yaw_deg;        /**< 航向角 (°)，积分得到，会漂移 */
    float roll_deg;       /**< 横滚角 (°)，互补滤波 */
    float pitch_deg;      /**< 俯仰角 (°)，互补滤波 */
    float yaw_rate_dps;   /**< 已按安装方向修正的偏航角速度 (°/s) */
    uint32_t error_count; /**< 累计 I2C 通信失败次数 */
    uint8_t ready;        /**< 1 = 传感器在线且数据可用 */
} attitude_state_t;

/**
 * @brief 初始化 MPU6050 并做上电零偏校准（阻塞约 400ms，要求船体静止）
 * @return 1 = 成功，0 = 传感器未找到（此时后续控制不会解锁）
 */
uint8_t ATT_Init(void);

/**
 * @brief 配置读数软件低通与陀螺死区（由参数表驱动，改参数后实时生效）
 * @param lpf_hz      低通截止频率(Hz)，默认 30Hz；<= 0 表示只用芯片内部 DLPF
 * @param deadzone_dps 陀螺读数死区(°/s)：|角速度| 小于该值按 0 处理；0 = 关闭
 */
void ATT_SetFilter(float lpf_hz, float deadzone_dps);

/**
 * @brief 采样一次并更新姿态（建议每个控制周期调用一次）
 * @return 1 = 本次采样成功
 * @note  连续失败达到阈值后会把 ready 清 0，上层据此进入传感器故障保护
 */
uint8_t ATT_Update(void);

/**
 * @brief 重新校准陀螺零偏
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

/** 传感器是否可用 */
uint8_t ATT_IsReady(void);

/** 读取完整状态快照 */
const attitude_state_t *ATT_GetState(void);

#endif /* ATTITUDE_H */
