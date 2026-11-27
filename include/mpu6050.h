/**
 * @file    mpu6050.h
 * @brief   MPU6050 最小寄存器驱动（I2C，ESP32 Wire）。
 *
 * 为什么自己写而不用第三方库
 * --------------------------
 *  STM32 版用的是 third/MPU6050-master 驱动（还带一个 Kalman 实现），但它：
 *   - 把量程写死 ±250°/s（气垫船急转时容易饱和）；
 *   - 比例因子是 double，在无 FPU 的 Cortex-M3 上很慢（原作者改成了 float）；
 *   - 上电只做 WHO_AM_I 自检，量程/滤波还要上层再写一遍寄存器。
 *  ESP32 版直接把"自检 + 唤醒 + 量程 + 采样率 + DLPF + 14 字节突发读"做成
 *  一个最小驱动（约 100 行），不引入任何外部依赖，离线也能编译。
 */
#ifndef MPU6050_H
#define MPU6050_H

#include <stdint.h>

class TwoWire;

/* MPU6050 寄存器地址（数据手册 RM-MPU-6000A / PS-MPU-6000A） */
#define MPU6050_REG_SMPLRT_DIV   (0x19U)
#define MPU6050_REG_CONFIG       (0x1AU)
#define MPU6050_REG_GYRO_CONFIG  (0x1BU)
#define MPU6050_REG_ACCEL_CONFIG (0x1CU)
#define MPU6050_REG_ACCEL_XOUT_H (0x3BU)
#define MPU6050_REG_PWR_MGMT_1   (0x6BU)
#define MPU6050_REG_WHO_AM_I     (0x75U)
/** WHO_AM_I 期望值（去掉了最低位，兼容 MPU6050/MPU6500 的差异写法） */
#define MPU6050_WHO_AM_I_VALUE   (0x68U)

/** 一次突发读的字节数：ax,ay,az,temp,gx,gy,gz 共 14 字节 */
#define MPU6050_FRAME_LEN        (14U)

/**
 * @brief 绑定 I2C 总线并做 WHO_AM_I 自检 + 唤醒
 * @param wire 已 begin() 的 TwoWire（本模块不负责 pinMode/Wire.begin）
 * @param addr 7 位地址（AD0 接地 = 0x68）
 * @return 1 = 找到并唤醒成功；0 = 器件无应答
 */
uint8_t MPU6050_Init(TwoWire &wire, uint8_t addr);

/** 写一个寄存器（返回 1 成功） */
uint8_t MPU6050_WriteReg(uint8_t reg, uint8_t value);

/** 读一个寄存器（返回 1 成功） */
uint8_t MPU6050_ReadReg(uint8_t reg, uint8_t *value);

/**
 * @brief 一次性读取加速度 + 陀螺原始值（14 字节突发读，保证同一采样时刻）
 * @param accel 输出：加速度原始值 [ax, ay, az]
 * @param gyro  输出：陀螺原始值 [gx, gy, gz]
 * @return 1 = 成功
 */
uint8_t MPU6050_ReadRaw(int16_t accel[3], int16_t gyro[3]);

#endif /* MPU6050_H */
