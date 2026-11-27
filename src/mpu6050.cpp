/**
 * @file    mpu6050.cpp
 * @brief   MPU6050 最小寄存器驱动实现（ESP32 Wire，400kHz）。
 *
 * 时序说明
 * --------
 *  - 一次 14 字节突发读 @400kHz 约 0.4ms（含起始/地址/应答），200Hz 采样只占 8% 总线；
 *  - MPU6050 的 I2C 从机不支持 clock stretching，Wire 的默认超时足够。
 */
#include "mpu6050.h"
#include "app_config.h"

#include <Arduino.h>
#include <Wire.h>

/** 绑定的总线与地址（初始化时写入） */
static TwoWire *s_wire = nullptr;
static uint8_t s_addr = APP_IMU_I2C_ADDR;

uint8_t MPU6050_Init(TwoWire &wire, uint8_t addr)
{
    uint8_t who = 0U;

    s_wire = &wire;
    s_addr = addr;

    /* 1. WHO_AM_I 自检：确认器件在线（比"写进去就当成功"靠谱） */
    if (MPU6050_ReadReg(MPU6050_REG_WHO_AM_I, &who) == 0U)
    {
        return 0U;
    }
    /* MPU6050 固定返回 0x68；部分兼容片（MPU6500/9250）返回 0x70/0x71，
     * 这里只要求"不是 0x00/0xFF"（总线无应答时通常是这两个值）。 */
    if ((who == 0x00U) || (who == 0xFFU))
    {
        return 0U;
    }

    /* 2. 唤醒 + 时钟源改为 X 轴陀螺 PLL（比内部 8MHz 振荡器稳） */
    if (MPU6050_WriteReg(MPU6050_REG_PWR_MGMT_1, 0x01U) == 0U)
    {
        return 0U;
    }
    delay(10); /* 等 PLL 稳定（数据手册要求 >= 5ms） */

    /* 3. 采样率 / 数字低通 / 量程（与 STM32 版配置一一对应） */
    if (MPU6050_WriteReg(MPU6050_REG_SMPLRT_DIV, (uint8_t)APP_IMU_SMPLRT_DIV) == 0U)
    {
        return 0U;
    }
    if (MPU6050_WriteReg(MPU6050_REG_CONFIG, (uint8_t)APP_IMU_DLPF_CFG) == 0U)
    {
        return 0U;
    }
    if (MPU6050_WriteReg(MPU6050_REG_GYRO_CONFIG, (uint8_t)(APP_GYRO_FS_SEL << 3)) == 0U)
    {
        return 0U;
    }
    if (MPU6050_WriteReg(MPU6050_REG_ACCEL_CONFIG, (uint8_t)(APP_ACCEL_FS_SEL << 3)) == 0U)
    {
        return 0U;
    }

    /* 4. 读回校验，确认配置真的写进去了 */
    {
        uint8_t check = 0U;

        if ((MPU6050_ReadReg(MPU6050_REG_GYRO_CONFIG, &check) == 0U) ||
            (check != (uint8_t)(APP_GYRO_FS_SEL << 3)))
        {
            return 0U;
        }
    }

    return 1U;
}

uint8_t MPU6050_WriteReg(uint8_t reg, uint8_t value)
{
    if (s_wire == nullptr)
    {
        return 0U;
    }

    s_wire->beginTransmission(s_addr);
    s_wire->write(reg);
    s_wire->write(value);
    return (s_wire->endTransmission(true) == 0) ? 1U : 0U;
}

uint8_t MPU6050_ReadReg(uint8_t reg, uint8_t *value)
{
    if ((s_wire == nullptr) || (value == nullptr))
    {
        return 0U;
    }

    s_wire->beginTransmission(s_addr);
    s_wire->write(reg);
    if (s_wire->endTransmission(false) != 0)
    {
        return 0U;
    }
    if (s_wire->requestFrom(s_addr, (uint8_t)1) != 1U)
    {
        return 0U;
    }
    *value = (uint8_t)s_wire->read();
    return 1U;
}

uint8_t MPU6050_ReadRaw(int16_t accel[3], int16_t gyro[3])
{
    uint8_t buffer[MPU6050_FRAME_LEN];

    if ((s_wire == nullptr) || (accel == nullptr) || (gyro == nullptr))
    {
        return 0U;
    }

    s_wire->beginTransmission(s_addr);
    s_wire->write((uint8_t)MPU6050_REG_ACCEL_XOUT_H);
    if (s_wire->endTransmission(false) != 0)
    {
        return 0U;
    }
    /* 一次请求 14 字节：加速度 6 + 温度 2 + 陀螺 6，同一采样时刻的数据 */
    if (s_wire->requestFrom(s_addr, (uint8_t)MPU6050_FRAME_LEN) != (uint8_t)MPU6050_FRAME_LEN)
    {
        return 0U;
    }

    for (uint8_t i = 0U; i < MPU6050_FRAME_LEN; i++)
    {
        buffer[i] = (uint8_t)s_wire->read();
    }

    accel[0] = (int16_t)(((uint16_t)buffer[0] << 8) | buffer[1]);
    accel[1] = (int16_t)(((uint16_t)buffer[2] << 8) | buffer[3]);
    accel[2] = (int16_t)(((uint16_t)buffer[4] << 8) | buffer[5]);
    /* buffer[6..7] 是温度，暂不使用 */
    gyro[0] = (int16_t)(((uint16_t)buffer[8] << 8) | buffer[9]);
    gyro[1] = (int16_t)(((uint16_t)buffer[10] << 8) | buffer[11]);
    gyro[2] = (int16_t)(((uint16_t)buffer[12] << 8) | buffer[13]);

    return 1U;
}
