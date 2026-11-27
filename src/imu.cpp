/**
 * @file    imu.cpp
 * @brief   多 IMU 抽象层实现：I2C/SPI 总线、5 种型号识别、自动探测、手工配置、零偏校准。
 *
 * 两个芯片族的差异（这是本文件存在的理由）
 * --------------------------------------
 *  InvenSense（MPU6050/6500/9250）
 *    · WHO_AM_I 在 0x75：0x68 / 0x70 / 0x71
 *    · 数据从 0x3B 起连续 14 字节：ax,ay,az,temp,gx,gy,gz（大端）
 *    · 陀螺 ±2000dps → 16.4 LSB/(°/s)；加速度 ±2g → 16384 LSB/g
 *    · MPU6050 没有 ACCEL_CONFIG2(0x1D)，那个地址在 6050 上是 FF_THR —— 写错会改到
 *      自由落体阈值，所以必须按型号区分配置序列
 *  ST（LSM6DS3 / LSM6DS3TR-C）
 *    · WHO_AM_I 在 0x0F：0x69 / 0x6A
 *    · 数据从 0x22 起连续 12 字节：gx,gy,gz,ax,ay,az（小端，顺序与 InvenSense 相反！）
 *    · 陀螺 ±2000dps → 0.070 dps/LSB；加速度 ±2g → 0.000061 g/LSB
 *    · FS 编码不是单调的（FS_XL=01 是 ±16g），本文件只用 ±2g 所以不受影响，但注释里写明
 *
 * 总线协议
 * --------
 *  · I2C：写 = [reg][val]；读 = 写 reg → 重复起始 → 读 N 字节（Wire 的 endTransmission(false)）
 *  · SPI：两者都是"先发地址字节（读时 bit7=1），随后数据随 SCK 逐字节送出"，
 *    多字节读靠寄存器地址自增（LSM6DS3 的 IF_INC 默认已使能，本文件也显式置 1）。
 *    SPI 模式 3（CPOL=1/CPHA=1），1MHz（MPU6500 寄存器访问上限就是 1MHz）。
 *
 * 并发
 * ----
 *  控制任务（core1，200Hz）会读传感器，命令任务（loopTask）可能同时 `imu scan`。
 *  所有总线事务都由 s_bus_mutex 串行化；一次探测只有几十微秒~几毫秒，
 *  最坏情况让控制环丢一两拍（dt 是实测的，会体现在 $TLM.loop 上）。
 */
#include "imu.h"
#include "app_config.h"

#include <Arduino.h>
#include <Preferences.h>
#include <SPI.h>
#include <Wire.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

#if defined(ESP_PLATFORM)
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#endif

/* -------------------------------------------------------------------------- */
/* 寄存器地址                                                                  */
/* -------------------------------------------------------------------------- */

/* ---- InvenSense 系列 ---- */
#define INV_REG_SMPLRT_DIV      (0x19U)
#define INV_REG_CONFIG          (0x1AU)
#define INV_REG_GYRO_CONFIG     (0x1BU)
#define INV_REG_ACCEL_CONFIG    (0x1CU)
#define INV_REG_ACCEL_CONFIG2   (0x1DU) /* 仅 MPU6500/9250 有效 */
#define INV_REG_ACCEL_XOUT_H    (0x3BU)
#define INV_REG_PWR_MGMT_1      (0x6BU)
#define INV_REG_WHO_AM_I        (0x75U)
#define INV_FRAME_LEN           (14U)

/* ---- ST LSM6DS3 / LSM6DS3TR-C ---- */
#define ST_REG_WHO_AM_I         (0x0FU)
#define ST_REG_CTRL1_XL         (0x10U)
#define ST_REG_CTRL2_G          (0x11U)
#define ST_REG_CTRL3_C          (0x12U)
#define ST_REG_OUTX_L_G         (0x22U)
#define ST_FRAME_LEN            (12U) /* 陀螺 6 + 加速度 6 */

/** CTRL3_C：BDU=1（输出寄存器成组更新，避免读一半被打断）+ IF_INC=1（地址自增） */
#define ST_CTRL3_C_VALUE        (0x44U)
/** CTRL1_XL / CTRL2_G 的 ODR 字段：0x5 = 208Hz（贴近 200Hz 控制环） */
#define ST_CTRL_ODR_208HZ       ((uint8_t)(APP_ST_ODR_208HZ << 4))

/* -------------------------------------------------------------------------- */
/* NVS / 手工配置                                                              */
/* -------------------------------------------------------------------------- */

#define IMU_NVS_NAMESPACE       "boatimu"
#define IMU_NVS_KEY_MANUAL      "manual"
/** 手工配置字符串最大长度（"I106:mpu6050;S4:mpu6500;..." 最多 4 项） */
#define IMU_IMAGE_TEXT_MAX      (96)

/** 手工配置项 */
typedef struct
{
    imu_bus_t bus;
    uint8_t pin; /* I2C 地址 或 SPI CS */
    imu_type_t type;
} imu_manual_t;

/* -------------------------------------------------------------------------- */
/* 内部状态                                                                    */
/* -------------------------------------------------------------------------- */

static imu_sensor_t s_sensors[IMU_MAX_SENSORS];
static uint8_t s_slot_count;
static uint8_t s_spi_ready;
/** 正在扫描（命令任务持锁改 s_sensors）：控制任务本轮直接跳过，绝不读到半更新的表 */
static volatile uint8_t s_scanning;
/** 可用传感器数缓存（控制任务/遥测任务都能无锁安全读，单字节原子） */
static volatile uint8_t s_active_count;

static imu_manual_t s_manual[IMU_MAX_SENSORS];
static uint8_t s_manual_count;

static Preferences s_prefs;
static SemaphoreHandle_t s_bus_mutex;

/* -------------------------------------------------------------------------- */
/* 总线互斥                                                                    */
/* -------------------------------------------------------------------------- */

static void imu_lock(void)
{
    if (s_bus_mutex != NULL)
    {
        (void)xSemaphoreTake(s_bus_mutex, portMAX_DELAY);
    }
}

/**
 * @brief 尝试加锁（不等待）
 *
 * 控制任务（200Hz）宁可比别人晚一拍读数据，也**不能**在 mutex 上等 ——
 * 一次 `imu scan` 要几十毫秒，同步等会把 5ms 的控制周期拖成 50ms。
 * 所以感知路径用 try-lock：拿不到锁就返回 0，上层把这一拍当作"本轮没有新数据"。
 */
static uint8_t imu_trylock(void)
{
    if (s_bus_mutex == NULL)
    {
        return 1U;
    }
    return (xSemaphoreTake(s_bus_mutex, 0) == pdTRUE) ? 1U : 0U;
}

static void imu_unlock(void)
{
    if (s_bus_mutex != NULL)
    {
        (void)xSemaphoreGive(s_bus_mutex);
    }
}

/* -------------------------------------------------------------------------- */
/* I2C 原语                                                                    */
/* -------------------------------------------------------------------------- */

static uint8_t imu_i2c_read(uint8_t addr, uint8_t reg, uint8_t *buf, uint16_t len)
{
    uint16_t i;

    if ((buf == NULL) || (len == 0U) || (len > 255U))
    {
        return 0U;
    }

    Wire.beginTransmission(addr);
    Wire.write(reg);
    /* false = 不发 STOP，用重复起始接着读；器件不 ACK 说明地址上没有东西 */
    if (Wire.endTransmission(false) != 0U)
    {
        return 0U;
    }
    if (Wire.requestFrom((uint8_t)addr, (uint8_t)len) != (uint8_t)len)
    {
        while (Wire.available() > 0)
        {
            (void)Wire.read();
        }
        return 0U;
    }
    for (i = 0U; i < len; i++)
    {
        buf[i] = (uint8_t)Wire.read();
    }
    return 1U;
}

static uint8_t imu_i2c_write(uint8_t addr, uint8_t reg, uint8_t value)
{
    Wire.beginTransmission(addr);
    Wire.write(reg);
    Wire.write(value);
    return (Wire.endTransmission(true) == 0U) ? 1U : 0U;
}

/* -------------------------------------------------------------------------- */
/* SPI 原语                                                                    */
/* -------------------------------------------------------------------------- */

/** SPI 总线初始化（只做一次）：CS 先拉高，MISO 开内部上拉防浮空 */
static void imu_spi_begin(void)
{
    if (s_spi_ready != 0U)
    {
        return;
    }

    pinMode(APP_PIN_IMU_CS0, OUTPUT);
    digitalWrite(APP_PIN_IMU_CS0, HIGH);
    pinMode(APP_PIN_IMU_CS1, OUTPUT);
    digitalWrite(APP_PIN_IMU_CS1, HIGH);

    SPI.begin(APP_PIN_IMU_SCK, APP_PIN_IMU_MISO, APP_PIN_IMU_MOSI, -1);
    /* SPI.begin 会把 MISO 设成普通输入；这里补一个内部上拉，
     * 没插传感器时 MISO 读 0xFF 而不是随机噪声（配合 ID 校验就能可靠判定"没插"） */
    pinMode(APP_PIN_IMU_MISO, INPUT_PULLUP);

    s_spi_ready = 1U;
}

/**
 * @brief 确保某个片选引脚已经配置成"输出 + 高电平"
 *
 * 默认的两片（GPIO4/13）在 imu_spi_begin() 里就配好了，但 `imu add spi <cs> <type>`
 * 允许用户指定任意 CS。如果不补这一步，那个引脚还是输入状态，
 * digitalWrite 根本拉不动 CS —— 表现就是"加进去了但永远读不到数据"。
 * 这里做一次性登记，避免每个控制周期都调 pinMode。
 */
static void imu_cs_ready(uint8_t cs)
{
    static uint8_t prepared[IMU_MAX_SENSORS + 2];
    static uint8_t prepared_count;
    uint8_t i;

    for (i = 0U; i < prepared_count; i++)
    {
        if (prepared[i] == cs)
        {
            return;
        }
    }
    pinMode(cs, OUTPUT);
    digitalWrite(cs, HIGH);
    if (prepared_count < (uint8_t)sizeof(prepared))
    {
        prepared[prepared_count++] = cs;
    }
}

/** SPI 读：地址字节 bit7=1，随后按 SCK 逐字节读（地址自增由器件负责） */
static uint8_t imu_spi_read(uint8_t cs, uint8_t reg, uint8_t *buf, uint16_t len)
{
    uint16_t i;

    if ((buf == NULL) || (len == 0U))
    {
        return 0U;
    }

    imu_cs_ready(cs);
    digitalWrite(cs, LOW);
    SPI.beginTransaction(SPISettings(APP_IMU_SPI_HZ, MSBFIRST, APP_IMU_SPI_MODE));
    (void)SPI.transfer((uint8_t)(reg | 0x80U));
    for (i = 0U; i < len; i++)
    {
        buf[i] = SPI.transfer(0x00U);
    }
    SPI.endTransaction();
    digitalWrite(cs, HIGH);

    return 1U;
}

/** SPI 写：地址字节 bit7=0 */
static uint8_t imu_spi_write(uint8_t cs, uint8_t reg, uint8_t value)
{
    imu_cs_ready(cs);
    digitalWrite(cs, LOW);
    SPI.beginTransaction(SPISettings(APP_IMU_SPI_HZ, MSBFIRST, APP_IMU_SPI_MODE));
    (void)SPI.transfer((uint8_t)(reg & 0x7FU));
    (void)SPI.transfer(value);
    SPI.endTransaction();
    digitalWrite(cs, HIGH);

    return 1U;
}

/* -------------------------------------------------------------------------- */
/* 统一读写（按总线分发）                                                       */
/* -------------------------------------------------------------------------- */

static uint8_t imu_read_regs(imu_bus_t bus, uint8_t pin, uint8_t reg, uint8_t *buf, uint16_t len)
{
    if (bus == IMU_BUS_SPI)
    {
        imu_spi_begin();
        return imu_spi_read(pin, reg, buf, len);
    }
    return imu_i2c_read(pin, reg, buf, len);
}

static uint8_t imu_write_reg(imu_bus_t bus, uint8_t pin, uint8_t reg, uint8_t value)
{
    if (bus == IMU_BUS_SPI)
    {
        imu_spi_begin();
        return imu_spi_write(pin, reg, value);
    }
    return imu_i2c_write(pin, reg, value);
}

/* -------------------------------------------------------------------------- */
/* 型号识别                                                                    */
/* -------------------------------------------------------------------------- */

static imu_type_t imu_type_from_invensense(uint8_t id)
{
    switch (id)
    {
        case 0x68U:
            /* MPU6050 与 MPU6000（SPI 版）都是 0x68；两者寄存器一致 */
            return IMU_TYPE_MPU6050;
        case 0x70U:
            return IMU_TYPE_MPU6500;
        case 0x71U:
        case 0x73U: /* MPU9255 */
            /* 9250/9255 按 6500 用：多出来的 AK8963 磁力计本工程不用 */
            return IMU_TYPE_MPU9250;
        default:
            return IMU_TYPE_NONE;
    }
}

static imu_type_t imu_type_from_st(uint8_t id)
{
    switch (id)
    {
        case 0x69U:
            return IMU_TYPE_LSM6DS3;
        case 0x6AU:
            /* LSM6DS3TR-C 与 LSM6DSL 的 ID 都是 0x6A，寄存器映射与量程一致 */
            return IMU_TYPE_LSM6DS3TRC;
        default:
            return IMU_TYPE_NONE;
    }
}

/**
 * @brief 识别挂在一个"引脚"上的传感器
 * @param bus IMU_BUS_I2C 时 pin 是 7 位地址；IMU_BUS_SPI 时 pin 是 CS 的 GPIO 号
 * @return 型号；IMU_TYPE_NONE 表示这个位置上没有器件
 *
 * 判定逻辑：
 *  - I2C 地址 0x68/0x69 先按 InvenSense 协议读 0x75；0x6A/0x6B 先按 ST 协议读 0x0F
 *    （地址段本身就提示了厂商，先试对的那个可以少一次无效读）；
 *  - SPI 没有地址线索，两种协议都试；
 *  - ID 不认识：I2C 只要有 ACK 就报 UNKNOWN（确实挂了东西但型号未知，值得提示用户）；
 *    SPI 只在读到的值不是 0x00/0xFF 时报 UNKNOWN（0x00/0xFF = MISO 被拉死/浮空）。
 */
static imu_type_t imu_identify(imu_bus_t bus, uint8_t pin)
{
    uint8_t inv_id = 0U;
    uint8_t st_id = 0U;
    uint8_t got_inv = 0U;
    uint8_t got_st = 0U;
    uint8_t prefer_st;
    uint8_t pass;
    imu_type_t type;

    imu_spi_begin();

    /* I2C 地址段能提示厂商；SPI 无提示 */
    prefer_st = ((bus == IMU_BUS_I2C) && (pin >= 0x6AU)) ? 1U : 0U;

    for (pass = 0U; pass < 2U; pass++)
    {
        uint8_t do_st = (prefer_st != 0U) ? ((pass == 0U) ? 1U : 0U)
                                         : ((pass == 1U) ? 1U : 0U);

        if (do_st != 0U)
        {
            if (imu_read_regs(bus, pin, ST_REG_WHO_AM_I, &st_id, 1U) != 0U)
            {
                got_st = 1U;
                type = imu_type_from_st(st_id);
                if (type != IMU_TYPE_NONE)
                {
                    return type;
                }
            }
        }
        else
        {
            if (imu_read_regs(bus, pin, INV_REG_WHO_AM_I, &inv_id, 1U) != 0U)
            {
                got_inv = 1U;
                type = imu_type_from_invensense(inv_id);
                if (type != IMU_TYPE_NONE)
                {
                    return type;
                }
            }
        }
    }

    if (bus == IMU_BUS_I2C)
    {
        /* I2C 能读到字节说明从机 ACK 了，地址上确实有器件 */
        return ((got_inv != 0U) || (got_st != 0U)) ? IMU_TYPE_UNKNOWN : IMU_TYPE_NONE;
    }

    /* SPI：0x00/0xFF 视为没有器件 */
    if ((got_inv != 0U) && (inv_id != 0x00U) && (inv_id != 0xFFU))
    {
        return IMU_TYPE_UNKNOWN;
    }
    if ((got_st != 0U) && (st_id != 0x00U) && (st_id != 0xFFU))
    {
        return IMU_TYPE_UNKNOWN;
    }
    return IMU_TYPE_NONE;
}

/* -------------------------------------------------------------------------- */
/* 传感器配置与读取                                                            */
/* -------------------------------------------------------------------------- */

static uint8_t imu_type_is_invensense(imu_type_t type)
{
    return ((type == IMU_TYPE_MPU6050) || (type == IMU_TYPE_MPU6500) ||
            (type == IMU_TYPE_MPU9250))
               ? 1U
               : 0U;
}

static uint8_t imu_type_is_st(imu_type_t type)
{
    return ((type == IMU_TYPE_LSM6DS3) || (type == IMU_TYPE_LSM6DS3TRC)) ? 1U : 0U;
}

/** 取一个槽位对应的"引脚"：I2C 是 7 位地址，SPI 是 CS 的 GPIO 号 */
static uint8_t imu_pin_of(const imu_sensor_t *s)
{
    return (s->bus == IMU_BUS_SPI) ? s->cs : s->addr;
}

/** 按型号写配置寄存器（返回 1 = 全部写入并回读校验通过） */
static uint8_t imu_configure(const imu_sensor_t *s)
{
    const uint8_t pin = imu_pin_of(s);
    uint8_t check = 0U;

    if (imu_type_is_invensense(s->type) != 0U)
    {
        /* 1. 唤醒 + 陀螺 PLL 时钟 */
        if (imu_write_reg(s->bus, pin, INV_REG_PWR_MGMT_1, 0x01U) == 0U)
        {
            return 0U;
        }
        delay(10);

        /* 2. 采样率 / 数字低通 / 量程 */
        if (imu_write_reg(s->bus, pin, INV_REG_SMPLRT_DIV, (uint8_t)APP_IMU_SMPLRT_DIV) == 0U)
        {
            return 0U;
        }
        if (imu_write_reg(s->bus, pin, INV_REG_CONFIG, (uint8_t)APP_IMU_DLPF_CFG) == 0U)
        {
            return 0U;
        }
        if (imu_write_reg(s->bus, pin, INV_REG_GYRO_CONFIG,
                          (uint8_t)(APP_GYRO_FS_SEL << 3)) == 0U)
        {
            return 0U;
        }
        if (imu_write_reg(s->bus, pin, INV_REG_ACCEL_CONFIG,
                          (uint8_t)(APP_ACCEL_FS_SEL << 3)) == 0U)
        {
            return 0U;
        }
        /* MPU6050 的 0x1D 是 FF_THR（自由落体阈值），只有 6500/9250 才是 ACCEL_CONFIG2 */
        if ((s->type == IMU_TYPE_MPU6500) || (s->type == IMU_TYPE_MPU9250))
        {
            if (imu_write_reg(s->bus, pin, INV_REG_ACCEL_CONFIG2,
                              (uint8_t)APP_IMU_ACCEL_DLPF_CFG) == 0U)
            {
                return 0U;
            }
        }

        /* 3. 回读校验，确认真的写进去了 */
        if ((imu_read_regs(s->bus, pin, INV_REG_GYRO_CONFIG, &check, 1U) == 0U) ||
            (check != (uint8_t)(APP_GYRO_FS_SEL << 3)))
        {
            return 0U;
        }
        return 1U;
    }

    if (imu_type_is_st(s->type) != 0U)
    {
        /* 1. BDU=1（成组刷新，避免读到半新半旧的 12 字节）+ IF_INC=1（SPI 多字节自增） */
        if (imu_write_reg(s->bus, pin, ST_REG_CTRL3_C, (uint8_t)ST_CTRL3_C_VALUE) == 0U)
        {
            return 0U;
        }
        /* 2. 加速度：208Hz + ±2g */
        if (imu_write_reg(s->bus, pin, ST_REG_CTRL1_XL,
                          (uint8_t)(ST_CTRL_ODR_208HZ | (uint8_t)(APP_ST_ACCEL_FS_SEL << 2))) == 0U)
        {
            return 0U;
        }
        /* 3. 陀螺：208Hz + ±2000dps */
        if (imu_write_reg(s->bus, pin, ST_REG_CTRL2_G,
                          (uint8_t)(ST_CTRL_ODR_208HZ | (uint8_t)(APP_ST_GYRO_FS_SEL << 2))) == 0U)
        {
            return 0U;
        }
        /* 4. 回读校验 */
        if ((imu_read_regs(s->bus, pin, ST_REG_CTRL2_G, &check, 1U) == 0U) ||
            (check != (uint8_t)(ST_CTRL_ODR_208HZ | (uint8_t)(APP_ST_GYRO_FS_SEL << 2))))
        {
            return 0U;
        }
        return 1U;
    }

    return 0U;
}

/** 读一次原始值并换算成物理量（返回 1 成功） */
static uint8_t imu_read_sample(imu_sensor_t *s)
{
    uint8_t buf[INV_FRAME_LEN];
    int16_t ax;
    int16_t ay;
    int16_t az;
    int16_t gx;
    int16_t gy;
    int16_t gz;

    if (imu_type_is_invensense(s->type) != 0U)
    {
        if (imu_read_regs(s->bus, imu_pin_of(s), INV_REG_ACCEL_XOUT_H, buf, INV_FRAME_LEN) == 0U)
        {
            return 0U;
        }
        ax = (int16_t)(((uint16_t)buf[0] << 8) | buf[1]);
        ay = (int16_t)(((uint16_t)buf[2] << 8) | buf[3]);
        az = (int16_t)(((uint16_t)buf[4] << 8) | buf[5]);
        /* buf[6..7] 是温度，不用 */
        gx = (int16_t)(((uint16_t)buf[8] << 8) | buf[9]);
        gy = (int16_t)(((uint16_t)buf[10] << 8) | buf[11]);
        gz = (int16_t)(((uint16_t)buf[12] << 8) | buf[13]);

        s->accel_g[0] = (float)ax / APP_ACCEL_LSB_PER_G;
        s->accel_g[1] = (float)ay / APP_ACCEL_LSB_PER_G;
        s->accel_g[2] = (float)az / APP_ACCEL_LSB_PER_G;
        s->gyro_dps[0] = (float)gx / APP_GYRO_LSB_PER_DPS;
        s->gyro_dps[1] = (float)gy / APP_GYRO_LSB_PER_DPS;
        s->gyro_dps[2] = (float)gz / APP_GYRO_LSB_PER_DPS;
        return 1U;
    }

    if (imu_type_is_st(s->type) != 0U)
    {
        /* 0x22 起 12 字节：陀螺在前、加速度在后（与 InvenSense 顺序相反），小端 */
        if (imu_read_regs(s->bus, imu_pin_of(s), ST_REG_OUTX_L_G, buf, ST_FRAME_LEN) == 0U)
        {
            return 0U;
        }
        gx = (int16_t)(((uint16_t)buf[1] << 8) | buf[0]);
        gy = (int16_t)(((uint16_t)buf[3] << 8) | buf[2]);
        gz = (int16_t)(((uint16_t)buf[5] << 8) | buf[4]);
        ax = (int16_t)(((uint16_t)buf[7] << 8) | buf[6]);
        ay = (int16_t)(((uint16_t)buf[9] << 8) | buf[8]);
        az = (int16_t)(((uint16_t)buf[11] << 8) | buf[10]);

        s->accel_g[0] = (float)ax * APP_ST_ACCEL_G_PER_LSB;
        s->accel_g[1] = (float)ay * APP_ST_ACCEL_G_PER_LSB;
        s->accel_g[2] = (float)az * APP_ST_ACCEL_G_PER_LSB;
        s->gyro_dps[0] = (float)gx * APP_ST_GYRO_DPS_PER_LSB;
        s->gyro_dps[1] = (float)gy * APP_ST_GYRO_DPS_PER_LSB;
        s->gyro_dps[2] = (float)gz * APP_ST_GYRO_DPS_PER_LSB;
        return 1U;
    }

    return 0U;
}

/* -------------------------------------------------------------------------- */
/* 槽位构建（自动 / 手工）                                                     */
/* -------------------------------------------------------------------------- */

/** 往槽位表里加一项（不配置，只登记）；返回 1 成功 */
static uint8_t imu_add_slot(imu_bus_t bus, uint8_t pin, imu_type_t type)
{
    imu_sensor_t *s;

    if (s_slot_count >= (uint8_t)IMU_MAX_SENSORS)
    {
        return 0U;
    }

    s = &s_sensors[s_slot_count];
    memset(s, 0, sizeof(*s));
    s->bus = bus;
    s->type = type;
    if (bus == IMU_BUS_SPI)
    {
        s->cs = pin;
        s->addr = 0U;
    }
    else
    {
        s->addr = pin;
        s->cs = 0U;
    }
    s_slot_count++;
    return 1U;
}

/** 探测并配置一个位置；返回识别到的型号（NONE = 没有器件） */
static imu_type_t imu_detect_and_add(imu_bus_t bus, uint8_t pin)
{
    imu_type_t type = imu_identify(bus, pin);

    if (type == IMU_TYPE_NONE)
    {
        return IMU_TYPE_NONE;
    }
    if (imu_add_slot(bus, pin, type) == 0U)
    {
        return type;
    }
    return type;
}

/** 真正执行一次扫描（调用者已加锁） */
static uint8_t imu_scan_locked(void)
{
    static const uint8_t i2c_addrs[] = {0x68U, 0x69U, 0x6AU, 0x6BU};
    static const uint8_t spi_cs[] = {(uint8_t)APP_PIN_IMU_CS0, (uint8_t)APP_PIN_IMU_CS1};
    imu_sensor_t previous[IMU_MAX_SENSORS];
    uint8_t previous_count = s_slot_count;
    uint8_t i;
    uint8_t j;
    uint8_t active = 0U;

    /* 保存旧表：扫描后要按 (总线,引脚) 把已校准的零偏接回去，
     * 否则 `imu add/del/scan` 之后零偏归零，船会立刻开始漂 */
    memcpy(previous, s_sensors, sizeof(previous));

    s_slot_count = 0U;
    memset(s_sensors, 0, sizeof(s_sensors));

    if (s_manual_count > 0U)
    {
        /* 手工模式：只认用户指定的位置，逐个校验型号 */
        for (i = 0U; i < s_manual_count; i++)
        {
            imu_type_t actual = imu_identify(s_manual[i].bus, s_manual[i].pin);

            if (actual == IMU_TYPE_NONE)
            {
                /* 用户明确要求这个位置，但探测不到：仍然登记，让 `imu` 里能看见 ok=0 */
                (void)imu_add_slot(s_manual[i].bus, s_manual[i].pin, s_manual[i].type);
                s_sensors[s_slot_count - 1U].present = 0U;
                continue;
            }
            /* 探测到的型号优先（用户可能写错型号名），UNKNOWN 时保留用户声明 */
            if (imu_add_slot(s_manual[i].bus, s_manual[i].pin,
                             (actual == IMU_TYPE_UNKNOWN) ? s_manual[i].type : actual) == 0U)
            {
                break;
            }
        }
    }
    else
    {
        /* 自动模式：先扫 I2C，再试两个 SPI 片选 */
        for (i = 0U; i < (uint8_t)APP_ARRAY_LEN(i2c_addrs); i++)
        {
            (void)imu_detect_and_add(IMU_BUS_I2C, i2c_addrs[i]);
        }
        for (i = 0U; i < (uint8_t)APP_ARRAY_LEN(spi_cs); i++)
        {
            (void)imu_detect_and_add(IMU_BUS_SPI, spi_cs[i]);
        }
    }

    /* 逐个配置（写寄存器 + 回读校验）；UNKNOWN 型号无法配置，标 present=0 */
    for (i = 0U; i < s_slot_count; i++)
    {
        imu_sensor_t *s = &s_sensors[i];

        if ((s->type == IMU_TYPE_UNKNOWN) || (s->type == IMU_TYPE_NONE))
        {
            s->present = 0U;
            s->ok = 0U;
            continue;
        }
        if (imu_configure(s) != 0U)
        {
            s->present = 1U;
            s->ok = 1U;
            active++;
        }
        else
        {
            s->present = 0U;
            s->ok = 0U;
        }
    }

    /* 把旧表里同一位置 (bus,pin) 的零偏接回来：重新扫描不该丢校准结果 */
    for (i = 0U; i < s_slot_count; i++)
    {
        if (s_sensors[i].present == 0U)
        {
            continue;
        }
        for (j = 0U; j < previous_count; j++)
        {
            if ((previous[j].bus == s_sensors[i].bus) &&
                (previous[j].cs == s_sensors[i].cs) &&
                (previous[j].addr == s_sensors[i].addr))
            {
                memcpy(s_sensors[i].bias_dps, previous[j].bias_dps,
                       sizeof(s_sensors[i].bias_dps));
                break;
            }
        }
    }

    s_active_count = active;
    return s_slot_count;
}

/* -------------------------------------------------------------------------- */
/* 手工配置持久化                                                              */
/* -------------------------------------------------------------------------- */

uint8_t IMU_SaveManual(void)
{
    char text[IMU_IMAGE_TEXT_MAX];
    uint16_t len = 0U;
    uint8_t i;
    uint8_t ok;

    text[0] = '\0';
    for (i = 0U; i < s_manual_count; i++)
    {
        int written = snprintf(text + len, sizeof(text) - len, "%s%c%u:%s",
                               (i == 0U) ? "" : ";",
                               (s_manual[i].bus == IMU_BUS_SPI) ? 'S' : 'I',
                               (unsigned)s_manual[i].pin,
                               IMU_TypeName(s_manual[i].type));
        if ((written <= 0) || ((size_t)written >= (sizeof(text) - len)))
        {
            return 0U;
        }
        len += (uint16_t)written;
    }

    if (s_prefs.begin(IMU_NVS_NAMESPACE, false) == false)
    {
        return 0U;
    }
    if (s_manual_count == 0U)
    {
        ok = s_prefs.remove(IMU_NVS_KEY_MANUAL) ? 1U : 0U;
    }
    else
    {
        ok = (s_prefs.putString(IMU_NVS_KEY_MANUAL, text) > 0U) ? 1U : 0U;
    }
    return ok;
}

static void imu_load_manual(void)
{
    String text;
    int start = 0;

    s_manual_count = 0U;

    if (s_prefs.begin(IMU_NVS_NAMESPACE, false) == false)
    {
        return;
    }
    text = s_prefs.getString(IMU_NVS_KEY_MANUAL, "");
    if (text.length() == 0U)
    {
        return;
    }

    /* 格式："I106:mpu6050;S4:mpu6500"（I=I2C 地址十进制，S=SPI 的 CS 号） */
    while ((start < (int)text.length()) && (s_manual_count < (uint8_t)IMU_MAX_SENSORS))
    {
        int end = text.indexOf(';', start);
        if (end < 0)
        {
            end = (int)text.length();
        }
        String item = text.substring(start, end);
        int colon = item.indexOf(':');
        if ((colon > 1) && (item.charAt(0) == 'I' || item.charAt(0) == 'S'))
        {
            imu_bus_t bus = (item.charAt(0) == 'S') ? IMU_BUS_SPI : IMU_BUS_I2C;
            long pin = item.substring(1, colon).toInt();
            imu_type_t type = IMU_TypeFromName(item.substring(colon + 1).c_str());

            if ((type != IMU_TYPE_NONE) && (pin > 0) && (pin < 256))
            {
                s_manual[s_manual_count].bus = bus;
                s_manual[s_manual_count].pin = (uint8_t)pin;
                s_manual[s_manual_count].type = type;
                s_manual_count++;
            }
        }
        start = end + 1;
    }
}

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

uint8_t IMU_Init(void)
{
    if (s_bus_mutex == NULL)
    {
        s_bus_mutex = xSemaphoreCreateMutex();
    }

    imu_spi_begin();
    imu_load_manual();

    imu_lock();
    (void)imu_scan_locked();
    imu_unlock();

    return IMU_GetActiveCount();
}

uint8_t IMU_Scan(void)
{
    s_scanning = 1U;
    imu_lock();
    (void)imu_scan_locked();
    imu_unlock();
    s_scanning = 0U;
    return s_active_count;
}

uint8_t IMU_Poll(void)
{
    uint8_t i;
    uint8_t ok = 0U;

    /* 扫描进行中：不读半更新的表，也不等锁（见 imu_trylock 的说明） */
    if (s_scanning != 0U)
    {
        return 0U;
    }
    if (imu_trylock() == 0U)
    {
        return 0U;
    }
    for (i = 0U; i < s_slot_count; i++)
    {
        imu_sensor_t *s = &s_sensors[i];

        if (s->present == 0U)
        {
            s->ok = 0U;
            continue;
        }
        if (imu_read_sample(s) != 0U)
        {
            s->ok = 1U;
            ok++;
        }
        else
        {
            s->ok = 0U;
            s->errors++;
        }
    }
    s_active_count = ok;
    imu_unlock();

    return ok;
}

uint8_t IMU_GetSlotCount(void)
{
    return s_slot_count;
}

uint8_t IMU_GetActiveCount(void)
{
    /* 缓存值：只由 IMU_Poll/IMU_Scan 更新，读侧无锁也安全（单字节原子） */
    return s_active_count;
}

const imu_sensor_t *IMU_GetSensor(uint8_t index)
{
    if (index >= s_slot_count)
    {
        return NULL;
    }
    return &s_sensors[index];
}

void IMU_Calibrate(uint16_t samples)
{
    float sum[IMU_MAX_SENSORS][3];
    uint16_t got[IMU_MAX_SENSORS];
    uint16_t i;
    uint8_t index;
    uint8_t active = 0U;

    if (samples == 0U)
    {
        samples = 1U;
    }

    memset(sum, 0, sizeof(sum));
    memset(got, 0, sizeof(got));

    for (index = 0U; index < s_slot_count; index++)
    {
        if (s_sensors[index].present != 0U)
        {
            active++;
        }
    }
    if (active == 0U)
    {
        return;
    }

    for (i = 0U; i < samples; i++)
    {
        imu_lock();
        for (index = 0U; index < s_slot_count; index++)
        {
            imu_sensor_t *s = &s_sensors[index];

            if (s->present == 0U)
            {
                continue;
            }
            if (imu_read_sample(s) != 0U)
            {
                sum[index][0] += s->gyro_dps[0];
                sum[index][1] += s->gyro_dps[1];
                sum[index][2] += s->gyro_dps[2];
                got[index]++;
            }
        }
        imu_unlock();
        delay(APP_IMU_CALIB_DELAY_MS);
    }

    imu_lock();
    for (index = 0U; index < s_slot_count; index++)
    {
        if ((s_sensors[index].present != 0U) && (got[index] > 0U))
        {
            s_sensors[index].bias_dps[0] = sum[index][0] / (float)got[index];
            s_sensors[index].bias_dps[1] = sum[index][1] / (float)got[index];
            s_sensors[index].bias_dps[2] = sum[index][2] / (float)got[index];
        }
    }
    imu_unlock();
}

const char *IMU_TypeName(imu_type_t type)
{
    switch (type)
    {
        case IMU_TYPE_MPU6050:
            return "mpu6050";
        case IMU_TYPE_MPU6500:
            return "mpu6500";
        case IMU_TYPE_MPU9250:
            return "mpu9250";
        case IMU_TYPE_LSM6DS3:
            return "lsm6ds3";
        case IMU_TYPE_LSM6DS3TRC:
            return "lsm6ds3trc";
        case IMU_TYPE_UNKNOWN:
            return "unknown";
        case IMU_TYPE_NONE:
        default:
            return "none";
    }
}

const char *IMU_BusName(imu_bus_t bus)
{
    return (bus == IMU_BUS_SPI) ? "spi" : "i2c";
}

imu_type_t IMU_TypeFromName(const char *name)
{
    if (name == NULL)
    {
        return IMU_TYPE_NONE;
    }
    if (strcmp(name, "mpu6050") == 0)
    {
        return IMU_TYPE_MPU6050;
    }
    if (strcmp(name, "mpu6500") == 0)
    {
        return IMU_TYPE_MPU6500;
    }
    if (strcmp(name, "mpu9250") == 0)
    {
        return IMU_TYPE_MPU9250;
    }
    if (strcmp(name, "lsm6ds3") == 0)
    {
        return IMU_TYPE_LSM6DS3;
    }
    if ((strcmp(name, "lsm6ds3trc") == 0) || (strcmp(name, "lsm6dsl") == 0))
    {
        return IMU_TYPE_LSM6DS3TRC;
    }
    return IMU_TYPE_NONE;
}

uint8_t IMU_AddManual(imu_bus_t bus, uint8_t pin, imu_type_t type)
{
    uint8_t i;

    if ((type == IMU_TYPE_NONE) || (type == IMU_TYPE_UNKNOWN))
    {
        return 0U;
    }

    /* 自动模式下一旦手工添加，先把当前已探测到的传感器固化，避免"加了新的丢了旧的"。
     * 这段要在总线锁里做：控制任务正在轮询时 s_sensors 会被写，不能让用户任务读到半更新的表。 */
    if (s_manual_count == 0U)
    {
        imu_sensor_t snapshot[IMU_MAX_SENSORS];
        uint8_t snapshot_count;

        imu_lock();
        snapshot_count = s_slot_count;
        memcpy(snapshot, s_sensors, sizeof(snapshot));
        imu_unlock();

        for (i = 0U; (i < snapshot_count) && (s_manual_count < (uint8_t)IMU_MAX_SENSORS); i++)
        {
            if ((snapshot[i].present != 0U) && (snapshot[i].type != IMU_TYPE_UNKNOWN))
            {
                s_manual[s_manual_count].bus = snapshot[i].bus;
                s_manual[s_manual_count].pin =
                    (snapshot[i].bus == IMU_BUS_SPI) ? snapshot[i].cs : snapshot[i].addr;
                s_manual[s_manual_count].type = snapshot[i].type;
                s_manual_count++;
            }
        }
    }

    /* 同一位置已存在：只更新型号 */
    for (i = 0U; i < s_manual_count; i++)
    {
        if ((s_manual[i].bus == bus) && (s_manual[i].pin == pin))
        {
            s_manual[i].type = type;
            (void)IMU_SaveManual();
            (void)IMU_Scan();
            return 1U;
        }
    }

    if (s_manual_count >= (uint8_t)IMU_MAX_SENSORS)
    {
        return 0U;
    }

    s_manual[s_manual_count].bus = bus;
    s_manual[s_manual_count].pin = pin;
    s_manual[s_manual_count].type = type;
    s_manual_count++;

    (void)IMU_SaveManual();
    (void)IMU_Scan();
    return 1U;
}

uint8_t IMU_RemoveManual(uint8_t index)
{
    uint8_t i;

    if (index >= s_manual_count)
    {
        return 0U;
    }
    for (i = index; (uint8_t)(i + 1U) < s_manual_count; i++)
    {
        s_manual[i] = s_manual[i + 1U];
    }
    s_manual_count--;
    (void)IMU_SaveManual();
    (void)IMU_Scan();
    return 1U;
}

void IMU_ClearManual(void)
{
    s_manual_count = 0U;
    (void)IMU_SaveManual();
    (void)IMU_Scan();
}

uint8_t IMU_GetManualCount(void)
{
    return s_manual_count;
}

uint8_t IMU_IsManual(void)
{
    return (s_manual_count > 0U) ? 1U : 0U;
}

uint32_t IMU_GetTotalErrors(void)
{
    uint32_t total = 0U;
    uint8_t i;

    for (i = 0U; i < s_slot_count; i++)
    {
        total += s_sensors[i].errors;
    }
    return total;
}
