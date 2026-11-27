/**
 * @file    imu.h
 * @brief   多 IMU 传感器抽象层：MPU6050 / MPU6500 / MPU9250（I2C、SPI）
 *          与 LSM6DS3 / LSM6DS3TR-C（I2C、SPI），自动探测 + 手工指定。
 *
 * 为什么要这一层
 * --------------
 *  原 STM32 版只有一个 MPU6050、只有 I2C，`attitude.cpp` 直接调 `MPU6050_ReadRaw()`。
 *  现在要支持 5 种型号 × 2 种总线 × 最多 4 个传感器同时工作，而且**两个芯片族的
 *  寄存器映射与量程换算完全不同**：
 *
 *    InvenSense（MPU6050/6500/9250）
 *      WHO_AM_I=0x75（0x68/0x70/0x71），数据 0x3B 起 14 字节 = 加速度6+温度2+陀螺6，
 *      陀螺 ±2000dps→16.4 LSB/(°/s)，加速度 ±2g→16384 LSB/g
 *    ST（LSM6DS3 / LSM6DS3TR-C）
 *      WHO_AM_I=0x0F（0x69/0x6A），数据 0x22 起 12 字节 = 陀螺6+加速度6，
 *      陀螺 ±2000dps→70 mdps/LSB，加速度 ±2g→0.061 mg/LSB，且 FS 编码不是单调的
 *
 *  所以这里把"总线 + 寄存器 + 量程"全部收敛到一张传感器表里，上层（attitude.cpp）
 *  只看到"每个传感器一份 gyro_dps / accel_g"，不关心它是哪个芯片、接在哪个总线上。
 *
 * 自动探测 vs 手工指定
 * --------------------
 *  - I2C：可以扫地址，**一定能自动发现**（0x68/0x69/0x6A/0x6B 逐个读 ID）；
 *  - SPI：没有地址概念，只能对**已知的 CS 脚**逐个试探（默认 GPIO4 / GPIO13）。
 *    如果模块的 CS 接了别的脚，自动探测就找不到 —— 这时用 `imu add spi <cs> <type>`
 *    在串口/地面站里手工指定，配置写进 NVS，掉电不丢。
 */
#ifndef IMU_H
#define IMU_H

#include <stddef.h>
#include <stdint.h>

/** 最多同时接几个传感器（I2C + SPI 混合也算在内） */
#define IMU_MAX_SENSORS     (4)

/** 传感器型号 */
typedef enum
{
    IMU_TYPE_NONE = 0,       /**< 没有传感器 */
    IMU_TYPE_MPU6050 = 1,    /**< InvenSense MPU6050（仅 I2C） */
    IMU_TYPE_MPU6500 = 2,    /**< InvenSense MPU6500（I2C / SPI） */
    IMU_TYPE_MPU9250 = 3,    /**< InvenSense MPU9250/9255（按 6500 处理，磁力计不用） */
    IMU_TYPE_LSM6DS3 = 4,    /**< ST LSM6DS3（I2C / SPI） */
    IMU_TYPE_LSM6DS3TRC = 5, /**< ST LSM6DS3TR-C / LSM6DSL（I2C / SPI） */
    IMU_TYPE_UNKNOWN = 6     /**< 总线上有器件应答，但 ID 不认识 */
} imu_type_t;

/** 总线类型 */
typedef enum
{
    IMU_BUS_I2C = 0,
    IMU_BUS_SPI = 1
} imu_bus_t;

/** 单个传感器状态（对外只读快照） */
typedef struct
{
    imu_type_t type;      /**< 识别出的型号 */
    imu_bus_t bus;        /**< 总线 */
    uint8_t addr;         /**< I2C 7 位地址（SPI 时为 0） */
    uint8_t cs;           /**< SPI 片选 GPIO（I2C 时为 0） */
    uint8_t present;      /**< 1 = 探测到并初始化成功 */
    uint8_t ok;           /**< 1 = 最近一次读取成功 */
    uint32_t errors;      /**< 累计读失败次数 */
    float gyro_dps[3];    /**< 最新三轴角速度（已换算，**未扣零偏**） */
    float accel_g[3];     /**< 最新三轴加速度（g） */
    float bias_dps[3];    /**< 校准得到的零偏（°/s） */
} imu_sensor_t;

/**
 * @brief 初始化 IMU 层：载入手工配置（若有），否则自动探测；再逐个配置寄存器
 * @return 实际可用的传感器个数（0 = 没有可用传感器）
 * @note  必须在 `Wire.begin()` / SPI 初始化之后调用；阻塞时间取决于探测结果（约 20~60ms）
 */
uint8_t IMU_Init(void);

/**
 * @brief 重新探测/校验全部槽位（`imu scan`、`imu auto`、`imu add/del` 之后调用）
 * @return 可用传感器个数
 */
uint8_t IMU_Scan(void);

/**
 * @brief 读取所有已探测传感器的原始值并换算成物理量
 * @return 本次读取成功的传感器个数（0 = 全部失败，上层应进入传感器故障保护）
 */
uint8_t IMU_Poll(void);

/** 当前槽位数（含探测失败/未知的） */
uint8_t IMU_GetSlotCount(void);

/** 当前可用（present 且 ok）的传感器数 */
uint8_t IMU_GetActiveCount(void);

/** 读取第 index 个槽位（越界返回 NULL） */
const imu_sensor_t *IMU_GetSensor(uint8_t index);

/**
 * @brief 逐传感器做陀螺零偏校准（要求静止）
 * @param samples 每个传感器的采样点数（每点间隔 APP_IMU_CALIB_DELAY_MS）
 * @note  阻塞 `samples * delay` 毫秒；校准结果写进各传感器的 bias_dps
 */
void IMU_Calibrate(uint16_t samples);

/** 型号名（"mpu6050" 等，遥测/命令输出用） */
const char *IMU_TypeName(imu_type_t type);

/** 总线名（"i2c" / "spi"） */
const char *IMU_BusName(imu_bus_t bus);

/** 由字符串解析型号（"mpu6500"/"lsm6ds3trc"…），失败返回 IMU_TYPE_NONE */
imu_type_t IMU_TypeFromName(const char *name);

/* -------------------------------------------------------------------------- */
/* 手工配置（自动探测不到时用；写 NVS，掉电保存）                              */
/* -------------------------------------------------------------------------- */

/**
 * @brief 手工添加一个传感器（若当前是自动模式，会先把已探测到的传感器固化进手工列表）
 * @param bus  总线
 * @param pin  I2C 地址（7 位）或 SPI 的 CS GPIO 号
 * @param type 型号
 * @return 1 = 成功（并已写 NVS + 重新扫描）；0 = 表满或参数非法
 */
uint8_t IMU_AddManual(imu_bus_t bus, uint8_t pin, imu_type_t type);

/** 删除手工列表里第 index 项（并重扫描）；返回 1 成功 */
uint8_t IMU_RemoveManual(uint8_t index);

/** 清除手工配置，回到自动探测 */
void IMU_ClearManual(void);

/** 手工配置项数 */
uint8_t IMU_GetManualCount(void);

/** 是否处于手工配置模式 */
uint8_t IMU_IsManual(void);

/** 把当前手工列表写入 NVS（Add/Remove 内部已调用，一般不用手动调） */
uint8_t IMU_SaveManual(void);

/** 所有槽位累计的读失败次数（排障用） */
uint32_t IMU_GetTotalErrors(void);

#endif /* IMU_H */
