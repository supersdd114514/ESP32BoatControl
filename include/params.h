/**
 * @file    params.h
 * @brief   运行期可调参数集合（PID 增益、通道标定、安全阈值、遥测设置）。
 *
 * 设计思路
 * --------
 *  - 出厂默认值写在 app_config.h 的 APP_DEFAULT_* 宏里，PARAM_Init() 拷贝一份到这里的
 *    可读写结构体；
 *  - 串口/网络调参只改这份结构体的成员，不碰编译期常量；
 *  - 每次修改都会让 revision +1，控制环检测到 revision 变化后重新把参数灌进 PID，
 *    实现"在线调参立即生效"；
 *  - 参数表（名字/偏移/类型/范围）集中在一张描述表里，新增参数只需加一行。
 *
 * 掉电保存
 * --------
 *  ESP32 版由 param_store.cpp 用 NVS（Preferences）按**参数表顺序**存 float 数组，
 *  新参数只能追加在表尾，这样旧固件保存的参数在升级后仍能正确读回。
 */
#ifndef PARAMS_H
#define PARAMS_H

#include <stdint.h>

/** 控制模式 */
typedef enum
{
    CTRL_MODE_SINGLE = 0,  /**< 单环：偏航角速度阻尼，摇杆直接叠加舵量（出厂默认） */
    CTRL_MODE_CASCADE = 1  /**< 串级：航向角外环 + 角速度内环（需手动切换） */
} ctrl_mode_t;

/** 全部可调参数 */
typedef struct
{
    /* ---- 控制模式 ---- */
    uint8_t ctrl_mode;          /**< 0=单环, 1=串级 */

    /* ---- 内环（角速度环）：输入 °/s，输出 us ---- */
    float rate_kp;
    float rate_ki;
    float rate_kd;

    /* ---- 外环（航向角环）：输入 °，输出期望角速度 °/s ---- */
    float angle_kp;
    float angle_ki;
    float angle_kd;

    /* ---- 控制律 ---- */
    float max_yaw_rate_dps;     /**< 摇杆满舵对应的目标角速度 */
    float rudder_ff;            /**< 摇杆前馈系数 0~1 */
    float rudder_trim_us;       /**< 方向舵中位微调 us */

    /* ---- 接收机标定 ---- */
    uint16_t rc_thr_min_us;
    uint16_t rc_thr_max_us;
    uint16_t rc_rud_center_us;
    uint16_t rc_rud_half_us;
    uint16_t rc_deadband_us;

    /* ---- 执行器标定 ---- */
    uint16_t out_thr_idle_us;
    uint16_t out_thr_max_us;
    uint16_t out_rud_center_us;
    uint16_t out_rud_half_us;

    /* ---- 安全策略 ---- */
    uint16_t fs_timeout_ms;     /**< 接收机丢失判定时间 */
    uint16_t arm_throttle_us;   /**< 允许解锁的油门上限 */
    uint16_t arm_hold_ms;       /**< 油门保持在低位的时间要求 */

    /* ---- 参数管理 ---- */
    uint8_t autosave;           /**< 1 = 参数改动后自动写入 NVS（掉电不丢） */

    /* ---- 执行器方向（注意：新参数只能加在表尾，保证旧 NVS 参数兼容） ---- */
    uint8_t rudder_invert;      /**< 1 = 舵机反转（输出绕中位镜像），0 = 正常 */

    /* ---- PID 积分限幅 / 微分低通（内环：角速度环，单位 us / Hz） ---- */
    float rate_i_min_us;        /**< 内环积分下限（us，负值） */
    float rate_i_max_us;        /**< 内环积分上限（us，正值） */
    float rate_d_lpf_hz;        /**< 内环微分低通截止频率（Hz，0=关闭） */

    /* ---- PID 积分限幅 / 微分低通（外环：航向角环，单位 dps / Hz） ---- */
    float angle_i_min_dps;      /**< 外环积分下限（dps，负值） */
    float angle_i_max_dps;      /**< 外环积分上限（dps，正值） */
    float angle_d_lpf_hz;       /**< 外环微分低通截止频率（Hz，0=关闭） */

    /* ---- MPU6050 读数处理 ---- */
    float imu_lpf_hz;           /**< 读数软件低通截止频率（Hz，默认 30，0=关闭） */
    float imu_deadzone_dps;     /**< 陀螺读数死区（°/s，默认 0.05） */

    /* ---- 遥测（ESP32 新增，追加在表尾以保持旧参数兼容） ---- */
    float telem_hz;             /**< 主动推送遥测的频率（Hz，0=只应答查询） */

    /* ---- 多 IMU 融合（ESP32 新增，只能追加在表尾） ---- */
    uint8_t fuse_mode;          /**< 0=只用互补滤波, 1=自动(≥2 个传感器用卡尔曼), 2=强制卡尔曼 */
    float kf_q_angle;           /**< 卡尔曼过程噪声 Q_angle (deg²/s) */
    float kf_q_bias;            /**< 卡尔曼零偏过程噪声 Q_bias (deg²/s³) */
    float kf_r;                 /**< 卡尔曼观测噪声 R (deg²)，多传感器时按 1/n 生效 */
} boat_params_t;

/** 载入出厂默认参数 */
void PARAM_Init(void);

/** 只读访问当前参数 */
const boat_params_t *PARAM_Get(void);

/** 可写访问（调用者修改后必须调用 PARAM_Touch()） */
boat_params_t *PARAM_GetMutable(void);

/** 标记参数已修改（revision +1），触发上层重新配置 */
void PARAM_Touch(void);

/** 当前参数版本号，用于判断"是否需要重新应用" */
uint32_t PARAM_Revision(void);

/** 恢复出厂默认（revision 也会 +1） */
void PARAM_ResetDefaults(void);

/**
 * @brief 按名字设置一个参数
 * @param name  参数名（见 PARAM_PrintAll 输出的名字）
 * @param value 新值（会按描述表里的范围限幅）
 * @return 0 = 成功；-1 = 参数名不存在
 */
int PARAM_SetByName(const char *name, float value);

/**
 * @brief 按名字读取一个参数（上位机 get 命令用）
 * @param name  参数名
 * @param value 输出：参数值
 * @return 0 = 成功；-1 = 参数名不存在
 */
int PARAM_GetByName(const char *name, float *value);

/**
 * @brief 遍历打印所有参数（供串口 dump 使用）
 * @param print 回调：参数名 + 数值 + 建议小数位
 */
void PARAM_PrintAll(void (*print)(const char *name, float value, uint8_t decimals));

/**
 * @brief 按序号读取参数（NVS 存取用，序号即参数表顺序）
 * @return 参数值（序号越界返回 0）
 */
float PARAM_GetByIndex(uint16_t index);

/**
 * @brief 按序号写入参数（会按参数表范围限幅，并让 revision +1）
 * @return 0 = 成功；-1 = 序号越界
 */
int PARAM_SetByIndex(uint16_t index, float value);

/** 参数个数（调试用） */
uint16_t PARAM_Count(void);

#endif /* PARAMS_H */
