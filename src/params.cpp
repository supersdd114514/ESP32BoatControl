/**
 * @file    params.cpp
 * @brief   运行期参数表：默认值载入、按名字读写、遍历打印。
 *
 * 参数用"描述表 + offsetof"的方式组织，新增参数只需要在 s_descriptors[] 里加一行，
 * 串口 set/dump 与范围限幅会自动生效。
 *
 * ⚠️ 新参数**只能追加在表尾**：NVS 里按序号存 float 数组，
 *    在中间插入会让旧固件保存的参数错位。
 */
#include "params.h"
#include "app_config.h"

#include <stddef.h>
#include <string.h>

/* -------------------------------------------------------------------------- */
/* 参数描述表                                                                  */
/* -------------------------------------------------------------------------- */

typedef enum
{
    PARAM_KIND_U8 = 0,
    PARAM_KIND_U16,
    PARAM_KIND_F32
} param_kind_t;

typedef struct
{
    const char *name;
    uint16_t offset;
    param_kind_t kind;
    float min_value;
    float max_value;
    uint8_t decimals; /**< 打印时建议的小数位 */
} param_descriptor_t;

/* 注意：名字要和串口命令保持一致，长度不宜超过 12 个字符 */
static const param_descriptor_t s_descriptors[] = {
    /* ---- 控制模式 ---- */
    {"mode", offsetof(boat_params_t, ctrl_mode), PARAM_KIND_U8, 0.0f, 1.0f, 0},

    /* ---- 内环 ---- */
    {"kp", offsetof(boat_params_t, rate_kp), PARAM_KIND_F32, 0.0f, 50.0f, 3},
    {"ki", offsetof(boat_params_t, rate_ki), PARAM_KIND_F32, 0.0f, 50.0f, 3},
    {"kd", offsetof(boat_params_t, rate_kd), PARAM_KIND_F32, 0.0f, 50.0f, 3},

    /* ---- 外环 ---- */
    {"akp", offsetof(boat_params_t, angle_kp), PARAM_KIND_F32, 0.0f, 50.0f, 3},
    {"aki", offsetof(boat_params_t, angle_ki), PARAM_KIND_F32, 0.0f, 50.0f, 3},
    {"akd", offsetof(boat_params_t, angle_kd), PARAM_KIND_F32, 0.0f, 50.0f, 3},

    /* ---- 控制律 ---- */
    {"maxrate", offsetof(boat_params_t, max_yaw_rate_dps), PARAM_KIND_F32, 10.0f, 720.0f, 1},
    {"ff", offsetof(boat_params_t, rudder_ff), PARAM_KIND_F32, 0.0f, 1.5f, 3},
    {"trim", offsetof(boat_params_t, rudder_trim_us), PARAM_KIND_F32, -300.0f, 300.0f, 1},

    /* ---- 接收机标定 ---- */
    {"rcmin", offsetof(boat_params_t, rc_thr_min_us), PARAM_KIND_U16, 800.0f, 1500.0f, 0},
    {"rcmax", offsetof(boat_params_t, rc_thr_max_us), PARAM_KIND_U16, 1500.0f, 2200.0f, 0},
    {"rcmid", offsetof(boat_params_t, rc_rud_center_us), PARAM_KIND_U16, 1200.0f, 1800.0f, 0},
    {"rchalf", offsetof(boat_params_t, rc_rud_half_us), PARAM_KIND_U16, 100.0f, 700.0f, 0},
    {"deadband", offsetof(boat_params_t, rc_deadband_us), PARAM_KIND_U16, 0.0f, 100.0f, 0},

    /* ---- 执行器标定 ---- */
    {"idle", offsetof(boat_params_t, out_thr_idle_us), PARAM_KIND_U16, 900.0f, 1500.0f, 0},
    {"thrmax", offsetof(boat_params_t, out_thr_max_us), PARAM_KIND_U16, 1200.0f, 2100.0f, 0},
    {"rudmid", offsetof(boat_params_t, out_rud_center_us), PARAM_KIND_U16, 1000.0f, 2000.0f, 0},
    {"rudhalf", offsetof(boat_params_t, out_rud_half_us), PARAM_KIND_U16, 100.0f, 500.0f, 0},

    /* ---- 安全策略 ---- */
    {"fsms", offsetof(boat_params_t, fs_timeout_ms), PARAM_KIND_U16, 20.0f, 1000.0f, 0},
    {"armus", offsetof(boat_params_t, arm_throttle_us), PARAM_KIND_U16, 1000.0f, 1500.0f, 0},
    {"armms", offsetof(boat_params_t, arm_hold_ms), PARAM_KIND_U16, 0.0f, 5000.0f, 0},

    /* ---- 参数管理 ---- */
    {"autosave", offsetof(boat_params_t, autosave), PARAM_KIND_U8, 0.0f, 1.0f, 0},

    /* ---- 执行器方向（只能追加在表尾，保证 NVS 旧参数按序号兼容） ---- */
    {"rudinv", offsetof(boat_params_t, rudder_invert), PARAM_KIND_U8, 0.0f, 1.0f, 0},

    /* ---- PID 积分限幅 / 微分低通（内环，us / Hz） ---- */
    {"kimin", offsetof(boat_params_t, rate_i_min_us), PARAM_KIND_F32, -2000.0f, 0.0f, 1},
    {"kimax", offsetof(boat_params_t, rate_i_max_us), PARAM_KIND_F32, 0.0f, 2000.0f, 1},
    {"klpf", offsetof(boat_params_t, rate_d_lpf_hz), PARAM_KIND_F32, 0.0f, 200.0f, 1},

    /* ---- PID 积分限幅 / 微分低通（外环，dps / Hz） ---- */
    {"akimin", offsetof(boat_params_t, angle_i_min_dps), PARAM_KIND_F32, -720.0f, 0.0f, 1},
    {"akimax", offsetof(boat_params_t, angle_i_max_dps), PARAM_KIND_F32, 0.0f, 720.0f, 1},
    {"aklpf", offsetof(boat_params_t, angle_d_lpf_hz), PARAM_KIND_F32, 0.0f, 200.0f, 1},

    /* ---- MPU6050 读数处理 ---- */
    {"imulpf", offsetof(boat_params_t, imu_lpf_hz), PARAM_KIND_F32, 0.0f, 200.0f, 1},
    {"imudz", offsetof(boat_params_t, imu_deadzone_dps), PARAM_KIND_F32, 0.0f, 5.0f, 3},

    /* ---- 遥测（ESP32 新增，追加在表尾） ---- */
    {"telemhz", offsetof(boat_params_t, telem_hz), PARAM_KIND_F32, 0.0f, (float)APP_TELEM_HZ_MAX, 1},

    /* ---- 多 IMU 融合（ESP32 新增，追加在表尾） ---- */
    {"fuse", offsetof(boat_params_t, fuse_mode), PARAM_KIND_U8, 0.0f, 2.0f, 0},
    {"kfqa", offsetof(boat_params_t, kf_q_angle), PARAM_KIND_F32, 0.0f, 100.0f, 2},
    {"kfqb", offsetof(boat_params_t, kf_q_bias), PARAM_KIND_F32, 0.0f, 100.0f, 2},
    {"kfr", offsetof(boat_params_t, kf_r), PARAM_KIND_F32, 0.1f, 1000.0f, 1},
};

static boat_params_t s_params;
static uint32_t s_revision;

/* -------------------------------------------------------------------------- */
/* 内部工具                                                                    */
/* -------------------------------------------------------------------------- */

static float param_clampf(float value, float low, float high)
{
    if (value < low)
    {
        return low;
    }
    if (value > high)
    {
        return high;
    }
    return value;
}

/** 把 float 写进结构体里对应类型的字段（带范围限幅） */
static void param_write(const param_descriptor_t *desc, float value)
{
    uint8_t *field = (uint8_t *)&s_params + desc->offset;
    float clamped = param_clampf(value, desc->min_value, desc->max_value);

    switch (desc->kind)
    {
        case PARAM_KIND_U8:
        {
            uint8_t tmp = (uint8_t)(clamped + 0.5f);
            memcpy(field, &tmp, sizeof(tmp));
            break;
        }
        case PARAM_KIND_U16:
        {
            uint16_t tmp = (uint16_t)(clamped + 0.5f);
            memcpy(field, &tmp, sizeof(tmp));
            break;
        }
        case PARAM_KIND_F32:
        default:
            memcpy(field, &clamped, sizeof(clamped));
            break;
    }
}

/** 读取结构体里对应字段的数值 */
static float param_read(const param_descriptor_t *desc)
{
    const uint8_t *field = (const uint8_t *)&s_params + desc->offset;

    switch (desc->kind)
    {
        case PARAM_KIND_U8:
        {
            uint8_t tmp = 0U;
            memcpy(&tmp, field, sizeof(tmp));
            return (float)tmp;
        }
        case PARAM_KIND_U16:
        {
            uint16_t tmp = 0U;
            memcpy(&tmp, field, sizeof(tmp));
            return (float)tmp;
        }
        case PARAM_KIND_F32:
        default:
        {
            float tmp = 0.0f;
            memcpy(&tmp, field, sizeof(tmp));
            return tmp;
        }
    }
}

static const param_descriptor_t *param_find(const char *name)
{
    uint16_t i;

    if (name == NULL)
    {
        return NULL;
    }

    for (i = 0U; i < (uint16_t)APP_ARRAY_LEN(s_descriptors); i++)
    {
        if (strcmp(s_descriptors[i].name, name) == 0)
        {
            return &s_descriptors[i];
        }
    }
    return NULL;
}

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

void PARAM_Init(void)
{
    PARAM_ResetDefaults();
}

void PARAM_ResetDefaults(void)
{
    s_params.ctrl_mode = (uint8_t)APP_DEFAULT_CTRL_MODE;

    s_params.rate_kp = APP_DEFAULT_RATE_KP;
    s_params.rate_ki = APP_DEFAULT_RATE_KI;
    s_params.rate_kd = APP_DEFAULT_RATE_KD;

    s_params.angle_kp = APP_DEFAULT_ANGLE_KP;
    s_params.angle_ki = APP_DEFAULT_ANGLE_KI;
    s_params.angle_kd = APP_DEFAULT_ANGLE_KD;

    s_params.max_yaw_rate_dps = APP_DEFAULT_MAX_YAW_RATE;
    s_params.rudder_ff = APP_DEFAULT_RUDDER_FF;
    s_params.rudder_trim_us = APP_DEFAULT_RUDDER_TRIM_US;

    s_params.rc_thr_min_us = APP_DEFAULT_RC_THR_MIN_US;
    s_params.rc_thr_max_us = APP_DEFAULT_RC_THR_MAX_US;
    s_params.rc_rud_center_us = APP_DEFAULT_RC_RUD_CENTER_US;
    s_params.rc_rud_half_us = APP_DEFAULT_RC_RUD_HALF_US;
    s_params.rc_deadband_us = APP_DEFAULT_RC_DEADBAND_US;

    s_params.out_thr_idle_us = APP_DEFAULT_OUT_THR_IDLE_US;
    s_params.out_thr_max_us = APP_DEFAULT_OUT_THR_MAX_US;
    s_params.out_rud_center_us = APP_DEFAULT_OUT_RUD_CENTER_US;
    s_params.out_rud_half_us = APP_DEFAULT_OUT_RUD_HALF_US;

    s_params.fs_timeout_ms = APP_DEFAULT_FS_TIMEOUT_MS;
    s_params.arm_throttle_us = APP_DEFAULT_ARM_THROTTLE_US;
    s_params.arm_hold_ms = APP_DEFAULT_ARM_HOLD_MS;

    s_params.autosave = (uint8_t)APP_DEFAULT_PARAM_AUTOSAVE;
    s_params.rudder_invert = (uint8_t)APP_DEFAULT_RUDDER_INVERT;

    s_params.rate_i_min_us = APP_DEFAULT_RATE_I_MIN_US;
    s_params.rate_i_max_us = APP_DEFAULT_RATE_I_MAX_US;
    s_params.rate_d_lpf_hz = APP_DEFAULT_RATE_D_LPF_HZ;

    s_params.angle_i_min_dps = APP_DEFAULT_ANGLE_I_MIN_DPS;
    s_params.angle_i_max_dps = APP_DEFAULT_ANGLE_I_MAX_DPS;
    s_params.angle_d_lpf_hz = APP_DEFAULT_ANGLE_D_LPF_HZ;

    s_params.imu_lpf_hz = APP_DEFAULT_IMU_LPF_HZ;
    s_params.imu_deadzone_dps = APP_DEFAULT_IMU_DEADZONE_DPS;

    s_params.telem_hz = APP_DEFAULT_TELEM_HZ;

    s_params.fuse_mode = (uint8_t)APP_DEFAULT_FUSE_MODE;
    s_params.kf_q_angle = APP_DEFAULT_KF_Q_ANGLE;
    s_params.kf_q_bias = APP_DEFAULT_KF_Q_BIAS;
    s_params.kf_r = APP_DEFAULT_KF_R;

    PARAM_Touch();
}

const boat_params_t *PARAM_Get(void)
{
    return &s_params;
}

boat_params_t *PARAM_GetMutable(void)
{
    return &s_params;
}

void PARAM_Touch(void)
{
    s_revision++;
}

uint32_t PARAM_Revision(void)
{
    return s_revision;
}

int PARAM_SetByName(const char *name, float value)
{
    const param_descriptor_t *desc = param_find(name);

    if (desc == NULL)
    {
        return -1;
    }

    param_write(desc, value);
    PARAM_Touch();
    return 0;
}

int PARAM_GetByName(const char *name, float *value)
{
    const param_descriptor_t *desc = param_find(name);

    if ((desc == NULL) || (value == NULL))
    {
        return -1;
    }

    *value = param_read(desc);
    return 0;
}

float PARAM_GetByIndex(uint16_t index)
{
    if (index >= (uint16_t)APP_ARRAY_LEN(s_descriptors))
    {
        return 0.0f;
    }
    return param_read(&s_descriptors[index]);
}

int PARAM_SetByIndex(uint16_t index, float value)
{
    if (index >= (uint16_t)APP_ARRAY_LEN(s_descriptors))
    {
        return -1;
    }
    param_write(&s_descriptors[index], value);
    PARAM_Touch();
    return 0;
}

void PARAM_PrintAll(void (*print)(const char *name, float value, uint8_t decimals))
{
    uint16_t i;

    if (print == NULL)
    {
        return;
    }

    for (i = 0U; i < (uint16_t)APP_ARRAY_LEN(s_descriptors); i++)
    {
        print(s_descriptors[i].name, param_read(&s_descriptors[i]), s_descriptors[i].decimals);
    }
}

uint16_t PARAM_Count(void)
{
    return (uint16_t)APP_ARRAY_LEN(s_descriptors);
}
