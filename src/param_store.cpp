/**
 * @file    param_store.cpp
 * @brief   参数掉电保存实现（NVS / Preferences + CRC32 校验）。
 *
 * 说明
 * ----
 *  - 命名空间 "boatcfg"，键 "params" 存一个固定长度 blob；
 *  - blob 带 magic/version/count/crc32，任何一项不匹配就用出厂默认值，
 *    这样固件升级、分区表变化都不会读到"半截"的参数；
 *  - 写之前先比对新旧镜像，内容没变就不写，减少 NVS 擦写次数
 *    （调参时频繁 set 但值相同的情况很常见）。
 */
#include "param_store.h"
#include "app_config.h"
#include "params.h"

#include <Preferences.h>
#include <string.h>

/* -------------------------------------------------------------------------- */
/* 存储布局                                                                    */
/* -------------------------------------------------------------------------- */

/** 头部标识：'B''O''A''T' 小端 */
#define STORE_MAGIC         (0x54414F42UL)
#define STORE_VERSION       (1U)
/** payload 固定槽位数：给以后加参数留余量（当前 33 个） */
#define STORE_MAX_PARAMS    (48U)

/** NVS 命名空间与键名（NVS 键名 <= 15 字符） */
#define STORE_NAMESPACE     "boatcfg"
#define STORE_KEY_IMAGE     "params"
#define STORE_KEY_SAVES     "saves"

/** 存储镜像结构：与 STM32 版布局一致（float 数组 + 头部） */
typedef struct
{
    uint32_t magic;
    uint16_t version;
    uint16_t count;
    uint32_t crc32;
    float values[STORE_MAX_PARAMS];
} param_store_image_t;

static param_store_info_t s_info;
static Preferences s_prefs;
static uint8_t s_ready;

/* -------------------------------------------------------------------------- */
/* 内部工具：CRC32                                                            */
/* -------------------------------------------------------------------------- */

/** 标准 CRC32（多项式 0xEDB88320，逐位实现，代码量最小） */
static uint32_t store_crc32(const uint8_t *data, uint32_t length)
{
    uint32_t crc = 0xFFFFFFFFUL;
    uint32_t index;
    uint8_t bit;

    for (index = 0U; index < length; index++)
    {
        crc ^= (uint32_t)data[index];
        for (bit = 0U; bit < 8U; bit++)
        {
            if ((crc & 1UL) != 0UL)
            {
                crc = (crc >> 1U) ^ 0xEDB88320UL;
            }
            else
            {
                crc >>= 1U;
            }
        }
    }
    return crc;
}

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

void PARAM_STORE_Init(void)
{
    memset(&s_info, 0, sizeof(s_info));
    /* readOnly = false：可读可写 */
    s_ready = s_prefs.begin(STORE_NAMESPACE, false) ? 1U : 0U;
    if (s_ready == 0U)
    {
        s_info.last_error = 1U;
        return;
    }
    s_info.saves = s_prefs.getUInt(STORE_KEY_SAVES, 0U);
    s_info.stored = s_prefs.isKey(STORE_KEY_IMAGE) ? 1U : 0U;
}

uint8_t PARAM_STORE_Load(void)
{
    param_store_image_t image;
    uint32_t crc;
    uint16_t count;
    uint16_t index;

    s_info.loaded = 0U;

    if (s_ready == 0U)
    {
        return 0U;
    }

    memset(&image, 0, sizeof(image));
    size_t got = s_prefs.getBytesLength(STORE_KEY_IMAGE);
    if (got != sizeof(image))
    {
        /* 长度不符（没存过 / 旧格式 / 分区被擦） -> 视为无效 */
        return 0U;
    }
    if (s_prefs.getBytes(STORE_KEY_IMAGE, &image, sizeof(image)) != sizeof(image))
    {
        return 0U;
    }

    /* 1. 头部校验 */
    if (image.magic != STORE_MAGIC)
    {
        return 0U;
    }
    if (image.version != (uint16_t)STORE_VERSION)
    {
        return 0U;
    }

    count = image.count;
    if ((count == 0U) || (count > (uint16_t)STORE_MAX_PARAMS) || (count > PARAM_Count()))
    {
        return 0U;
    }

    /* 2. 数据校验（按 sizeof(float) * count 计算，与写入时一致） */
    crc = store_crc32((const uint8_t *)image.values, (uint32_t)count * (uint32_t)sizeof(float));
    if (crc != image.crc32)
    {
        s_info.last_error = 2U;
        return 0U;
    }

    /* 3. 按参数表顺序回填；旧固件保存的参数可能比现在少，缺失项保持默认值 */
    for (index = 0U; index < count; index++)
    {
        (void)PARAM_SetByIndex(index, image.values[index]);
    }

    s_info.stored = 1U;
    s_info.loaded = 1U;
    s_info.stored_count = count;

    return 1U;
}

uint8_t PARAM_STORE_Save(void)
{
    param_store_image_t image;
    param_store_image_t previous;
    uint16_t count = PARAM_Count();
    uint16_t index;
    size_t written;

    if (s_ready == 0U)
    {
        s_info.last_error = 1U;
        return 0U;
    }
    if (count > (uint16_t)STORE_MAX_PARAMS)
    {
        s_info.last_error = 0xFFFFFFFFUL; /* 参数表超过存储槽位数 */
        return 0U;
    }

    /* 1. 在 RAM 里组好镜像 */
    memset(&image, 0, sizeof(image));
    image.magic = STORE_MAGIC;
    image.version = (uint16_t)STORE_VERSION;
    image.count = count;
    for (index = 0U; index < count; index++)
    {
        image.values[index] = PARAM_GetByIndex(index);
    }
    image.crc32 = store_crc32((const uint8_t *)image.values,
                              (uint32_t)count * (uint32_t)sizeof(float));

    /* 2. 内容没变就不写（省 NVS 寿命；调参时重复 set 同一值是常态） */
    if (s_prefs.getBytesLength(STORE_KEY_IMAGE) == sizeof(previous))
    {
        if (s_prefs.getBytes(STORE_KEY_IMAGE, &previous, sizeof(previous)) == sizeof(previous))
        {
            if (memcmp(&previous, &image, sizeof(image)) == 0)
            {
                s_info.last_error = 0U;
                return 1U;
            }
        }
    }

    /* 3. 写 blob + 累加保存计数 */
    written = s_prefs.putBytes(STORE_KEY_IMAGE, &image, sizeof(image));
    if (written != sizeof(image))
    {
        s_info.last_error = 3U;
        return 0U;
    }

    s_info.saves++;
    (void)s_prefs.putUInt(STORE_KEY_SAVES, s_info.saves);
    s_info.stored = 1U;
    s_info.stored_count = count;
    s_info.last_error = 0U;

    return 1U;
}

uint8_t PARAM_STORE_Erase(void)
{
    if (s_ready == 0U)
    {
        return 0U;
    }
    s_info.stored = 0U;
    s_info.stored_count = 0U;
    return s_prefs.remove(STORE_KEY_IMAGE) ? 1U : 0U;
}

const param_store_info_t *PARAM_STORE_GetInfo(void)
{
    return &s_info;
}

uint8_t PARAM_STORE_IsStored(void)
{
    return s_info.stored;
}
