/**
 * @file    param_store.h
 * @brief   参数掉电保存（ESP32 版）：用 NVS / Preferences 替代 STM32 的 Flash 末页。
 *
 * 为什么换实现
 * ------------
 *  STM32 版要自己找 Flash 最后一页、解锁、擦页、写半字、算 CRC32、回读比对；
 *  ESP32 的 NVS 分区已经做了磨损均衡、掉电原子性与 CRC 校验，直接用 Preferences
 *  存取一个 blob 就够了，而且**不用关心分区表里代码占了多少**。
 *
 * 存储格式（与旧版逻辑保持一致，便于迁移参数）
 * -------------------------------------------
 *  头部：magic('BOAT') + 版本 + 参数个数 + payload 的 CRC32
 *  payload：按 params.cpp 参数描述表顺序排列的 float 数组
 *  校验：magic / 版本 / count / CRC32 任一不符都视为无效 -> 使用出厂默认值。
 *
 * 为什么存 float 数组而不是直接存结构体：
 *  结构体会随编译器的对齐/字段调整而变化，升级固件后可能读错；按参数表顺序存 float
 *  数组，新增参数只需追加在表尾，旧参数仍能正确读回（count 小于当前参数个数时缺失项用默认值）。
 */
#ifndef PARAM_STORE_H
#define PARAM_STORE_H

#include <stdint.h>

/** 参数存储状态（给 status/store 命令与调试用） */
typedef struct
{
    uint8_t stored;        /**< NVS 里存在有效参数（本次上电前保存过） */
    uint8_t loaded;        /**< 本次上电是否成功从 NVS 载入 */
    uint16_t stored_count; /**< NVS 中保存的参数个数 */
    uint32_t saves;        /**< 本次上电成功保存的次数 */
    uint32_t last_error;   /**< 最近一次失败的错误码（0 = 无错） */
} param_store_info_t;

/** 初始化 NVS 命名空间（上电最先调用之一，约 10ms） */
void PARAM_STORE_Init(void);

/**
 * @brief 从 NVS 读取参数并写入运行期参数表
 * @return 1 = 成功载入；0 = 没有有效参数（保持当前值/默认值）
 * @note  只能上电初始化时或用户主动 load 时调用；调用后参数 revision 会 +1
 */
uint8_t PARAM_STORE_Load(void);

/**
 * @brief 把当前运行期参数写入 NVS
 * @return 1 = 成功；0 = 失败（见 param_store_info_t.last_error）
 * @note  阻塞约 5~20ms（NVS 写入+垃圾回收），PWM 由 LEDC 硬件产生，输出不中断
 */
uint8_t PARAM_STORE_Save(void);

/** 擦除已保存的参数（恢复出厂设置后可用，之后上电就是默认参数） */
uint8_t PARAM_STORE_Erase(void);

/** 读取存储状态 */
const param_store_info_t *PARAM_STORE_GetInfo(void);

/** NVS 中是否存在有效参数（不看是否已载入） */
uint8_t PARAM_STORE_IsStored(void);

#endif /* PARAM_STORE_H */
