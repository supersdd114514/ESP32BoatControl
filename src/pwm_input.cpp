/**
 * @file    pwm_input.cpp
 * @brief   接收机两路 PWM 输入的 RMT 实现（ESP32 版 pwm_input）。
 *
 * 关键点
 * ------
 *  1. **1MHz 时基**：RMT 时钟 80MHz / 80 = 1MHz，所以 duration 字段直接就是微秒数，
 *     与 STM32 版"1 tick = 1us"保持完全一致的数值语义；
 *  2. **帧结束判定**：idle_threshold = 5000us。50Hz 信号的低电平有 18ms，远超这个值，
 *     所以 RMT 会在低电平 5ms 后结束一帧、把整帧 item 塞进环形缓冲，然后自动重新开始接收
 *     （legacy 驱动在 rx_done 里会重启接收，不需要我们手动 arm）；
 *  3. **毛刺滤波**：filter_ticks_thresh = 100us，窄于 100us 的跳变直接被硬件忽略，
 *     比 STM32 的 IC 数字滤波（约 1.8us）更狠，正好滤掉电机 PWM 串进来的干扰；
 *  4. **内部下拉**：GPIO32/33 支持内部下拉，接收机没插时引脚不会浮空捡噪声，
 *     不会出现"油门乱跳"的假信号（外接 10k 下拉可选，非必需）。
 *
 * 为什么不用脉冲计数中断（attachInterrupt + micros）
 * --------------------------------------------------
 *  ISR 里读微秒会受 WiFi/BLE 中断延迟影响（抖动几十 us），直接吃掉舵量精度；
 *  RMT 是硬件计时，抖动只有 1 个 80MHz 时钟周期（12.5ns）。
 *
 * 数据获取方式
 * ------------
 *  用 `rmt_driver_install` 建立的 **RX 环形缓冲**（freertos/ringbuf.h）：
 *  每帧数据作为一条 ringbuffer item 交给我们，`xRingbufferReceive` 非阻塞取走，
 *  解析完 `vRingbufferReturnItem` 释放。这条路径不需要自己注册 ISR，也不会丢帧。
 */
#include "pwm_input.h"
#include "app_config.h"

#include <Arduino.h>
#include <driver/rmt.h>
#include <freertos/FreeRTOS.h>
#include <freertos/ringbuf.h>
#include <string.h>

/** 单通道内部状态（只在一个任务里写：控制任务；共用一个读者，无需加锁） */
typedef struct
{
    uint16_t pulse_us;
    uint16_t period_us;
    uint32_t update_count;
    uint32_t last_update_ms;
    uint8_t valid;
} pwm_input_state_t;

/** 通道 -> RMT 通道号 / GPIO 的映射表 */
static const int s_rmt_channel[PWM_INPUT_CH_COUNT] = {APP_RMT_CH_RC1, APP_RMT_CH_RC2};
static const int s_gpio[PWM_INPUT_CH_COUNT] = {APP_PIN_RC1, APP_PIN_RC2};

static pwm_input_state_t s_ch[PWM_INPUT_CH_COUNT];
static RingbufHandle_t s_ringbuf[PWM_INPUT_CH_COUNT];
static uint32_t s_last_rearm_ms[PWM_INPUT_CH_COUNT];
static uint32_t s_last_count[PWM_INPUT_CH_COUNT];
static uint8_t s_ready;

/* -------------------------------------------------------------------------- */
/* 内部函数                                                                    */
/* -------------------------------------------------------------------------- */

/** 启动一路 RMT 接收（失败返回 ESP_OK 以外） */
static esp_err_t pwm_input_start_channel(uint8_t index)
{
    rmt_config_t cfg = RMT_DEFAULT_CONFIG_RX((gpio_num_t)s_gpio[index],
                                             (rmt_channel_t)s_rmt_channel[index]);

    /* 1MHz 计数：duration 直接就是 us */
    cfg.clk_div = (uint8_t)APP_RMT_CLK_DIV;
    /* 帧结束判定 + 毛刺滤波 */
    cfg.rx_config.idle_threshold = (uint16_t)APP_RMT_IDLE_THRESHOLD;
    cfg.rx_config.filter_en = true;
    cfg.rx_config.filter_ticks_thresh = (uint8_t)APP_RMT_GLITCH_FILTER_US;

    if (rmt_config(&cfg) != ESP_OK)
    {
        return ESP_FAIL;
    }
    /* 环形缓冲大小以字节计；1000 个 item（4 字节/个）= 4KB，50Hz 下够缓 10 秒 */
    if (rmt_driver_install((rmt_channel_t)s_rmt_channel[index],
                           APP_RMT_RX_BUF_ITEMS * sizeof(rmt_item32_t), 0) != ESP_OK)
    {
        return ESP_FAIL;
    }
    if (rmt_get_ringbuf_handle((rmt_channel_t)s_rmt_channel[index], &s_ringbuf[index]) != ESP_OK)
    {
        s_ringbuf[index] = NULL;
        return ESP_FAIL;
    }
    return rmt_rx_start((rmt_channel_t)s_rmt_channel[index], true);
}

/**
 * @brief 取走并解析一路 RMT 环形缓冲里的整帧数据
 *
 * RMT 给的是"边沿序列"：每个 item 包含 (level0,duration0) 和 (level1,duration1)。
 * 对 50Hz 接收机信号，一帧就是 "高(脉宽) + 低(剩余周期)"。
 * 这里按"哪一段是高电平"来取脉宽，兼容个别遥控器一帧开头先出现低电平的情况。
 */
static void pwm_input_drain(uint8_t index)
{
    const uint32_t now_ms = millis();
    size_t length = 0U;
    rmt_item32_t *items;

    if (s_ringbuf[index] == NULL)
    {
        return;
    }

    /* 非阻塞取一整帧；一次只处理一块，避免长时间占用控制周期 */
    items = (rmt_item32_t *)xRingbufferReceive(s_ringbuf[index], &length, 0);
    if (items == NULL)
    {
        return;
    }

    {
        size_t item_count = length / sizeof(rmt_item32_t);
        size_t i;

        /* 单帧最多处理 64 个 item，防止异常信号刷屏 */
        if (item_count > 64U)
        {
            item_count = 64U;
        }

        for (i = 0U; i < item_count; i++)
        {
            uint32_t high_us;
            uint32_t low_us;
            uint32_t period_us;

            if (items[i].level0 != 0)
            {
                /* 常见情况：先高后低 */
                high_us = items[i].duration0;
                low_us = items[i].duration1;
            }
            else
            {
                /* 少数情况：帧从低电平开始，则高电平在第二段 */
                high_us = items[i].duration1;
                low_us = items[i].duration0;
            }

            period_us = high_us + low_us;

            /* 合理性检查：过滤非 RC 信号、毛刺以及超出量程的异常帧（与 STM32 版一致） */
            if ((period_us < (uint32_t)APP_RC_PERIOD_MIN_US) ||
                (period_us > (uint32_t)APP_RC_PERIOD_MAX_US))
            {
                continue;
            }
            if ((high_us < (uint32_t)APP_RC_PULSE_MIN_US) ||
                (high_us > (uint32_t)APP_RC_PULSE_MAX_US))
            {
                continue;
            }
            if (high_us >= period_us)
            {
                continue;
            }

            s_ch[index].pulse_us = (uint16_t)high_us;
            s_ch[index].period_us = (uint16_t)period_us;
            s_ch[index].last_update_ms = now_ms;
            s_ch[index].update_count++;
            s_ch[index].valid = 1U;
        }
    }

    vRingbufferReturnItem(s_ringbuf[index], (void *)items);
}

/* -------------------------------------------------------------------------- */
/* 公共接口                                                                    */
/* -------------------------------------------------------------------------- */

uint8_t PWM_INPUT_Init(void)
{
    uint8_t index;
    uint8_t ok = 1U;

    memset(s_ch, 0, sizeof(s_ch));
    memset(s_ringbuf, 0, sizeof(s_ringbuf));
    memset(s_last_rearm_ms, 0, sizeof(s_last_rearm_ms));
    memset(s_last_count, 0, sizeof(s_last_count));

    for (index = 0U; index < (uint8_t)PWM_INPUT_CH_COUNT; index++)
    {
        if (pwm_input_start_channel(index) != ESP_OK)
        {
            ok = 0U;
        }
        /* 内部下拉必须放在 rmt_config 之后：rmt_config 内部会调 gpio_set_direction()
         * 把引脚设成输入，某些 IDF 版本会顺带复位上下拉配置；先配 RMT 再开下拉最稳。
         * GPIO32/33 支持内部下拉，接收机没插时引脚不会浮空捡噪声。 */
        pinMode(s_gpio[index], INPUT_PULLDOWN);
        s_last_rearm_ms[index] = millis();
    }

    s_ready = ok;
    return ok;
}

void PWM_INPUT_Task(uint16_t stale_timeout_ms)
{
    uint32_t now_ms = millis();
    uint8_t index;

    if (stale_timeout_ms == 0U)
    {
        stale_timeout_ms = APP_RC_STALE_MS;
    }

    for (index = 0U; index < (uint8_t)PWM_INPUT_CH_COUNT; index++)
    {
        /* 1. 先取走硬件缓冲里的全部新数据 */
        pwm_input_drain(index);

        /* 2. 超时判定：接收机失联 / 信号异常 */
        if (s_ch[index].update_count == 0U)
        {
            /* 上电后还没捕获到第一个完整周期 */
            s_ch[index].valid = 0U;
        }
        else if ((uint32_t)(now_ms - s_ch[index].last_update_ms) > (uint32_t)stale_timeout_ms)
        {
            s_ch[index].valid = 0U;
        }
        else
        {
            /* 刚更新过，valid 已由 drain() 置 1 */
        }

        /* 3. 自恢复看门狗：2s 完全没新数据就重启一次 RMT 接收。
         *    legacy 驱动在帧结束后会自动重启，但如果环形缓冲/驱动异常，
         *    重启一次比一直瞎等更靠谱（等价于 STM32 版重挂中断的思路）。 */
        if (s_ch[index].update_count == s_last_count[index])
        {
            if ((uint32_t)(now_ms - s_last_rearm_ms[index]) > 2000U)
            {
                (void)rmt_rx_stop((rmt_channel_t)s_rmt_channel[index]);
                (void)rmt_rx_start((rmt_channel_t)s_rmt_channel[index], true);
                s_last_rearm_ms[index] = now_ms;
            }
        }
        else
        {
            s_last_count[index] = s_ch[index].update_count;
            s_last_rearm_ms[index] = now_ms;
        }
    }
}

uint16_t PWM_INPUT_GetPulseUs(pwm_input_channel_t channel)
{
    if (channel >= PWM_INPUT_CH_COUNT)
    {
        return 0U;
    }
    return s_ch[channel].pulse_us;
}

uint16_t PWM_INPUT_GetPeriodUs(pwm_input_channel_t channel)
{
    if (channel >= PWM_INPUT_CH_COUNT)
    {
        return 0U;
    }
    return s_ch[channel].period_us;
}

uint8_t PWM_INPUT_IsValid(pwm_input_channel_t channel)
{
    if (channel >= PWM_INPUT_CH_COUNT)
    {
        return 0U;
    }
    return s_ch[channel].valid;
}

uint8_t PWM_INPUT_IsAllValid(void)
{
    uint8_t index;

    for (index = 0U; index < (uint8_t)PWM_INPUT_CH_COUNT; index++)
    {
        if (s_ch[index].valid == 0U)
        {
            return 0U;
        }
    }
    return 1U;
}

void PWM_INPUT_GetInfo(pwm_input_channel_t channel, pwm_input_info_t *info)
{
    if ((channel >= PWM_INPUT_CH_COUNT) || (info == NULL))
    {
        return;
    }

    info->pulse_us = s_ch[channel].pulse_us;
    info->period_us = s_ch[channel].period_us;
    info->update_count = s_ch[channel].update_count;
    info->last_update_ms = s_ch[channel].last_update_ms;
    info->valid = s_ch[channel].valid;
}

uint8_t PWM_INPUT_IsReady(void)
{
    return s_ready;
}
