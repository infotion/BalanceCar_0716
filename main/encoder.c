/*
 * 双路正交编码器读取实现（PCNT）
 *   每个编码器占用 1 个 PCNT 单元 + 2 个通道，做 4 倍频正交解码：
 *     通道A：以 A 相为边沿信号、B 相为电平信号
 *     通道B：以 B 相为边沿信号、A 相为电平信号
 *   两个通道的边沿/电平动作组合起来，就能在 A/B 的每个跳变都计一次数，
 *   并根据 A/B 的相位超前关系自动判定正/反转(增或减)。
 */
#include "encoder.h"
#include "driver/pulse_cnt.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "encoder";

/* 毛刺滤波：短于 1us 的脉冲当作干扰滤掉 */
#define ENCODER_GLITCH_NS   1000

typedef struct {
    int gpio_a;
    int gpio_b;
    pcnt_unit_handle_t unit;
    int last_count;          // 供 encoder_get_speed() 计算增量的基准
} encoder_dev_t;

static encoder_dev_t s_encoders[ENCODER_NUM] = {
    [ENCODER_LEFT]  = { .gpio_a = ENCODER_L_A_GPIO, .gpio_b = ENCODER_L_B_GPIO },
    [ENCODER_RIGHT] = { .gpio_a = ENCODER_R_A_GPIO, .gpio_b = ENCODER_R_B_GPIO },
};

/* 配置单个编码器的 PCNT 单元 + 两个正交通道 */
static esp_err_t encoder_setup_unit(encoder_dev_t *enc)
{
    pcnt_unit_config_t unit_config = {
        .high_limit = ENCODER_PCNT_HIGH_LIMIT,
        .low_limit = ENCODER_PCNT_LOW_LIMIT,
        .flags.accum_count = true,        // 计到上下限时自动累加，避免溢出丢数
    };
    ESP_RETURN_ON_ERROR(pcnt_new_unit(&unit_config, &enc->unit), TAG, "new unit failed");

    pcnt_glitch_filter_config_t filter_config = {
        .max_glitch_ns = ENCODER_GLITCH_NS,
    };
    ESP_RETURN_ON_ERROR(pcnt_unit_set_glitch_filter(enc->unit, &filter_config), TAG, "set filter failed");

    // 通道 A：边沿=A 相，电平=B 相
    pcnt_chan_config_t chan_a_config = {
        .edge_gpio_num = enc->gpio_a,
        .level_gpio_num = enc->gpio_b,
    };
    pcnt_channel_handle_t chan_a = NULL;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(enc->unit, &chan_a_config, &chan_a), TAG, "new chan a failed");

    // 通道 B：边沿=B 相，电平=A 相
    pcnt_chan_config_t chan_b_config = {
        .edge_gpio_num = enc->gpio_b,
        .level_gpio_num = enc->gpio_a,
    };
    pcnt_channel_handle_t chan_b = NULL;
    ESP_RETURN_ON_ERROR(pcnt_new_channel(enc->unit, &chan_b_config, &chan_b), TAG, "new chan b failed");

    // 4 倍频正交解码的边沿/电平动作(与 IDF 官方例程一致)
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(chan_a,
            PCNT_CHANNEL_EDGE_ACTION_DECREASE, PCNT_CHANNEL_EDGE_ACTION_INCREASE), TAG, "chan a edge failed");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(chan_a,
            PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG, "chan a level failed");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_edge_action(chan_b,
            PCNT_CHANNEL_EDGE_ACTION_INCREASE, PCNT_CHANNEL_EDGE_ACTION_DECREASE), TAG, "chan b edge failed");
    ESP_RETURN_ON_ERROR(pcnt_channel_set_level_action(chan_b,
            PCNT_CHANNEL_LEVEL_ACTION_KEEP, PCNT_CHANNEL_LEVEL_ACTION_INVERSE), TAG, "chan b level failed");

    // 在上下限设观察点，配合 accum_count 实现累加
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(enc->unit, ENCODER_PCNT_HIGH_LIMIT), TAG, "watch high failed");
    ESP_RETURN_ON_ERROR(pcnt_unit_add_watch_point(enc->unit, ENCODER_PCNT_LOW_LIMIT), TAG, "watch low failed");

    ESP_RETURN_ON_ERROR(pcnt_unit_enable(enc->unit), TAG, "enable failed");
    ESP_RETURN_ON_ERROR(pcnt_unit_clear_count(enc->unit), TAG, "clear failed");
    ESP_RETURN_ON_ERROR(pcnt_unit_start(enc->unit), TAG, "start failed");
    enc->last_count = 0;
    return ESP_OK;
}

esp_err_t encoder_init(void)
{
    for (int i = 0; i < ENCODER_NUM; i++) {
        ESP_RETURN_ON_ERROR(encoder_setup_unit(&s_encoders[i]), TAG, "encoder %d setup failed", i);
    }
    ESP_LOGI(TAG, "编码器初始化完成: 左(A=%d,B=%d) 右(A=%d,B=%d)",
             ENCODER_L_A_GPIO, ENCODER_L_B_GPIO, ENCODER_R_A_GPIO, ENCODER_R_B_GPIO);
    return ESP_OK;
}

int encoder_get_count(encoder_id_t id)
{
    int count = 0;
    if (id < ENCODER_NUM) {
        pcnt_unit_get_count(s_encoders[id].unit, &count);
    }
    return count;
}

int encoder_get_speed(encoder_id_t id)
{
    if (id >= ENCODER_NUM) {
        return 0;
    }
    int cur = 0;
    pcnt_unit_get_count(s_encoders[id].unit, &cur);
    int delta = cur - s_encoders[id].last_count;
    s_encoders[id].last_count = cur;
    return delta;
}

void encoder_clear(encoder_id_t id)
{
    if (id >= ENCODER_NUM) {
        return;
    }
    pcnt_unit_clear_count(s_encoders[id].unit);
    s_encoders[id].last_count = 0;
}
