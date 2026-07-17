/*
 * 双路正交编码器读取封装（基于 PCNT 脉冲计数器）
 *   每个编码器 2 相(A/B)，4 倍频正交解码
 *   参考 ESP-IDF 例程 peripherals/pcnt/rotary_encoder
 *
 * 用于中南大学自动化2026 平衡小车课题 —— 阶段4：PCNT 读编码器转速
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================= 编码器引脚分配 =========================
 * 与《平衡车开发指南》保持一致，按实际接线修改这里即可。
 * 注意：编码器输出脚接 ESP32 输入，需与主控共地。
 * ================================================================= */

// 左编码器 A/B 相
#define ENCODER_L_A_GPIO    4
#define ENCODER_L_B_GPIO    5

// 右编码器 A/B 相
#define ENCODER_R_A_GPIO    6
#define ENCODER_R_B_GPIO    7

/* PCNT 硬件计数器上下限。计到限值会自动累加(见 encoder.c 的 accum_count)，
 * 所以 encoder_get_count() 能返回超过 ±1000 的累计值而不丢数 */
#define ENCODER_PCNT_HIGH_LIMIT    1000
#define ENCODER_PCNT_LOW_LIMIT    (-1000)

/* 编码器编号 */
typedef enum {
    ENCODER_LEFT = 0,
    ENCODER_RIGHT,
    ENCODER_NUM,
} encoder_id_t;

/**
 * @brief 初始化两路编码器（各建一个 PCNT 单元 + 2 个通道做正交解码）
 * @return ESP_OK 成功
 */
esp_err_t encoder_init(void);

/**
 * @brief 读取累计脉冲数（有符号，正/反转决定正负）
 * @param id  ENCODER_LEFT / ENCODER_RIGHT
 * @return 自上电(或上次 encoder_clear)以来的累计脉冲
 */
int encoder_get_count(encoder_id_t id);

/**
 * @brief 读取“速度”：距上次调用本函数以来的脉冲增量（有符号）
 *        在固定周期(如控制循环 10ms)里调用，返回值即正比于转速。
 *        内部为每个编码器各自记录上次计数，互不影响。
 * @param id  ENCODER_LEFT / ENCODER_RIGHT
 * @return 本采样周期内的脉冲增量
 */
int encoder_get_speed(encoder_id_t id);

/** @brief 计数清零（同时复位 encoder_get_speed 的基准） */
void encoder_clear(encoder_id_t id);

#ifdef __cplusplus
}
#endif
