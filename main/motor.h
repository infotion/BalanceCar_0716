/*
 * TB6612FNG 双路直流电机驱动封装（标准三线接法）
 *   每个电机：1 路 PWM 调速 + 2 个方向脚(IN1/IN2)
 *   调速用 MCPWM 外设，方向/使能用普通 GPIO
 *
 * 用于中南大学自动化2026 平衡小车课题 —— 阶段3：初始化电机、控制正反转
 */
#pragma once

#include <stdbool.h>
#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========================= TB6612 引脚分配 =========================
 * 与《平衡车开发指南》保持一致，按实际接线修改这里即可。
 *
 *   ESP32-S3            TB6612            电机
 *   MOTOR_L_PWM  ---->  PWMA
 *   MOTOR_L_IN1  ---->  AIN1        A 通道 ----> 左电机
 *   MOTOR_L_IN2  ---->  AIN2
 *   MOTOR_R_PWM  ---->  PWMB
 *   MOTOR_R_IN1  ---->  BIN1        B 通道 ----> 右电机
 *   MOTOR_R_IN2  ---->  BIN2
 *   MOTOR_STBY   ---->  STBY (高电平使能，低电平待机)
 * ================================================================= */

// 左电机 —— TB6612 A 通道
#define MOTOR_L_PWM_GPIO    10   // PWMA（速度）
#define MOTOR_L_IN1_GPIO    11   // AIN1（方向）
#define MOTOR_L_IN2_GPIO    12   // AIN2（方向）

// 右电机 —— TB6612 B 通道
#define MOTOR_R_PWM_GPIO    13   // PWMB（速度）
#define MOTOR_R_IN1_GPIO    14   // BIN1（方向）
#define MOTOR_R_IN2_GPIO    15   // BIN2（方向）

// TB6612 使能脚（STBY），高电平使能
#define MOTOR_STBY_GPIO     16

/* PWM 频率：25kHz，超出人耳可听范围，电机不会有电流啸叫 */
#define MOTOR_PWM_FREQ_HZ   25000

/* 逻辑速度满量程。motor_set_speed() 入参范围 [-MOTOR_MAX_SPEED, +MOTOR_MAX_SPEED]，
 * 与开发指南里 balance_compute() 的输出范围一致，后续串级 PID 可直接对接 */
#define MOTOR_MAX_SPEED     1000

/* 电机编号 */
typedef enum {
    MOTOR_LEFT = 0,
    MOTOR_RIGHT,
    MOTOR_NUM,          // 电机数量（也用于数组大小/循环边界）
} motor_id_t;

/**
 * @brief 初始化两路电机
 *        配置 MCPWM(调速) + GPIO(方向/使能)，完成后 TB6612 已使能，
 *        两电机停在“滑行”状态（速度 0）。
 * @return ESP_OK 成功，其它为失败
 */
esp_err_t motor_init(void);

/**
 * @brief 设置单个电机的速度与方向（核心接口）
 * @param id     MOTOR_LEFT / MOTOR_RIGHT
 * @param speed  取值 [-MOTOR_MAX_SPEED, +MOTOR_MAX_SPEED]
 *                 > 0 正转，< 0 反转，= 0 停止(滑行)
 *                 超出范围会自动限幅
 */
esp_err_t motor_set_speed(motor_id_t id, int speed);

/** @brief 正转（便捷封装，speed 取绝对值） */
esp_err_t motor_forward(motor_id_t id, int speed);

/** @brief 反转（便捷封装，speed 取绝对值） */
esp_err_t motor_reverse(motor_id_t id, int speed);

/** @brief 停止：滑行(自由停车)，IN1=IN2=低 */
esp_err_t motor_stop(motor_id_t id);

/** @brief 刹车：短接制动，IN1=IN2=高，比滑行停得更快 */
esp_err_t motor_brake(motor_id_t id);

/**
 * @brief TB6612 总使能 / 待机
 * @param enable true = STBY 拉高使能；false = 拉低进入待机(两电机同时断电)
 */
void motor_enable(bool enable);

#ifdef __cplusplus
}
#endif
