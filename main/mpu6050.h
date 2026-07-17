/*
 * MPU6050 姿态读取封装（I2C，互补滤波输出倾角+角速度）
 *   基于 ESP-IDF v6 新版 I2C master 驱动 driver/i2c_master.h
 *   参考本仓库 i2c_MPU6050_test 工程移植而来
 *
 * 用于中南大学自动化2026 平衡小车课题 —— 阶段5(第1步)：读姿态，为直立环提供角度/角速度
 */
#pragma once

#include <stdint.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ========== I2C 引脚（与《平衡车开发指南》一致，可改） ==========
 * SDA/SCL 需与 ESP32、MPU6050 共地；AD0 接 GND → 器件地址 0x68
 * ============================================================= */
#define MPU6050_SDA_GPIO    8
#define MPU6050_SCL_GPIO    9

/* 一帧姿态数据
 * 方向按实车安装标定（芯片 +X→右, +Y→前, +Z→上），移植自 i2c_MPU6050_test：
 *   pitch = 前后倾（平衡关键轴，绕 X 轴，前倾为正）
 *   roll  = 左右倾（绕 Y 轴，右倾为正） */
typedef struct {
    float pitch;       // 前后倾角(°)：绕 X 轴，前倾为正，互补滤波后（长期不漂移）
    float roll;        // 左右倾角(°)：绕 Y 轴，右倾为正，互补滤波后
    float gyro_x;      // 绕 X 轴角速度(°/s)，已去零偏；前后倾角速度 = -gyro_x
    float gyro_y;      // 绕 Y 轴角速度(°/s)，已去零偏；左右倾角速度 = +gyro_y
    float gyro_z;      // 绕 Z 轴角速度(°/s)，已去零偏（偏航 yaw）
    float pitch_acc;   // 纯加速度解算 前后倾(°)，调试参考
    float roll_acc;    // 纯加速度解算 左右倾(°)，调试参考
    float temp;        // 芯片温度(℃)
} mpu6050_data_t;

/**
 * @brief 初始化 MPU6050
 *        建 I2C 总线+设备、校验 WHO_AM_I、配置量程/低通、陀螺零偏校准。
 *        注意：内部会静止采样约 1 秒做零偏校准，调用时请保持模块【静止】。
 * @return ESP_OK 成功；通信失败会返回错误并打印排查提示
 */
esp_err_t mpu6050_init(void);

/**
 * @brief 读取一帧姿态并做互补滤波，结果写入 *out
 *        需在固定周期（约 100Hz / 每 10ms）调用一次，滤波才准确。
 * @param out 输出姿态数据（可为 NULL，仅更新内部滤波状态）
 * @return ESP_OK 成功；I2C 读失败返回错误
 */
esp_err_t mpu6050_update(mpu6050_data_t *out);

#ifdef __cplusplus
}
#endif
