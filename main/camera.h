/*
 * 幻尔 ESP32S3-Cam 视觉模块驱动（I2C 主机，读黑线循迹偏差）
 *   模块作为 I2C 从机(地址 0x52)，寄存器 0x00 返回 4 字节：
 *     data[0]=deviation(偏差) data[1]=slope(斜率) data[2..3]=预留
 *   本车作为主机，单开【第二路 I2C】读它——与 MPU6050 的 I2C0 完全隔离，
 *   避免摄像头(从机)时钟拉伸/抽风拖累 200Hz 直立环。
 *
 * 用于中南大学自动化2026 平衡小车课题 —— 阶段7：摄像头黑线循迹
 */
#pragma once

#include <stdint.h>
#include <stdbool.h>
#include "esp_err.h"

#ifdef __cplusplus
extern "C" {
#endif

/* ===== 第二路 I2C 引脚（独立于 MPU6050 的 SDA8/SCL9）=====
 * 摄像头 IIC 4 针：5V、GND、SDA、SCL；SDA/SCL 均 3.3V 电平，直连不用电平转换。
 * 必须共地；5V 供电务必确认那对针脚是 ~5V 而非 VM(电机电压)，否则会烧模块。*/
#define CAMERA_SDA_GPIO   17
#define CAMERA_SCL_GPIO   18

/* 一帧循迹数据 */
typedef struct {
    int8_t  deviation;   /* 黑线中心偏差 -128~127：负=线偏左, 正=线偏右, 0=居中(或丢线) */
    int8_t  slope;       /* 线倾斜 -128~127：负=左倾"\", 正=右倾"/", 0=垂直（估算值，偏噪） */
    uint8_t aux;         /* data[2] 预留：当前固件恒为 0；将来可放"找到线/面积"标志 */
    bool    ok;          /* 本次 I2C 读是否成功（false=通信异常，接线/固件/掉电） */
} camera_track_t;

/** @brief 建第二路 I2C 总线并挂载摄像头(0x52)。失败返回错误但不应阻断系统（摄像头是辅助功能）。*/
esp_err_t camera_init(void);

/** @brief 读一帧循迹数据（读寄存器 0x00，4 字节）。out 可为 NULL。*/
esp_err_t camera_read(camera_track_t *out);

/** @brief 取最近一次成功读到的循迹数据（供 cam 命令/遥测显示，不触发 I2C）。*/
camera_track_t camera_last(void);

/** @brief 启动 50Hz 摄像头任务：始终读数缓存；仅当循迹使能(line_en)时把偏差写入 turn_target。*/
void camera_start(void);

/** @brief camlog：开/关循迹数据周期打印（bring-up 时看偏差符号对不对）。*/
void camera_set_log(bool on);
bool camera_get_log(void);

#ifdef __cplusplus
}
#endif
