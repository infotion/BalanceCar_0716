/*
 * telemetry —— 遥测快照（控制循环写，BLE 侧读）
 *
 *   控制任务(100Hz) 每拍把一份当前状态 telemetry_set() 进来（临界区保护）；
 *   BLE 侧的 20Hz 定时器 telemetry_format_line() 取最新快照、拼成一行 CSV，
 *   经 TX 特征 notify 给上位机。两侧解耦：控制频率与无线发送频率互不影响。
 *
 *   CSV 行格式（与上位机 protocol.py 约定，字段顺序不可乱改）：
 *     T,<t_ms>,<pitch>,<err>,<w>,<out>,<v>,<bias>,<spdL>,<spdR>,<st>,<kp>,<kd>,<ksp>,<ksi>
 *   其中 st: 0=运行 1=已跌倒停机 2=手动模式 3=急停失能
 */
#pragma once

#include <stdint.h>
#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint32_t t_ms;    // 时间戳(ms)，esp_timer/xTaskGetTickCount 换算
    float    pitch;   // 前后倾角(°)
    float    err;     // 倾角偏差 = pitch - angle_zero(°)
    float    w;       // 前后倾角速度(°/s) = pitch_rate
    int      out;     // 直立环输出(送电机前的逻辑量)
    float    v;       // 合成前进速度(编码器脉冲/周期)
    float    bias;    // 速度环输出的目标角度偏置(°)
    int      spd_l;   // 左编码器原始增量
    int      spd_r;   // 右编码器原始增量
    int      st;      // 状态: 0=run 1=fallen 2=manual 3=disabled(急停)
    float    kp, kd, ksp, ksi;   // 当前 PID 参数(便于上位机回显/记录)
} telemetry_t;

/** @brief 写入最新快照（控制任务每拍调用，临界区保护） */
void telemetry_set(const telemetry_t *t);

/** @brief 取最新快照副本 */
void telemetry_get(telemetry_t *out);

/**
 * @brief 把最新快照拼成一行 "T,...\n" 写入 buf
 * @return 实际写入的字符数（不含结尾 '\0'）；buf 太小则被截断
 */
int  telemetry_format_line(char *buf, size_t n);

#ifdef __cplusplus
}
#endif
