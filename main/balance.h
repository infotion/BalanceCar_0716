/*
 * 平衡小车 —— 直立环（PD）控制框架
 *   阶段5：仅直立环。以 MPU6050 的前后倾角(pitch)与其角速度为输入，
 *          输出送到左右电机，把小车拉回竖直。
 *          PWM_upright = Kp·(pitch − angle_zero) + Kd·pitch_rate
 *
 *   阶段6会在此之上叠加“速度环(PI)”构成串级 PID：速度环输出一个目标
 *   角度偏置，改写 angle_zero，即可复用本文件的直立环。
 *
 * 用于中南大学自动化2026 平衡小车课题
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ===================== 电机方向标定（很重要） =====================
 * 直立环算出一个输出 output，本框架默认把【同一个 output】送给左右轮
 * （motor_set_speed 内部 >0 正转 / <0 反转）。但两个电机在车上是镜像
 * 安装的、编码器/接线也可能不同，需要用下面两个符号把方向对齐：
 *
 *   1) 先让两轮都“正向前进”：若某个轮子转反了，把它的 DIR 取反(-1)；
 *   2) 装车后若小车“顺着倒下的方向冲出去、越扶越倒”，说明整体反馈极性
 *      反了，把两个 DIR 同时取反(都设 -1)即可（等价于给 Kp/Kd 变号）。
 * ================================================================= */
/* 两个都设 −1：由 stg4 正反转测试实测「正转→整车后退」，说明正输出的物理方向
 * 反了，故整体翻转极性，使「正输出 = 物理前进 = 追直立环倾倒方向」。
 * 若日后接线/电机改动导致小车“越扶越倒(顺着倒的方向冲出去)”，把两者改回 +1。 */
#define BALANCE_MOTOR_L_DIR   (-1)
#define BALANCE_MOTOR_R_DIR   (-1)

/* ===== 编码器方向（速度环用）=====
 * 让「小车前进」时合成速度 v = ENC_L_SIGN*spdL + ENC_R_SIGN*spdR 为【正】。
 * 两电机镜像安装，两编码器对同一前进方向常读出相反符号，需靠这两个符号对齐：
 *   ① bring-up：推着车往【标定的前进方向】滚，看串口 spdL/spdR 原始符号，
 *      把某轮 SIGN 取反，使两项同号、合成 v>0（否则相加抵消，速度环失效）；
 *   ② 若启用速度环后小车反而“加速溜车”，说明整体极性反了，两个 SIGN 同时取反。*/
/* 实测(2026-07)：前进时 spdL 为正、spdR 为负（两电机镜像 → 符号相反），
 * 故 ENC_R_SIGN 取 −1，使合成 v = ENC_L_SIGN*spdL + ENC_R_SIGN*spdR 前进为正、不抵消。*/
#define ENC_L_SIGN   (+1)
#define ENC_R_SIGN   (-1)

/* 直立环可调参数。balance_init() 用默认值填充，之后可通过 balance_config()
 * 拿到指针在【运行时】修改（例如串口在线调参），无需每次改宏重新编译。 */
typedef struct {
    float kp;           // 直立环比例：对“倾角偏差”的回复力度（决定“硬不硬”）
    float kd;           // 直立环微分：对“倾倒角速度”的阻尼（决定“抖不抖”）
    float ksp;          // 速度环比例（外环 PI）：对“速度偏差”产生目标角度偏置
    float ksi;          // 速度环积分：消除长期速度静差（注意积分限幅防饱和）
    float speed_target; // 速度环目标速度(合成编码器单位)：0=原地驻停，+前进/−后退，大小=车速；巡航用 `spd` 命令设
    float angle_zero;   // 机械中值(°)：小车恰好平衡站立时的 pitch 读数
    float angle_limit;  // 安全角(°)：|pitch−angle_zero| 超过它判定已倒→停机
    int   out_limit;    // 输出限幅(±)，对应电机量程 MOTOR_MAX_SPEED
    int   deadzone_l;   // 左轮死区补偿(0~out_limit)：克服静摩擦
    int   deadzone_r;   // 右轮死区补偿(0~out_limit)：左右可不同（螺丝/齿箱差异）
    float kyaw_p;       // 转向环比例：turn 设定→差速量（手动/摄像头线偏移的增益）
    float kyaw_d;       // 转向环偏航角速度(gyro_z)阻尼：抵消两轮不对称造成的跑偏（核心）
    float turn_target;  // 转向设定：0=直行，±=左右差速（手动 turn 命令；摄像头循迹时由视觉外环写入）
    bool  line_en;      // 摄像头循迹使能：true=偏差自动写 turn_target；false=手动 turn 命令管
    float kline_p;      // 循迹外环比例：deviation→turn_target 增益（实测方向反了就设负）
    float kline_d;      // 循迹外环微分：slope 前馈增益（弯道预判，默认 0 先不用）
} balance_config_t;

/** @brief 用默认参数初始化直立环（须在 motor_init() 之后调用） */
void balance_init(void);

/** @brief 取配置指针，可运行时读写 kp / kd / angle_zero 等 */
balance_config_t *balance_config(void);

/**
 * @brief 计算一次直立环 PD 输出（不直接驱动电机）
 * @param pitch       当前前后倾角(°)，来自 mpu6050_data_t.pitch
 * @param pitch_rate  前后倾角速度(°/s)，= −mpu6050_data_t.gyro_x（见 mpu6050.h）
 * @return 电机逻辑输出，范围 [−out_limit, +out_limit]；
 *         若 |倾角偏差| 超过 angle_limit（判定已跌倒）则返回 0
 */
int balance_upright_pd(float pitch, float pitch_rate);

/**
 * @brief 串级 PID 一次计算：先跑速度环(PI)得目标角度偏置，再跑直立环(PD)输出
 *        Ksp=Ksi=0 时退化为纯直立环，与 balance_upright_pd 等价。
 * @param pitch      前后倾角(°)
 * @param pitch_rate 前后倾角速度(°/s)，= −mpu6050_data_t.gyro_x
 * @param speed      合成前进速度(编码器脉冲/周期)，前进为正（见 ENC_*_SIGN）
 * @return 电机输出，含限幅与跌倒保护
 */
int balance_compute(float pitch, float pitch_rate, float speed);

/** @brief 上一次速度环输出的目标角度偏置(°)，调试观察用 */
float balance_angle_target(void);

/** @brief 复位速度环积分/滤波状态（启动、重新起摆、进手动模式时调用） */
void balance_reset(void);

/** @brief 上一次 balance_upright_pd() 是否判定为“已跌倒” */
bool balance_is_fallen(void);

/** @brief 最近一次传入 balance_upright_pd() 的 pitch(°)，供串口 `zero` 抓取机械中值 */
float balance_last_pitch(void);

/**
 * @brief 转向环：用偏航角速度(gyro_z)阻尼 + turn 设定，算左右差速量
 * @param yaw_rate 偏航角速度(°/s)，来自 mpu6050_data_t.gyro_z
 * @return 左右差速量(叠加到 balance_apply)；turn_target=0 且 Kyaw_d=0 时为 0
 */
int balance_steer(float yaw_rate);

/**
 * @brief 把直立环输出 + 转向差速送到左右电机
 *        含方向符号(BALANCE_MOTOR_*_DIR)、转向差速与死区补偿；output=0 且 turn=0 时两轮停止
 * @param output balance_compute() 的返回值
 * @param turn   balance_steer() 的返回值（左右差速，0=直行）
 */
void balance_apply(int output, int turn);

#ifdef __cplusplus
}
#endif
