/*
 * 平衡小车 —— 阶段5：直立环（PD）控制框架
 *
 * 硬件：ESP32-S3 + MPU6050(I2C SDA=8/SCL=9) + TB6612 双电机 + 编码器
 * 结构：
 *   esp_timer 每 5ms(200Hz) 唤醒 control_task；control_task 里
 *     ① mpu6050_update() 读姿态(pitch 前后倾 + 角速度)
 *     ② balance_upright_pd() 算 PD 输出
 *     ③ balance_apply() 送左右电机
 *   （I2C 读放在任务里而不是定时器回调里，避免阻塞 esp_timer 任务。）
 *
 * 定时用 200Hz，与 mpu6050.c 互补滤波的 DT=0.005s 一致，务必保持（改周期必须同步改 DT）。
 *
 * ⚠ 上电后 mpu6050_init() 会做约 1s 的陀螺静止校准，此间请【扶住小车、保持静止】。
 *   之后直立环立即开始驱动电机——第一次调试请把小车架空或扶好，Kp/Kd 见 balance.c。
 */
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_timer.h"
#include "esp_log.h"
#include "mpu6050.h"
#include "motor.h"
#include "encoder.h"
#include "balance.h"
#include "camera.h"
#include "console_tune.h"
#include "cmd_core.h"
#include "telemetry.h"
#include "ble_link.h"

static const char *TAG = "balance";

#define CONTROL_PERIOD_US   5000         // 200Hz 控制周期（与 mpu6050.c 的 DT=0.005f 一致，务必同步改）

static TaskHandle_t s_ctrl_task = NULL;

/* esp_timer 回调（默认运行在 esp_timer 任务上下文，非 ISR）：只唤醒控制任务 */
static void ctrl_timer_cb(void *arg)
{
    xTaskNotifyGive(s_ctrl_task);
}

/* 控制任务：被 5ms 节拍唤醒一次，跑一轮“读姿态→PD→驱动电机” */
static void control_task(void *arg)
{
    ESP_LOGI(TAG, "控制任务启动，200Hz 直立环运行中");
    int print_cnt = 0;

    while (1) {
        /* 等定时器节拍；pdTRUE 表示取走后清零，偶尔超时也不会累积错拍 */
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

        mpu6050_data_t d;
        if (mpu6050_update(&d) != ESP_OK) {          // I2C 读失败：安全起见停机
            balance_apply(0, 0);
            continue;
        }

        /* 前后倾角速度 = −gyro_x（方向见 mpu6050.h 说明）；作为直立环微分项 ω */
        float pitch_rate = -d.gyro_x;

        /* 速度环输入：合成前进速度=两轮编码器增量之和（ENC_*_SIGN 对齐方向，见 balance.h）*/
        int spd_l = encoder_get_speed(ENCODER_LEFT);
        int spd_r = encoder_get_speed(ENCODER_RIGHT);
        float speed = (float)(ENC_L_SIGN * spd_l + ENC_R_SIGN * spd_r);

        /* 串级：速度环(PI)→目标角度偏置→直立环(PD)。始终计算以维护滤波/积分/跌倒状态 */
        int out = balance_compute(d.pitch, pitch_rate, speed);
        /* 转向环：用偏航角速度 gyro_z 阻尼 + turn 设定，算左右差速量（0=直行） */
        int turn = balance_steer(d.gyro_z);

        balance_config_t *c = balance_config();
        int st;                                 // 遥测状态: 0=run 1=fallen 2=manual 3=急停失能

        if (!cmd_core_motors_enabled()) {       // ① 软急停最高优先：两轮直接停
            balance_reset();
            out = 0;
            motor_set_speed(MOTOR_LEFT,  0);
            motor_set_speed(MOTOR_RIGHT, 0);
            st = 3;
        } else if (cmd_core_manual_active()) {  // ② 手动测死区：绕过串级直接给两轮
            balance_reset();
            out = cmd_core_manual_value();
            motor_set_speed(MOTOR_LEFT,  out);
            motor_set_speed(MOTOR_RIGHT, out);
            st = 2;
        } else {                                // ③ 正常：输出+转向差速经方向/死区送电机
            balance_apply(out, turn);
            st = balance_is_fallen() ? 1 : 0;
        }

        /* 组遥测快照 → BLE 20Hz 任务据此 notify 给上位机（与 UART 打印解耦） */
        telemetry_t tm = {
            .t_ms  = (uint32_t)(esp_timer_get_time() / 1000),
            .pitch = d.pitch,
            .err   = d.pitch - c->angle_zero,
            .w     = pitch_rate,
            .out   = out,
            .v     = speed,
            .bias  = balance_angle_target(),
            .spd_l = spd_l,
            .spd_r = spd_r,
            .st    = st,
            .kp = c->kp, .kd = c->kd, .ksp = c->ksp, .ksi = c->ksi,
        };
        telemetry_set(&tm);

        /* 每 20 拍(≈200ms)打印一次到 UART，便于观察/调参；可用 `log 0` 关闭。
         * spdL/spdR 是编码器原始增量，用来标定 ENC_*_SIGN；v 是合成速度；bias 是速度环输出 */
        if (++print_cnt >= 20) {
            print_cnt = 0;
            if (cmd_core_telemetry_enabled()) {
                const char *stag = (st == 3) ? "[ESTOP]"
                                 : (st == 2) ? "[MANUAL]"
                                 : (st == 1) ? "[FALLEN-STOP]" : "";
                ESP_LOGI(TAG,
                    "pitch=%6.1f err=%6.1f w=%6.0f out=%5d %s | v=%6.0f bias=%5.1f spdL=%4d spdR=%4d | Kp=%.0f Kd=%.2f Ksp=%.3f Ksi=%.4f",
                    d.pitch, d.pitch - c->angle_zero, pitch_rate, out, stag,
                    speed, balance_angle_target(), spd_l, spd_r,
                    c->kp, c->kd, c->ksp, c->ksi);
            }
        }
    }
}

void app_main(void)
{
    ESP_LOGI(TAG, "===== 平衡小车 阶段5：直立环(PD) =====");

    /* 传感器/执行器初始化。mpu6050_init 内含 ~1s 静止校准，请扶稳保持静止 */
    ESP_ERROR_CHECK(mpu6050_init());
    ESP_ERROR_CHECK(motor_init());
    ESP_ERROR_CHECK(encoder_init());     // 阶段5 暂不用编码器，先初始化留给阶段6速度环
    balance_init();

    /* 建控制任务（钉在 APP CPU，避开 WiFi/系统任务），再启动 200Hz 定时器 */
    xTaskCreatePinnedToCore(control_task, "balance_ctrl", 4096, NULL, 6, &s_ctrl_task, 1);

    const esp_timer_create_args_t targs = {
        .callback = ctrl_timer_cb,
        .name     = "ctrl_5ms",
    };
    esp_timer_handle_t timer = NULL;
    ESP_ERROR_CHECK(esp_timer_create(&targs, &timer));
    ESP_ERROR_CHECK(esp_timer_start_periodic(timer, CONTROL_PERIOD_US));

    ESP_LOGW(TAG, "直立环已启动：Kp/Kd 为占位默认值，请用串口/BLE 命令在线整定");

    /* 摄像头黑线循迹（第二路 I2C，SDA=17/SCL=18，独立于 MPU）。
     * init 失败【不阻断】——摄像头是辅助功能，绝不能因它拖垮直立/速度/手动转向。
     * 循迹默认关(line_en=false)，需在串口/BLE 敲 line 1 开启。*/
    if (camera_init() == ESP_OK) {
        camera_start();
    } else {
        ESP_LOGW(TAG, "摄像头未就绪：循迹不可用，直立/速度/手动转向不受影响（敲 cam 可重试读取）");
    }

    /* 启动串口在线调参 REPL：串口里敲 kp/kd/zero/show/help 即时改参 */
    console_tune_start();

    /* 启动 BLE 链路：上位机(网页仪表盘)可无线看遥测、改 PID、存日志、急停 */
    ble_link_start();
}
