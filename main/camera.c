/*
 * 幻尔 ESP32S3-Cam 视觉模块驱动实现（见 camera.h）
 *   - 新版 I2C master 驱动：i2c_new_master_bus / i2c_master_bus_add_device（与 mpu6050.c 同款）
 *   - 用 I2C_NUM_1（第二路），SDA=17 / SCL=18，100kHz（对齐从机固件配置，别超）
 *   - 从机默认寄存器即 0x00(循迹数据)，直接读 4 字节（与官方 requestFrom(0x52,4) 一致）
 *
 *   视觉外环控制律（循迹开时）：
 *     turn_target = Kline_p·deviation + Kline_d·slope
 *   写入 balance_config()->turn_target，交给现成的转向内环 balance_steer()
 *   （内环再用 gyro_z 阻尼把差速执行得平滑）。串级结构、复用已整定的 Kyaw_d。
 */
#include "camera.h"
#include "balance.h"
#include <stdio.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

static const char *TAG = "camera";

/* ========== I2C 与器件参数 ========== */
#define CAMERA_I2C_PORT     I2C_NUM_1     // 第二路 I2C（MPU6050 占了 I2C_NUM_0）
#define CAMERA_I2C_FREQ_HZ  100000        // 从机固件配的是 100kHz，主机别超
#define CAMERA_ADDR         0x52
#define CAMERA_TIMEOUT_MS   50            // 读超时短一点，别让任务卡住
#define CAMERA_REG_TRACK    0x00          // 循迹数据寄存器

/* ========== 循迹外环参数 ========== */
#define LINE_TURN_LIMIT     300.0f        // 视觉转向设定限幅（与 balance.c TURN_LIMIT 同量级）
#define CAM_FAIL_SAFE       10            // 连续读失败达此数(≈200ms)→turn_target归0(直行兜底)

/* ========== 模块内部状态 ========== */
static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;
static bool           s_inited = false;
static volatile bool  s_camlog = false;              // camlog：周期打印循迹数据
static camera_track_t s_last = {0, 0, 0, false};     // 最近一次读到的数据缓存

esp_err_t camera_init(void)
{
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = CAMERA_I2C_PORT,
        .sda_io_num = CAMERA_SDA_GPIO,
        .scl_io_num = CAMERA_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,   // 短线先用内部上拉；不稳再在SDA/SCL各加4.7k到3.3V
    };
    esp_err_t ret = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "创建第二路 I2C 总线失败: %s", esp_err_to_name(ret));
        return ret;
    }
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = CAMERA_ADDR,
        .scl_speed_hz = CAMERA_I2C_FREQ_HZ,
    };
    ret = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "挂载摄像头(0x%02X)失败: %s", CAMERA_ADDR, esp_err_to_name(ret));
        return ret;
    }
    s_inited = true;
    ESP_LOGI(TAG, "摄像头 I2C 就绪 (I2C1 SDA=GPIO%d SCL=GPIO%d addr=0x%02X %dHz)",
             CAMERA_SDA_GPIO, CAMERA_SCL_GPIO, CAMERA_ADDR, CAMERA_I2C_FREQ_HZ);

    /* 试读一帧确认通信（仅告警、不阻断——摄像头是辅助，绝不能拖垮直立环） */
    camera_track_t t;
    if (camera_read(&t) == ESP_OK) {
        ESP_LOGI(TAG, "首次读取 OK: dev=%d slope=%d", t.deviation, t.slope);
    } else {
        ESP_LOGW(TAG, "首次读取失败：请查 5V/GND、SDA=17/SCL=18、共地，"
                      "以及模块是否已烧【循迹固件】(出厂图传固件不吐 I2C 数据)");
    }
    return ESP_OK;
}

esp_err_t camera_read(camera_track_t *out)
{
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }
    uint8_t buf[4] = {0};
    /* 从机默认寄存器就是 0x00(循迹数据)，直接读 4 字节即可；
     * i2c_master 驱动对同一设备句柄内部加锁，与 camera_task 并发读也安全。*/
    esp_err_t ret = i2c_master_receive(s_dev, buf, sizeof(buf), CAMERA_TIMEOUT_MS);

    camera_track_t t;
    t.deviation = (int8_t)buf[0];
    t.slope     = (int8_t)buf[1];
    t.aux       = buf[2];
    t.ok        = (ret == ESP_OK);
    if (ret == ESP_OK) {
        s_last = t;
    }
    if (out) {
        *out = t;
    }
    return ret;
}

camera_track_t camera_last(void) { return s_last; }

void camera_set_log(bool on) { s_camlog = on; }
bool camera_get_log(void)    { return s_camlog; }

/* 50Hz 摄像头任务：始终读数缓存(供 cam/camlog 看)；循迹开时把偏差→turn_target */
static void camera_task(void *arg)
{
    ESP_LOGI(TAG, "摄像头任务启动 50Hz（循迹默认关；敲 camlog 1 看数据、line 1 开循迹）");
    const TickType_t period = pdMS_TO_TICKS(20);   // 50Hz，约等于摄像头出帧节奏
    int fail = 0, pcnt = 0;
    camera_track_t t = {0, 0, 0, false};

    while (1) {
        vTaskDelay(period);
        esp_err_t ret = camera_read(&t);
        balance_config_t *c = balance_config();

        if (ret != ESP_OK) {
            /* 连续读失败(线松/掉电)：循迹开时把转向归0直行兜底，防止用旧偏差一直打转 */
            if (++fail >= CAM_FAIL_SAFE) {
                if (c->line_en) c->turn_target = 0.0f;
                fail = CAM_FAIL_SAFE;   // 计数封顶，防溢出
            }
        } else {
            fail = 0;
            if (c->line_en) {
                /* ===== 视觉外环：黑线偏差 → 转向设定 =====
                 * deviation>0(线偏右) → turn_target>0 → 经 balance_steer 差速右转把线拉回中心。
                 * ⚠ 方向标定：若实测车朝反方向越跑越偏，把 linp 设为负数即可（等价翻转符号）。
                 * slope 作弯道预判前馈，默认 Kline_d=0 先不用，跑通直线再逐步加。*/
                float turn = c->kline_p * (float)t.deviation + c->kline_d * (float)t.slope;
                if (turn >  LINE_TURN_LIMIT) turn =  LINE_TURN_LIMIT;
                if (turn < -LINE_TURN_LIMIT) turn = -LINE_TURN_LIMIT;
                c->turn_target = turn;   // 交给现成转向内环；内环的 Kyaw_d·gyro_z 阻尼继续生效
            }
        }

        /* camlog：每 ~200ms 打印一次，bring-up 时移动黑线看 dev 符号对不对 */
        if (s_camlog && ++pcnt >= 10) {
            pcnt = 0;
            printf("[cam] dev=%4d slope=%4d aux=%3u %s | line=%s turn=%.1f\r\n",
                   t.deviation, t.slope, t.aux, t.ok ? "ok" : "ERR",
                   c->line_en ? "on" : "off", c->turn_target);
        }
    }
}

void camera_start(void)
{
    /* 优先级 4：低于直立控制任务(6)；钉在 core0（core1 留给 200Hz 直立环，互不抢占）。*/
    xTaskCreatePinnedToCore(camera_task, "camera", 4096, NULL, 4, NULL, 0);
}
