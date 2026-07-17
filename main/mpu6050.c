/*
 * MPU6050 姿态读取实现（I2C + 互补滤波）
 *   - 新版 I2C master 驱动：i2c_new_master_bus / i2c_master_bus_add_device
 *   - 从 0x3B 连续读 14 字节：ax ay az temp gx gy gz（各2字节，高字节在前）
 *   - 互补滤波：陀螺积分(短期准) + 加速度解算(长期准) 融合，得到不漂移的倾角
 */
#include "mpu6050.h"
#include <math.h>
#include <stdbool.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "driver/i2c_master.h"
#include "esp_log.h"

static const char *TAG = "mpu6050";

/* ========== I2C 与器件参数 ========== */
#define MPU6050_I2C_PORT       I2C_NUM_0
#define MPU6050_I2C_FREQ_HZ    400000
#define MPU6050_TIMEOUT_MS     1000
#define MPU6050_ADDR           0x68     // AD0 接 GND

/* ========== 寄存器地图 ========== */
#define REG_SMPLRT_DIV     0x19
#define REG_CONFIG         0x1A
#define REG_GYRO_CONFIG    0x1B
#define REG_ACCEL_CONFIG   0x1C
#define REG_ACCEL_XOUT_H   0x3B
#define REG_PWR_MGMT_1     0x6B
#define REG_WHO_AM_I       0x75

/* 量程与灵敏度：陀螺 ±250dps→131 LSB/(°/s)（对齐PJB、分辨率翻倍、平衡车用不到±500），加速度 ±2g→16384 LSB/g */
#define GYRO_FS_SEL    0x00
#define ACCEL_FS_SEL   0x00
#define GYRO_SENS      131.0f
#define ACCEL_SENS     16384.0f

#define RAD2DEG        57.29578f
#define ALPHA          0.98f    // 互补滤波系数（越大越信任陀螺）
#define DT             0.005f   // 采样周期 5ms → 200Hz（须与控制周期 CONTROL_PERIOD_US 一致）

/* ========== 模块内部状态 ========== */
static i2c_master_bus_handle_t s_bus = NULL;
static i2c_master_dev_handle_t s_dev = NULL;
static float s_gx_off = 0, s_gy_off = 0, s_gz_off = 0;   // 陀螺零偏(raw)
static float s_pitch = 0, s_roll = 0;                    // 互补滤波角度状态
static bool  s_inited = false;

/* ---------- 读若干字节（先写寄存器地址再读） ---------- */
static esp_err_t mpu_read(uint8_t reg, uint8_t *data, size_t len)
{
    return i2c_master_transmit_receive(s_dev, &reg, 1, data, len, MPU6050_TIMEOUT_MS);
}

/* ---------- 写单个寄存器 ---------- */
static esp_err_t mpu_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    return i2c_master_transmit(s_dev, buf, sizeof(buf), MPU6050_TIMEOUT_MS);
}

/* ---------- 读一帧原始数据 ---------- */
static esp_err_t mpu_read_raw(int16_t *ax, int16_t *ay, int16_t *az,
                              int16_t *gx, int16_t *gy, int16_t *gz, int16_t *temp)
{
    uint8_t b[14];
    esp_err_t ret = mpu_read(REG_ACCEL_XOUT_H, b, sizeof(b));
    if (ret != ESP_OK) {
        return ret;
    }
    *ax   = (int16_t)((b[0]  << 8) | b[1]);
    *ay   = (int16_t)((b[2]  << 8) | b[3]);
    *az   = (int16_t)((b[4]  << 8) | b[5]);
    *temp = (int16_t)((b[6]  << 8) | b[7]);
    *gx   = (int16_t)((b[8]  << 8) | b[9]);
    *gy   = (int16_t)((b[10] << 8) | b[11]);
    *gz   = (int16_t)((b[12] << 8) | b[13]);
    return ESP_OK;
}

esp_err_t mpu6050_init(void)
{
    /* 1) I2C 总线 + 挂载设备 */
    i2c_master_bus_config_t bus_cfg = {
        .i2c_port = MPU6050_I2C_PORT,
        .sda_io_num = MPU6050_SDA_GPIO,
        .scl_io_num = MPU6050_SCL_GPIO,
        .clk_source = I2C_CLK_SRC_DEFAULT,
        .glitch_ignore_cnt = 7,
        .flags.enable_internal_pullup = true,
    };
    esp_err_t ret = i2c_new_master_bus(&bus_cfg, &s_bus);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "创建 I2C 总线失败: %s", esp_err_to_name(ret));
        return ret;
    }
    i2c_device_config_t dev_cfg = {
        .dev_addr_length = I2C_ADDR_BIT_LEN_7,
        .device_address = MPU6050_ADDR,
        .scl_speed_hz = MPU6050_I2C_FREQ_HZ,
    };
    ret = i2c_master_bus_add_device(s_bus, &dev_cfg, &s_dev);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "挂载 MPU6050 设备失败: %s", esp_err_to_name(ret));
        return ret;
    }
    ESP_LOGI(TAG, "I2C 初始化完成 (SDA=GPIO%d, SCL=GPIO%d, %dHz)",
             MPU6050_SDA_GPIO, MPU6050_SCL_GPIO, MPU6050_I2C_FREQ_HZ);

    /* 2) 读 WHO_AM_I 确认通信 */
    uint8_t who = 0;
    ret = mpu_read(REG_WHO_AM_I, &who, 1);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "读 WHO_AM_I 失败: %s", esp_err_to_name(ret));
        ESP_LOGE(TAG, "请检查: VCC/GND、SDA=GPIO%d、SCL=GPIO%d、AD0 接 GND",
                 MPU6050_SDA_GPIO, MPU6050_SCL_GPIO);
        return ret;
    }
    ESP_LOGI(TAG, "WHO_AM_I = 0x%02X (期望 0x68)", who);

    /* 3) 配置：唤醒 + 采样率 + DLPF + 量程 */
    ret = mpu_write(REG_PWR_MGMT_1, 0x01);          // 唤醒，选 X 轴陀螺 PLL 作时钟
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "唤醒 MPU6050 失败: %s", esp_err_to_name(ret));
        return ret;
    }
    vTaskDelay(pdMS_TO_TICKS(50));
    mpu_write(REG_SMPLRT_DIV, 0x00);                // 采样率 1kHz
    mpu_write(REG_CONFIG, 0x02);                    // DLPF 98Hz/延迟~2.8ms：压在200Hz奈奎斯特(100Hz)以下抗混叠、并抑制机械振动噪声；用一点延迟换掉振动，看Kd能否过2.5（仍远好于原0x03的4.8ms）
    mpu_write(REG_GYRO_CONFIG, GYRO_FS_SEL);        // 陀螺 ±250dps（对齐PJB）
    mpu_write(REG_ACCEL_CONFIG, ACCEL_FS_SEL);      // 加速度 ±2g
    vTaskDelay(pdMS_TO_TICKS(50));
    ESP_LOGI(TAG, "MPU6050 配置完成");

    /* 4) 陀螺零偏校准：静止取平均 */
    ESP_LOGW(TAG, "正在校准陀螺零偏，请保持模块【静止】...");
    const int N = 200;
    float sx = 0, sy = 0, sz = 0;
    for (int i = 0; i < N; i++) {
        int16_t ax, ay, az, gx, gy, gz, tp;
        if (mpu_read_raw(&ax, &ay, &az, &gx, &gy, &gz, &tp) == ESP_OK) {
            sx += gx; sy += gy; sz += gz;
        }
        vTaskDelay(pdMS_TO_TICKS(5));
    }
    s_gx_off = sx / N; s_gy_off = sy / N; s_gz_off = sz / N;
    ESP_LOGI(TAG, "陀螺零偏(raw): gx=%.1f gy=%.1f gz=%.1f", s_gx_off, s_gy_off, s_gz_off);

    /* 5) 用加速度解算角度作为互补滤波初值，避免上电瞬间从 0 慢慢收敛
     *    （方向与 mpu6050_update 保持一致：pitch=前后倾/绕X，roll=左右倾/绕Y） */
    int16_t ax, ay, az, gx, gy, gz, tp;
    if (mpu_read_raw(&ax, &ay, &az, &gx, &gy, &gz, &tp) == ESP_OK) {
        float fax = ax / ACCEL_SENS, fay = ay / ACCEL_SENS, faz = az / ACCEL_SENS;
        s_pitch = atan2f(-fay, sqrtf(fax * fax + faz * faz)) * RAD2DEG;  // 前倾为正
        s_roll  = atan2f(-fax, sqrtf(fay * fay + faz * faz)) * RAD2DEG;  // 右倾为正
    }

    s_inited = true;
    return ESP_OK;
}

esp_err_t mpu6050_update(mpu6050_data_t *out)
{
    if (!s_inited) {
        return ESP_ERR_INVALID_STATE;
    }
    int16_t ax, ay, az, gx, gy, gz, tp;
    esp_err_t ret = mpu_read_raw(&ax, &ay, &az, &gx, &gy, &gz, &tp);
    if (ret != ESP_OK) {
        return ret;
    }

    /* 原始值 → 物理量 */
    float fax = ax / ACCEL_SENS, fay = ay / ACCEL_SENS, faz = az / ACCEL_SENS;
    float fgx = (gx - s_gx_off) / GYRO_SENS;   // 绕 X 角速度(°/s)，前后倾(pitch)轴
    float fgy = (gy - s_gy_off) / GYRO_SENS;   // 绕 Y 角速度(°/s)，左右倾(roll)轴
    float fgz = (gz - s_gz_off) / GYRO_SENS;   // 绕 Z 角速度(°/s)，偏航(yaw)

    /* ===== 按小车实际安装朝向解算角度（移植自 i2c_MPU6050_test，串口实测反推）=====
     * 安装：芯片 +X→右, +Y→前, +Z→上
     *   Pitch = 前后倾（平衡关键轴），前倾为正 —— 绕 X 轴转，角速度 = -gx
     *   Roll  = 左右倾，          右倾为正 —— 绕 Y 轴转，角速度 = +gy
     * 若某方向符号反了：把对应的 *_acc 与其角速度同时取反即可。
     */
    float pitch_acc  = atan2f(-fay, sqrtf(fax * fax + faz * faz)) * RAD2DEG; // 前倾为正
    float roll_acc   = atan2f(-fax, sqrtf(fay * fay + faz * faz)) * RAD2DEG; // 右倾为正
    float pitch_rate = -fgx;   // 前后倾角速度（直立环的 ω 用它）
    float roll_rate  =  fgy;   // 左右倾角速度

    /* 互补滤波：陀螺积分(短期准) + 加速度(长期准) 融合，得到稳定不漂移的角度 */
    s_pitch = ALPHA * (s_pitch + pitch_rate * DT) + (1 - ALPHA) * pitch_acc;
    s_roll  = ALPHA * (s_roll  + roll_rate  * DT) + (1 - ALPHA) * roll_acc;

    if (out) {
        out->pitch     = s_pitch;
        out->roll      = s_roll;
        out->gyro_x    = fgx;
        out->gyro_y    = fgy;
        out->gyro_z    = fgz;
        out->pitch_acc = pitch_acc;
        out->roll_acc  = roll_acc;
        out->temp      = tp / 340.0f + 36.53f;
    }
    return ESP_OK;
}
