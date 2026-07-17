/*
 * TB6612FNG 双路直流电机驱动实现
 *   调速：MCPWM 外设，两个电机共用 1 个 timer(同频率)，各用 1 个 operator+comparator+generator
 *   方向：GPIO 控制 IN1/IN2
 *   使能：GPIO 控制 STBY
 *
 * TB6612 单通道真值表(以 A 通道为例, STBY=高)：
 *   IN1  IN2  PWM      输出       说明
 *    H    L    ~        正转(CW)   PWM 高电平段驱动、低电平段短接制动 → 快速衰减
 *    L    H    ~        反转(CCW)
 *    H    H    x        短接制动(急停)
 *    L    L    x        滑行(自由停车/高阻)
 */
#include "motor.h"
#include "driver/gpio.h"
#include "driver/mcpwm_prelude.h"
#include "esp_log.h"
#include "esp_check.h"

static const char *TAG = "motor";

/* MCPWM 定时器分辨率：10MHz，1 tick = 0.1us */
#define MOTOR_MCPWM_RESOLUTION_HZ   10000000
/* 一个 PWM 周期的 tick 数 = 分辨率 / 频率。25kHz 时 = 400，即占空比分辨率 400 级 */
#define MOTOR_MCPWM_PERIOD_TICKS    (MOTOR_MCPWM_RESOLUTION_HZ / MOTOR_PWM_FREQ_HZ)

/* 每个电机的运行时句柄 */
typedef struct {
    int in1_gpio;                     // 方向脚 IN1
    int in2_gpio;                     // 方向脚 IN2
    mcpwm_cmpr_handle_t comparator;   // 比较器，写入它即改变占空比
} motor_dev_t;

static motor_dev_t s_motors[MOTOR_NUM] = {
    [MOTOR_LEFT]  = { .in1_gpio = MOTOR_L_IN1_GPIO, .in2_gpio = MOTOR_L_IN2_GPIO },
    [MOTOR_RIGHT] = { .in1_gpio = MOTOR_R_IN1_GPIO, .in2_gpio = MOTOR_R_IN2_GPIO },
};

/* 把一路 PWM 输出挂到指定 timer 上：新建 operator + comparator + generator */
static esp_err_t motor_setup_pwm(mcpwm_timer_handle_t timer, int pwm_gpio,
                                 mcpwm_cmpr_handle_t *out_cmpr)
{
    mcpwm_oper_handle_t oper = NULL;
    mcpwm_operator_config_t oper_cfg = {
        .group_id = 0,                // 必须与 timer 同组
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_operator(&oper_cfg, &oper), TAG, "new operator failed");
    ESP_RETURN_ON_ERROR(mcpwm_operator_connect_timer(oper, timer), TAG, "connect timer failed");

    mcpwm_comparator_config_t cmpr_cfg = {
        .flags.update_cmp_on_tez = true,   // 计数器归零时才更新比较值，避免占空比切换毛刺
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_comparator(oper, &cmpr_cfg, out_cmpr), TAG, "new comparator failed");

    mcpwm_gen_handle_t gen = NULL;
    mcpwm_generator_config_t gen_cfg = {
        .gen_gpio_num = pwm_gpio,
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_generator(oper, &gen_cfg, &gen), TAG, "new generator failed");

    // 边沿对齐 PWM：计数到 0(timer empty)输出高电平，计数到比较值输出低电平
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_action_on_timer_event(gen,
            MCPWM_GEN_TIMER_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, MCPWM_TIMER_EVENT_EMPTY, MCPWM_GEN_ACTION_HIGH)),
            TAG, "set timer action failed");
    ESP_RETURN_ON_ERROR(mcpwm_generator_set_action_on_compare_event(gen,
            MCPWM_GEN_COMPARE_EVENT_ACTION(MCPWM_TIMER_DIRECTION_UP, *out_cmpr, MCPWM_GEN_ACTION_LOW)),
            TAG, "set compare action failed");

    ESP_RETURN_ON_ERROR(mcpwm_comparator_set_compare_value(*out_cmpr, 0), TAG, "set compare failed");  // 初始占空比 0
    return ESP_OK;
}

esp_err_t motor_init(void)
{
    // 1) 方向脚 + STBY 全部配成输出
    gpio_config_t io_conf = {
        .mode = GPIO_MODE_OUTPUT,
        .pin_bit_mask = (1ULL << MOTOR_L_IN1_GPIO) | (1ULL << MOTOR_L_IN2_GPIO) |
                        (1ULL << MOTOR_R_IN1_GPIO) | (1ULL << MOTOR_R_IN2_GPIO) |
                        (1ULL << MOTOR_STBY_GPIO),
    };
    ESP_RETURN_ON_ERROR(gpio_config(&io_conf), TAG, "gpio config failed");

    // 初始：方向脚全低(滑行)，STBY 先拉低(待机)，等 PWM 就绪再使能
    gpio_set_level(MOTOR_L_IN1_GPIO, 0);
    gpio_set_level(MOTOR_L_IN2_GPIO, 0);
    gpio_set_level(MOTOR_R_IN1_GPIO, 0);
    gpio_set_level(MOTOR_R_IN2_GPIO, 0);
    gpio_set_level(MOTOR_STBY_GPIO, 0);

    // 2) 新建一个 MCPWM timer，两个电机共用(同频率)
    mcpwm_timer_handle_t timer = NULL;
    mcpwm_timer_config_t timer_cfg = {
        .group_id = 0,
        .clk_src = MCPWM_TIMER_CLK_SRC_DEFAULT,
        .resolution_hz = MOTOR_MCPWM_RESOLUTION_HZ,
        .count_mode = MCPWM_TIMER_COUNT_MODE_UP,
        .period_ticks = MOTOR_MCPWM_PERIOD_TICKS,
    };
    ESP_RETURN_ON_ERROR(mcpwm_new_timer(&timer_cfg, &timer), TAG, "new timer failed");

    // 3) 两路电机各建一路 PWM 输出
    ESP_RETURN_ON_ERROR(motor_setup_pwm(timer, MOTOR_L_PWM_GPIO, &s_motors[MOTOR_LEFT].comparator),
                        TAG, "left pwm setup failed");
    ESP_RETURN_ON_ERROR(motor_setup_pwm(timer, MOTOR_R_PWM_GPIO, &s_motors[MOTOR_RIGHT].comparator),
                        TAG, "right pwm setup failed");

    // 4) 启动 timer(自由运行)
    ESP_RETURN_ON_ERROR(mcpwm_timer_enable(timer), TAG, "timer enable failed");
    ESP_RETURN_ON_ERROR(mcpwm_timer_start_stop(timer, MCPWM_TIMER_START_NO_STOP), TAG, "timer start failed");

    // 5) 使能 TB6612
    gpio_set_level(MOTOR_STBY_GPIO, 1);

    ESP_LOGI(TAG, "电机初始化完成: 左(PWM=%d,IN1=%d,IN2=%d) 右(PWM=%d,IN1=%d,IN2=%d) STBY=%d, PWM=%dHz",
             MOTOR_L_PWM_GPIO, MOTOR_L_IN1_GPIO, MOTOR_L_IN2_GPIO,
             MOTOR_R_PWM_GPIO, MOTOR_R_IN1_GPIO, MOTOR_R_IN2_GPIO,
             MOTOR_STBY_GPIO, MOTOR_PWM_FREQ_HZ);
    return ESP_OK;
}

/* 内部：把逻辑速度大小(0..MOTOR_MAX_SPEED) 换算成占空比 tick 并写入比较器 */
static void motor_apply_duty(motor_id_t id, int magnitude)
{
    if (magnitude < 0) magnitude = 0;
    if (magnitude > MOTOR_MAX_SPEED) magnitude = MOTOR_MAX_SPEED;
    uint32_t ticks = (uint32_t)((uint64_t)magnitude * MOTOR_MCPWM_PERIOD_TICKS / MOTOR_MAX_SPEED);
    mcpwm_comparator_set_compare_value(s_motors[id].comparator, ticks);
}

esp_err_t motor_set_speed(motor_id_t id, int speed)
{
    if (id >= MOTOR_NUM) return ESP_ERR_INVALID_ARG;

    if (speed > 0) {
        // 正转：IN1=高, IN2=低
        gpio_set_level(s_motors[id].in1_gpio, 1);
        gpio_set_level(s_motors[id].in2_gpio, 0);
        motor_apply_duty(id, speed);
    } else if (speed < 0) {
        // 反转：IN1=低, IN2=高
        gpio_set_level(s_motors[id].in1_gpio, 0);
        gpio_set_level(s_motors[id].in2_gpio, 1);
        motor_apply_duty(id, -speed);
    } else {
        // 停止(滑行)：IN1=低, IN2=低, 占空比 0
        gpio_set_level(s_motors[id].in1_gpio, 0);
        gpio_set_level(s_motors[id].in2_gpio, 0);
        motor_apply_duty(id, 0);
    }
    return ESP_OK;
}

esp_err_t motor_forward(motor_id_t id, int speed)
{
    return motor_set_speed(id, speed < 0 ? -speed : speed);
}

esp_err_t motor_reverse(motor_id_t id, int speed)
{
    return motor_set_speed(id, -(speed < 0 ? -speed : speed));
}

esp_err_t motor_stop(motor_id_t id)
{
    return motor_set_speed(id, 0);
}

esp_err_t motor_brake(motor_id_t id)
{
    if (id >= MOTOR_NUM) return ESP_ERR_INVALID_ARG;
    // 短接制动：IN1=高, IN2=高
    gpio_set_level(s_motors[id].in1_gpio, 1);
    gpio_set_level(s_motors[id].in2_gpio, 1);
    motor_apply_duty(id, 0);   // 制动时占空比与结果无关，置 0
    return ESP_OK;
}

void motor_enable(bool enable)
{
    gpio_set_level(MOTOR_STBY_GPIO, enable ? 1 : 0);
}
