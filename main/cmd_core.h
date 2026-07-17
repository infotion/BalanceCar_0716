/*
 * cmd_core —— 传输无关的在线调参命令核
 *
 *   把原来只在 UART(esp_console) 里跑的命令，抽成"传输无关"的一层：
 *     · UART  前端(console_tune.c) 注册 esp_console 命令，回调进这里；
 *     · BLE   前端(ble_link.c)     收到一行文本，调 cmd_exec_line() 进这里。
 *   两条通道共用同一套命令实现与同一份运行时状态，改一处两边都生效。
 *
 *   命令的"文字响应"通过 cmd_sink_t 输出：UART 走 stdout，BLE 走 notify。
 *
 * 用于中南大学自动化2026 平衡小车课题 —— 阶段6 无线调参
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 命令文字响应的输出汇聚点（sink）
 *        命令实现调用 sink->write(文本, ctx) 把响应交给具体传输层。
 *        - UART：write 把文本 fputs 到 stdout
 *        - BLE ：write 把文本累积起来，命令跑完后经 TX 特征 notify 出去
 */
typedef struct {
    void (*write)(const char *s, void *ctx);
    void  *ctx;
} cmd_sink_t;

/**
 * @brief 解析并执行一行命令（供 BLE 等非 esp_console 传输使用）
 *        自带极简分词（按空白切分），按首个 token 派发到对应命令实现。
 *        所有文字响应写入 sink。line 可带/不带结尾换行，会自动去除。
 */
void cmd_exec_line(const char *line, const cmd_sink_t *sink);

/**
 * @brief 把全部命令注册到 esp_console（供 UART REPL 前端调用）
 *        注册后即可在串口里敲 kp/kd/show/help 等（与旧行为一致）。
 */
void cmd_core_register_console(void);

/* ===== 运行状态查询：控制循环(main.c)据此决定如何驱动电机 ===== */

/** @brief 周期姿态打印是否开启（log 命令切换） */
bool cmd_core_telemetry_enabled(void);

/** @brief 是否处于手动驱动模式（drive 开启 / bal 退出），用于量电机死区 */
bool cmd_core_manual_active(void);

/** @brief 手动模式下要给两轮的原始输出值 */
int  cmd_core_manual_value(void);

/** @brief 软急停开关：false=强制停机（stop 命令置 false，en 1 恢复）
 *         控制循环每拍先查它，为 false 时两轮直接给 0 并清速度积分。 */
bool cmd_core_motors_enabled(void);

#ifdef __cplusplus
}
#endif
