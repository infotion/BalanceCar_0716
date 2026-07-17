/*
 * 串口在线调参 —— UART(esp_console REPL) 前端
 *   命令实现现在统一放在 cmd_core（UART / BLE 共用），本文件只负责
 *   在 UART0 上拉起 esp_console REPL，并调用 cmd_core_register_console()
 *   注册命令。运行时状态查询(telemetry/manual/…)请用 cmd_core_* 接口。
 *
 *   串口里可敲：kp/kd/ksp/ksi/rst/zero/dz/dzl/dzr/lim/drive/bal/stop/en/log/show/help
 *
 * 用于中南大学自动化2026 平衡小车课题 —— 阶段6 无线调参
 */
#pragma once

#ifdef __cplusplus
extern "C" {
#endif

/** @brief 启动串口调参 REPL（须在 balance_init() 之后调用） */
void console_tune_start(void);

#ifdef __cplusplus
}
#endif
