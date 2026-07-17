/*
 * ble_link —— 用 NimBLE 实现一条"BLE 串口"(Nordic UART Service, NUS)
 *
 *   服务/特征 UUID 采用业界通用的 NUS：
 *     Service : 6E400001-B5A3-F393-E0A9-E50E24DCCA9E
 *     RX(写)  : 6E400002-...   上位机 → 小车：写入一行文本命令(kp 42 …)
 *     TX(通知): 6E400003-...   小车 → 上位机：notify 遥测行 / 命令回显
 *
 *   RX 收到的每一行都交给 cmd_exec_line()（与 UART 共用命令核）；
 *   一个 20Hz 任务把 telemetry_format_line() 的 CSV 行经 TX notify 出去。
 *   通用 BLE 终端(nRF Connect 等)与上位机 bleak 都能按名 "BalanceCar" 连接。
 *
 * 用于中南大学自动化2026 平衡小车课题 —— 阶段6 无线调参
 */
#pragma once

#include <stdbool.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @brief 启动 BLE 链路：初始化 NimBLE、注册 NUS 服务、开始广告、起遥测发送任务。
 *        须在 balance_init() 之后调用（RX 命令会读写 balance 运行时参数）。
 */
void ble_link_start(void);

/** @brief 是否有上位机已连接且已订阅 TX 通知（供状态显示/日志） */
bool ble_link_connected(void);

#ifdef __cplusplus
}
#endif
