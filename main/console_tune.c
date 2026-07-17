/*
 * 串口在线调参实现 —— 见 console_tune.h
 *   只做一件事：在 UART0 上起 esp_console REPL，命令交给 cmd_core 注册。
 *   REPL 会接管 UART0 收发并与 ESP_LOG 输出共存。
 */
#include "console_tune.h"
#include "esp_console.h"
#include "esp_log.h"
#include "cmd_core.h"

static const char *TAG = "tune";

void console_tune_start(void)
{
    esp_console_repl_t *repl = NULL;
    esp_console_repl_config_t repl_config = ESP_CONSOLE_REPL_CONFIG_DEFAULT();
    repl_config.prompt = "car>";
    repl_config.max_cmdline_length = 128;

    esp_console_dev_uart_config_t uart_config = ESP_CONSOLE_DEV_UART_CONFIG_DEFAULT();
    ESP_ERROR_CHECK(esp_console_new_repl_uart(&uart_config, &repl_config, &repl));

    /* 命令实现都在 cmd_core（与 BLE 共用同一套） */
    cmd_core_register_console();

    ESP_ERROR_CHECK(esp_console_start_repl(repl));
    ESP_LOGI(TAG, "串口在线调参已就绪，敲 help 看命令（先 show 看当前参数）");
}
