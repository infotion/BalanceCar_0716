/*
 * ble_link 实现 —— NimBLE NUS "BLE 串口"，见 ble_link.h
 *   骨架参照 ESP-IDF 例程 examples/bluetooth/nimble/bleprph。
 */
#include "ble_link.h"

#include <string.h>
#include "esp_log.h"
#include "nvs_flash.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"

#include "nimble/nimble_port.h"
#include "nimble/nimble_port_freertos.h"
#include "host/ble_hs.h"
#include "host/ble_uuid.h"
#include "host/util/util.h"
#include "services/gap/ble_svc_gap.h"
#include "services/gatt/ble_svc_gatt.h"

#include "cmd_core.h"
#include "telemetry.h"

static const char *TAG = "ble";

#define BLE_DEVICE_NAME     "BalanceCar"
#define TELE_PERIOD_MS      50          /* 遥测发送周期(20Hz) */

/* NimBLE 的 BLE_UUID128_INIT 按【小端】(LSB 在前) 填字节，
 * 即把 UUID 字符串的 16 字节整体反序。下面是 NUS 三个 UUID 的小端形式。*/
/* 6E400001-B5A3-F393-E0A9-E50E24DCCA9E */
static const ble_uuid128_t s_uuid_svc = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x01, 0x00, 0x40, 0x6e);
/* 6E400002-... (RX, 上位机写) */
static const ble_uuid128_t s_uuid_rx = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x02, 0x00, 0x40, 0x6e);
/* 6E400003-... (TX, 小车通知) */
static const ble_uuid128_t s_uuid_tx = BLE_UUID128_INIT(
    0x9e, 0xca, 0xdc, 0x24, 0x0e, 0xe5, 0xa9, 0xe0,
    0x93, 0xf3, 0xa3, 0xb5, 0x03, 0x00, 0x40, 0x6e);

static uint16_t s_conn_handle   = BLE_HS_CONN_HANDLE_NONE;
static uint16_t s_rx_val_handle = 0;
static uint16_t s_tx_val_handle = 0;
static bool     s_tx_subscribed = false;
static uint8_t  s_own_addr_type = 0;

void ble_store_config_init(void);   /* NimBLE 提供，用于 bond 存储(此处保守调用) */
static void ble_advertise(void);

bool ble_link_connected(void)
{
    return s_conn_handle != BLE_HS_CONN_HANDLE_NONE && s_tx_subscribed;
}

/* ===================== TX：把文本切成 <=MTU 的块 notify 出去 ===================== */
static void ble_tx_send(const char *data, size_t len)
{
    if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_tx_subscribed) return;

    uint16_t mtu = ble_att_mtu(s_conn_handle);
    size_t chunk = (mtu > 3) ? (size_t)(mtu - 3) : 20;   /* ATT 头占 3 字节 */

    for (size_t off = 0; off < len; off += chunk) {
        size_t this_len = len - off;
        if (this_len > chunk) this_len = chunk;
        struct os_mbuf *om = ble_hs_mbuf_from_flat(data + off, this_len);
        if (!om) break;
        /* notify_custom 会接管并释放 om，无需手动 free */
        if (ble_gatts_notify_custom(s_conn_handle, s_tx_val_handle, om) != 0) break;
    }
}

/* ===================== RX：命令响应累积 sink ===================== */
typedef struct { char buf[256]; size_t len; } resp_acc_t;

static void resp_write(const char *s, void *ctx)
{
    resp_acc_t *a = (resp_acc_t *)ctx;
    size_t sl = strlen(s);
    size_t space = (a->len < sizeof(a->buf) - 1) ? (sizeof(a->buf) - 1 - a->len) : 0;
    if (space == 0) return;
    if (sl > space) sl = space;
    memcpy(a->buf + a->len, s, sl);
    a->len += sl;
    a->buf[a->len] = '\0';
}

/* 收到一次 BLE 写：可能含多行，按 '\n' 逐行执行，响应合并后一次性 notify */
static void handle_rx_text(char *text)
{
    resp_acc_t acc = { .len = 0 };
    cmd_sink_t sink = { resp_write, &acc };

    char *save = NULL;
    for (char *ln = strtok_r(text, "\n", &save); ln; ln = strtok_r(NULL, "\n", &save)) {
        cmd_exec_line(ln, &sink);
    }
    if (acc.len > 0) ble_tx_send(acc.buf, acc.len);
}

/* ===================== GATT 访问回调 ===================== */
static int nus_access(uint16_t conn_handle, uint16_t attr_handle,
                      struct ble_gatt_access_ctxt *ctxt, void *arg)
{
    (void)conn_handle; (void)arg;
    switch (ctxt->op) {
    case BLE_GATT_ACCESS_OP_WRITE_CHR:
        if (attr_handle == s_rx_val_handle) {
            char line[160];
            uint16_t out_len = 0;
            int rc = ble_hs_mbuf_to_flat(ctxt->om, line, sizeof(line) - 1, &out_len);
            if (rc == 0) {
                line[out_len] = '\0';
                handle_rx_text(line);
            }
            return 0;
        }
        return BLE_ATT_ERR_UNLIKELY;
    case BLE_GATT_ACCESS_OP_READ_CHR:
        return 0;   /* TX 特征被读时返回空 */
    default:
        return BLE_ATT_ERR_UNLIKELY;
    }
}

static const struct ble_gatt_svc_def s_gatt_svcs[] = {
    {
        .type = BLE_GATT_SVC_TYPE_PRIMARY,
        .uuid = &s_uuid_svc.u,
        .characteristics = (struct ble_gatt_chr_def[]) {
            {   /* RX：上位机写命令 */
                .uuid       = &s_uuid_rx.u,
                .access_cb  = nus_access,
                .flags      = BLE_GATT_CHR_F_WRITE | BLE_GATT_CHR_F_WRITE_NO_RSP,
                .val_handle = &s_rx_val_handle,
            },
            {   /* TX：小车 notify 遥测/回显 */
                .uuid       = &s_uuid_tx.u,
                .access_cb  = nus_access,
                .flags      = BLE_GATT_CHR_F_NOTIFY,
                .val_handle = &s_tx_val_handle,
            },
            { 0 }
        },
    },
    { 0 }
};

/* ===================== GAP 事件 ===================== */
static int gap_event(struct ble_gap_event *event, void *arg)
{
    (void)arg;
    switch (event->type) {
    case BLE_GAP_EVENT_CONNECT:
        if (event->connect.status == 0) {
            s_conn_handle = event->connect.conn_handle;
            ESP_LOGI(TAG, "上位机已连接 conn=%d", s_conn_handle);
        } else {
            ESP_LOGW(TAG, "连接失败 status=%d，恢复广告", event->connect.status);
            ble_advertise();
        }
        return 0;

    case BLE_GAP_EVENT_DISCONNECT:
        ESP_LOGI(TAG, "上位机断开 reason=%d，恢复广告", event->disconnect.reason);
        s_conn_handle   = BLE_HS_CONN_HANDLE_NONE;
        s_tx_subscribed = false;
        ble_advertise();
        return 0;

    case BLE_GAP_EVENT_ADV_COMPLETE:
        ble_advertise();
        return 0;

    case BLE_GAP_EVENT_SUBSCRIBE:
        /* 上位机订阅/退订 TX 通知 */
        if (event->subscribe.attr_handle == s_tx_val_handle) {
            s_tx_subscribed = event->subscribe.cur_notify;
            ESP_LOGI(TAG, "TX 订阅状态: %s", s_tx_subscribed ? "on" : "off");
        }
        return 0;

    case BLE_GAP_EVENT_MTU:
        ESP_LOGI(TAG, "MTU 更新: %d", event->mtu.value);
        return 0;

    default:
        return 0;
    }
}

/* ===================== 广告 ===================== */
static void ble_advertise(void)
{
    struct ble_gap_adv_params adv_params;
    struct ble_hs_adv_fields fields;
    int rc;

    memset(&fields, 0, sizeof(fields));
    fields.flags = BLE_HS_ADV_F_DISC_GEN | BLE_HS_ADV_F_BREDR_UNSUP;
    fields.tx_pwr_lvl_is_present = 1;
    fields.tx_pwr_lvl = BLE_HS_ADV_TX_PWR_LVL_AUTO;
    const char *name = ble_svc_gap_device_name();
    fields.name = (uint8_t *)name;
    fields.name_len = strlen(name);
    fields.name_is_complete = 1;

    rc = ble_gap_adv_set_fields(&fields);
    if (rc != 0) { ESP_LOGE(TAG, "adv_set_fields 失败 rc=%d", rc); return; }

    memset(&adv_params, 0, sizeof(adv_params));
    adv_params.conn_mode = BLE_GAP_CONN_MODE_UND;   /* 可连接、无定向 */
    adv_params.disc_mode = BLE_GAP_DISC_MODE_GEN;   /* 一般可发现 */
    rc = ble_gap_adv_start(s_own_addr_type, NULL, BLE_HS_FOREVER,
                           &adv_params, gap_event, NULL);
    if (rc != 0) { ESP_LOGE(TAG, "adv_start 失败 rc=%d", rc); return; }
    ESP_LOGI(TAG, "开始广告，设备名 \"%s\"", name);
}

/* ===================== NimBLE 生命周期回调 ===================== */
static void on_reset(int reason)
{
    ESP_LOGE(TAG, "NimBLE 复位 reason=%d", reason);
}

static void on_sync(void)
{
    int rc = ble_hs_util_ensure_addr(0);
    if (rc != 0) { ESP_LOGE(TAG, "ensure_addr 失败 rc=%d", rc); return; }
    rc = ble_hs_id_infer_auto(0, &s_own_addr_type);
    if (rc != 0) { ESP_LOGE(TAG, "infer_auto 失败 rc=%d", rc); return; }
    ble_advertise();
}

static void host_task(void *param)
{
    (void)param;
    ESP_LOGI(TAG, "NimBLE host 任务启动");
    nimble_port_run();                 /* 直到 nimble_port_stop() 才返回 */
    nimble_port_freertos_deinit();
}

/* ===================== 20Hz 遥测发送任务 ===================== */
static void tele_task(void *param)
{
    (void)param;
    char line[176];
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(TELE_PERIOD_MS));
        if (s_conn_handle == BLE_HS_CONN_HANDLE_NONE || !s_tx_subscribed) continue;
        if (!cmd_core_telemetry_enabled()) continue;    /* 遵从 log 0/1 开关 */
        int len = telemetry_format_line(line, sizeof(line));
        if (len > 0) ble_tx_send(line, (size_t)len);
    }
}

/* ===================== 对外入口 ===================== */
void ble_link_start(void)
{
    /* NVS：NimBLE 用它存 PHY 校准/配对信息。幂等，若他处已初始化则直接 OK */
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES || ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        ESP_ERROR_CHECK(nvs_flash_erase());
        ret = nvs_flash_init();
    }
    ESP_ERROR_CHECK(ret);

    ret = nimble_port_init();
    if (ret != ESP_OK) { ESP_LOGE(TAG, "nimble_port_init 失败 %d", ret); return; }

    ble_hs_cfg.reset_cb        = on_reset;
    ble_hs_cfg.sync_cb         = on_sync;
    ble_hs_cfg.store_status_cb = ble_store_util_status_rr;

    ble_svc_gap_init();
    ble_svc_gatt_init();

    int rc = ble_gatts_count_cfg(s_gatt_svcs);
    if (rc != 0) { ESP_LOGE(TAG, "gatts_count_cfg 失败 rc=%d", rc); return; }
    rc = ble_gatts_add_svcs(s_gatt_svcs);
    if (rc != 0) { ESP_LOGE(TAG, "gatts_add_svcs 失败 rc=%d", rc); return; }

    rc = ble_svc_gap_device_name_set(BLE_DEVICE_NAME);
    if (rc != 0) ESP_LOGW(TAG, "device_name_set 失败 rc=%d", rc);

    ble_store_config_init();

    nimble_port_freertos_init(host_task);   /* 起 NimBLE host 任务 */

    /* 遥测发送任务钉在 PRO CPU(0)，避开控制任务(APP CPU 1) */
    xTaskCreatePinnedToCore(tele_task, "ble_tele", 3072, NULL, 4, NULL, 0);

    ESP_LOGI(TAG, "BLE 链路已启动（NUS，名 \"%s\"，20Hz 遥测）", BLE_DEVICE_NAME);
}
