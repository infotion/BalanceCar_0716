/*
 * telemetry 实现 —— 见 telemetry.h
 *   用 portMUX 自旋锁保护读写：set 来自控制任务、get 来自 BLE 定时器任务，
 *   都是任务上下文，用 portENTER_CRITICAL 即可（非 ISR）。
 */
#include "telemetry.h"
#include <stdio.h>
#include <string.h>
#include <inttypes.h>
#include "freertos/FreeRTOS.h"

static portMUX_TYPE  s_mux  = portMUX_INITIALIZER_UNLOCKED;
static telemetry_t   s_snap;   // 最新快照

void telemetry_set(const telemetry_t *t)
{
    if (!t) return;
    portENTER_CRITICAL(&s_mux);
    s_snap = *t;
    portEXIT_CRITICAL(&s_mux);
}

void telemetry_get(telemetry_t *out)
{
    if (!out) return;
    portENTER_CRITICAL(&s_mux);
    *out = s_snap;
    portEXIT_CRITICAL(&s_mux);
}

int telemetry_format_line(char *buf, size_t n)
{
    telemetry_t t;
    telemetry_get(&t);

    /* 字段顺序务必与 protocol.py 一致：
     * T,t_ms,pitch,err,w,out,v,bias,spdL,spdR,st,kp,kd,ksp,ksi */
    int len = snprintf(buf, n,
        "T,%" PRIu32 ",%.2f,%.2f,%.1f,%d,%.1f,%.2f,%d,%d,%d,%.2f,%.3f,%.4f,%.5f\n",
        t.t_ms, t.pitch, t.err, t.w, t.out, t.v, t.bias,
        t.spd_l, t.spd_r, t.st, t.kp, t.kd, t.ksp, t.ksi);

    if (len < 0) return 0;
    if ((size_t)len >= n) len = (int)n - 1;   // 被截断时返回实际可用长度
    return len;
}
