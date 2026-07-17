/*
 * cmd_core 实现 —— 见 cmd_core.h 说明
 *   命令实现都写成 int fn(int argc, char **argv, const cmd_sink_t *sink)，
 *   既能被 UART(esp_console) 的薄包装调用，也能被 BLE 的 cmd_exec_line 调用。
 */
#include "cmd_core.h"
#include <stdlib.h>
#include <stdio.h>
#include <string.h>
#include <stdarg.h>
#include "esp_console.h"
#include "esp_log.h"
#include "balance.h"
#include "camera.h"

static const char *TAG = "cmd";

/* ===== 运行时共享状态（UART / BLE 两条通道共用同一份）===== */
static volatile bool s_telemetry     = true;   // 周期姿态打印，默认开
static volatile bool s_manual        = false;  // 手动驱动模式，默认关
static volatile int  s_manual_val    = 0;      // 手动模式两轮输出
static volatile bool s_motors_enabled = true;  // 软急停：false=强制停机

bool cmd_core_telemetry_enabled(void) { return s_telemetry; }
bool cmd_core_manual_active(void)     { return s_manual; }
int  cmd_core_manual_value(void)      { return s_manual_val; }
bool cmd_core_motors_enabled(void)    { return s_motors_enabled; }

/* ===== sink 输出小助手：格式化到栈缓冲再交给 sink->write ===== */
static void sink_printf(const cmd_sink_t *sink, const char *fmt, ...)
{
    if (!sink || !sink->write) return;
    char buf[192];
    va_list ap;
    va_start(ap, fmt);
    vsnprintf(buf, sizeof(buf), fmt, ap);
    va_end(ap);
    sink->write(buf, sink->ctx);
}

static void print_config(const cmd_sink_t *sink)
{
    balance_config_t *c = balance_config();
    sink_printf(sink,
        "  Kp=%.2f Kd=%.3f | Ksp=%.4f Ksi=%.4f spd=%.2f | zero=%.2f dzL=%d dzR=%d lim=%d | tele=%s en=%s\n",
        c->kp, c->kd, c->ksp, c->ksi, c->speed_target, c->angle_zero,
        c->deadzone_l, c->deadzone_r, c->out_limit,
        s_telemetry ? "on" : "off", s_motors_enabled ? "on" : "off");
    sink_printf(sink, "  转向: Kyaw_p=%.3f Kyaw_d=%.3f turn=%.2f\n",
        c->kyaw_p, c->kyaw_d, c->turn_target);
    sink_printf(sink, "  循迹: line=%s Kline_p=%.3f Kline_d=%.3f\n",
        c->line_en ? "on" : "off", c->kline_p, c->kline_d);
}

/* ===================== 各命令实现 ===================== */

static int cc_kp(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: kp <值>  例如 kp 20\n"); return 1; }
    balance_config()->kp = atof(argv[1]);
    sink_printf(sink, "Kp = %.2f\n", balance_config()->kp);
    return 0;
}

static int cc_kd(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: kd <值>  例如 kd 1.2\n"); return 1; }
    balance_config()->kd = atof(argv[1]);
    sink_printf(sink, "Kd = %.3f\n", balance_config()->kd);
    return 0;
}

static int cc_ksp(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: ksp <值>  速度环比例\n"); return 1; }
    balance_config()->ksp = atof(argv[1]);
    sink_printf(sink, "Ksp = %.4f\n", balance_config()->ksp);
    return 0;
}

static int cc_ksi(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: ksi <值>  速度环积分\n"); return 1; }
    balance_config()->ksi = atof(argv[1]);
    sink_printf(sink, "Ksi = %.4f\n", balance_config()->ksi);
    return 0;
}

static int cc_spd(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: spd <值>  目标巡航速度(合成编码器单位, +前进/−后退/0驻停)\n"); return 1; }
    balance_config()->speed_target = atof(argv[1]);
    sink_printf(sink, "speed_target = %.2f\n", balance_config()->speed_target);
    return 0;
}

static int cc_turn(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: turn <值>  转向设定(0=直行, ±=左右差速)\n"); return 1; }
    balance_config()->turn_target = atof(argv[1]);
    sink_printf(sink, "turn_target = %.2f\n", balance_config()->turn_target);
    return 0;
}

static int cc_yawp(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: yawp <值>  转向环比例(turn 设定的增益)\n"); return 1; }
    balance_config()->kyaw_p = atof(argv[1]);
    sink_printf(sink, "Kyaw_p = %.3f\n", balance_config()->kyaw_p);
    return 0;
}

static int cc_yawd(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: yawd <值>  转向环偏航角速度阻尼(止跑偏核心)\n"); return 1; }
    balance_config()->kyaw_d = atof(argv[1]);
    sink_printf(sink, "Kyaw_d = %.3f\n", balance_config()->kyaw_d);
    return 0;
}

/* ===== 摄像头循迹 ===== */
static int cc_cam(int argc, char **argv, const cmd_sink_t *sink)
{
    (void)argc; (void)argv;
    camera_track_t t;
    esp_err_t ret = camera_read(&t);
    sink_printf(sink, "循迹: dev=%d slope=%d aux=%u 读取=%s\n",
        t.deviation, t.slope, t.aux,
        (ret == 0) ? "OK" : "失败(查5V/GND/SDA17/SCL18/共地/循迹固件)");
    return 0;
}

static int cc_camlog(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: camlog 0|1  关/开循迹数据周期打印(bring-up看偏差符号)\n"); return 1; }
    camera_set_log(atoi(argv[1]) != 0);
    sink_printf(sink, "camlog = %s\n", camera_get_log() ? "on" : "off");
    return 0;
}

static int cc_line(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: line 0|1  关/开摄像头循迹(开=偏差自动接管转向)\n"); return 1; }
    bool on = (atoi(argv[1]) != 0);
    balance_config()->line_en = on;
    if (!on) balance_config()->turn_target = 0.0f;   // 关循迹时回正，转向交还手动 turn
    sink_printf(sink, "循迹 line = %s%s\n", on ? "on" : "off",
        on ? " —— 偏差接管转向，务必先架空/低速试，方向反了用 linp 设负" : "");
    return 0;
}

static int cc_linp(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: linp <值>  循迹比例(deviation→转向; 方向反了设负)\n"); return 1; }
    balance_config()->kline_p = atof(argv[1]);
    sink_printf(sink, "Kline_p = %.3f\n", balance_config()->kline_p);
    return 0;
}

static int cc_lind(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: lind <值>  循迹微分(slope前馈, 默认0)\n"); return 1; }
    balance_config()->kline_d = atof(argv[1]);
    sink_printf(sink, "Kline_d = %.3f\n", balance_config()->kline_d);
    return 0;
}

static int cc_rst(int argc, char **argv, const cmd_sink_t *sink)
{
    (void)argc; (void)argv;
    balance_reset();
    sink_printf(sink, "速度环积分/滤波已清零\n");
    return 0;
}

static int cc_zero(int argc, char **argv, const cmd_sink_t *sink)
{
    balance_config_t *c = balance_config();
    if (argc < 2) {
        c->angle_zero = balance_last_pitch();   // 不带参：把当前倾角设为机械中值
        sink_printf(sink, "已把当前倾角设为机械中值: zero = %.2f\n", c->angle_zero);
    } else {
        c->angle_zero = atof(argv[1]);
        sink_printf(sink, "zero = %.2f\n", c->angle_zero);
    }
    return 0;
}

static int cc_dz(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: dz <整数>  同时设左右轮死区补偿\n"); return 1; }
    int v = atoi(argv[1]);
    balance_config()->deadzone_l = v;
    balance_config()->deadzone_r = v;
    sink_printf(sink, "deadzone: L=%d R=%d\n", v, v);
    return 0;
}

static int cc_dzl(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: dzl <整数>  仅设左轮死区补偿\n"); return 1; }
    balance_config()->deadzone_l = atoi(argv[1]);
    sink_printf(sink, "deadzone L = %d\n", balance_config()->deadzone_l);
    return 0;
}

static int cc_dzr(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: dzr <整数>  仅设右轮死区补偿\n"); return 1; }
    balance_config()->deadzone_r = atoi(argv[1]);
    sink_printf(sink, "deadzone R = %d\n", balance_config()->deadzone_r);
    return 0;
}

static int cc_lim(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: lim <整数>  输出限幅(±)\n"); return 1; }
    balance_config()->out_limit = atoi(argv[1]);
    sink_printf(sink, "out_limit = %d\n", balance_config()->out_limit);
    return 0;
}

static int cc_log(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: log 0|1  关/开周期姿态打印\n"); return 1; }
    s_telemetry = (atoi(argv[1]) != 0);
    sink_printf(sink, "telemetry = %s\n", s_telemetry ? "on" : "off");
    return 0;
}

static int cc_drive(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: drive <值>  手动给两轮输出(暂停平衡环)，测死区用\n"); return 1; }
    s_manual_val = atoi(argv[1]);
    s_manual = true;
    sink_printf(sink, "手动模式: 两轮输出=%d（平衡环已暂停，敲 bal 恢复）\n", s_manual_val);
    return 0;
}

static int cc_bal(int argc, char **argv, const cmd_sink_t *sink)
{
    (void)argc; (void)argv;
    s_manual = false;
    s_manual_val = 0;
    sink_printf(sink, "已恢复平衡环\n");
    return 0;
}

/* ===== 安全相关：软急停 ===== */
static int cc_stop(int argc, char **argv, const cmd_sink_t *sink)
{
    (void)argc; (void)argv;
    s_motors_enabled = false;   // 控制循环下拍即两轮给 0
    s_manual = false;
    s_manual_val = 0;
    balance_reset();
    sink_printf(sink, "!! 已急停：电机失能。敲 en 1 恢复\n");
    return 0;
}

static int cc_en(int argc, char **argv, const cmd_sink_t *sink)
{
    if (argc < 2) { sink_printf(sink, "用法: en 0|1  失能/使能电机(软急停)\n"); return 1; }
    s_motors_enabled = (atoi(argv[1]) != 0);
    if (s_motors_enabled) balance_reset();
    sink_printf(sink, "motors = %s\n", s_motors_enabled ? "enabled" : "DISABLED");
    return 0;
}

static int cc_show(int argc, char **argv, const cmd_sink_t *sink)
{
    (void)argc; (void)argv;
    print_config(sink);
    return 0;
}

/* 前置声明：help 要遍历命令表 */
static int cc_help(int argc, char **argv, const cmd_sink_t *sink);

/* ===================== 命令表 ===================== */
typedef int (*cmd_fn_t)(int argc, char **argv, const cmd_sink_t *sink);
typedef struct {
    const char *name;
    const char *help;
    cmd_fn_t    fn;
} cmd_entry_t;

static const cmd_entry_t s_cmds[] = {
    { "kp",    "设置直立环 Kp:  kp <值>",                 cc_kp   },
    { "kd",    "设置直立环 Kd:  kd <值>",                 cc_kd   },
    { "ksp",   "速度环比例:  ksp <值>",                    cc_ksp  },
    { "ksi",   "速度环积分:  ksi <值>",                    cc_ksi  },
    { "spd",   "目标巡航速度:  spd <值>(+前/−后/0驻停)",    cc_spd  },
    { "turn",  "转向设定:  turn <值>(0直行/±左右)",         cc_turn },
    { "yawp",  "转向环比例:  yawp <值>",                    cc_yawp },
    { "yawd",  "转向环偏航阻尼(止跑偏):  yawd <值>",         cc_yawd },
    { "cam",   "读一次循迹数据(dev/slope):  cam",           cc_cam   },
    { "camlog","关/开循迹数据周期打印:  camlog 0|1",         cc_camlog},
    { "line",  "关/开摄像头循迹:  line 0|1",                 cc_line  },
    { "linp",  "循迹比例(方向反了设负):  linp <值>",          cc_linp  },
    { "lind",  "循迹微分(slope前馈):  lind <值>",            cc_lind  },
    { "rst",   "清零速度环积分/滤波",                       cc_rst  },
    { "zero",  "机械中值: 不带参=抓当前倾角, zero <值>=直接设", cc_zero },
    { "dz",    "左右轮死区补偿(同时):  dz <整数>",          cc_dz   },
    { "dzl",   "仅左轮死区补偿:  dzl <整数>",               cc_dzl  },
    { "dzr",   "仅右轮死区补偿:  dzr <整数>",               cc_dzr  },
    { "lim",   "输出限幅(±):  lim <整数>",                 cc_lim  },
    { "drive", "手动给两轮输出(暂停平衡环)测死区:  drive <值>", cc_drive },
    { "bal",   "退出手动、恢复平衡环",                      cc_bal  },
    { "stop",  "急停: 立即失能电机(软急停)",                cc_stop },
    { "en",    "失能/使能电机:  en 0|1",                    cc_en   },
    { "log",   "关/开周期姿态打印:  log 0|1",              cc_log  },
    { "show",  "打印当前全部参数",                         cc_show },
    { "help",  "列出全部命令",                             cc_help },
};
#define CMD_COUNT (sizeof(s_cmds) / sizeof(s_cmds[0]))

static int cc_help(int argc, char **argv, const cmd_sink_t *sink)
{
    (void)argc; (void)argv;
    sink_printf(sink, "命令列表:\n");
    for (size_t i = 0; i < CMD_COUNT; i++) {
        sink_printf(sink, "  %-6s %s\n", s_cmds[i].name, s_cmds[i].help);
    }
    return 0;
}

/* 按 argv[0] 在命令表里派发 */
static void dispatch(int argc, char **argv, const cmd_sink_t *sink)
{
    for (size_t i = 0; i < CMD_COUNT; i++) {
        if (strcmp(argv[0], s_cmds[i].name) == 0) {
            s_cmds[i].fn(argc, argv, sink);
            return;
        }
    }
    sink_printf(sink, "未知命令: %s（敲 help 看命令）\n", argv[0]);
}

/* ===================== BLE 等传输：执行一整行 ===================== */
void cmd_exec_line(const char *line, const cmd_sink_t *sink)
{
    if (!line) return;
    char buf[128];
    strlcpy(buf, line, sizeof(buf));

    /* 极简分词：按空白/制表/回车换行切分 */
    char *argv[8];
    int argc = 0;
    char *saveptr = NULL;
    for (char *tok = strtok_r(buf, " \t\r\n", &saveptr);
         tok && argc < (int)(sizeof(argv) / sizeof(argv[0]));
         tok = strtok_r(NULL, " \t\r\n", &saveptr)) {
        argv[argc++] = tok;
    }
    if (argc == 0) return;   // 空行忽略
    dispatch(argc, argv, sink);
}

/* ===================== UART(esp_console) 前端 ===================== */
/* esp_console 回调签名是 int(int,char**)，这里用一个通用回调：
 * argv[0] 就是命令名，直接派发到命令表，响应走 stdout。 */
static void stdout_write(const char *s, void *ctx)
{
    (void)ctx;
    fputs(s, stdout);
}
static const cmd_sink_t STDOUT_SINK = { stdout_write, NULL };

static int uart_generic(int argc, char **argv)
{
    if (argc >= 1) dispatch(argc, argv, &STDOUT_SINK);
    return 0;
}

void cmd_core_register_console(void)
{
    /* 把命令表里每一条都注册到 esp_console，func 统一用 uart_generic。
     * 不调用 esp_console_register_help_command()，改用我们自己的 help（两通道一致）。*/
    for (size_t i = 0; i < CMD_COUNT; i++) {
        const esp_console_cmd_t cmd = {
            .command = s_cmds[i].name,
            .help    = s_cmds[i].help,
            .hint    = NULL,
            .func    = uart_generic,
        };
        ESP_ERROR_CHECK(esp_console_cmd_register(&cmd));
    }
    ESP_LOGI(TAG, "命令核已注册到 UART（%u 条），敲 help 看命令", (unsigned)CMD_COUNT);
}
