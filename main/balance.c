    /*
 * 直立环（PD）实现
 *   output = Kp·(pitch − angle_zero) + Kd·pitch_rate
 *     · Kp 项：倾角越偏离中值，回复力越大（比例）
 *     · Kd 项：倾倒得越快，反向制动越强（微分/阻尼），抑制来回抖动
 *   另含：输出限幅、跌倒保护（倒了就停机）、电机死区补偿。
 */
#include "balance.h"
#include <math.h>
#include "motor.h"

/* ===================== 直立环默认参数 =====================
 * ⚠ 下列 Kp/Kd 只是占位起点，务必按《平衡车开发指南》的步骤自行整定：
 *   ① 固定小车、Kd=0，逐步加大 Kp 到小车开始“低头抬头”高频抖动；
 *   ② 保持该 Kp，逐步加大 Kd 直到抖动消失、能被扶着短暂站立；
 *   ③ 再微调 Kp 使回复更有力。angle_zero 用实测中值填写。
 * 具体数值随车重、电机、电压差异极大，别指望默认值能直接站起来。
 * ========================================================= */
#define DEF_KP           48.0f      // 比例：2026-07-14 实测整定值（Kd 顶到 buzz 天花板后，靠 Kp 换刚度/抗扰）
#define DEF_KD            2.6f       // 微分：2026-07-14 实测整定值（略低于 buzz 天花板 ~3.2 留余量）
#define DEF_ANGLE_ZERO    -2.5f       // 机械中值：静止竖直时读 pitch 填这里
#define DEF_ANGLE_LIMIT  30.0f       // 偏离中值超过 30° 判定已倒 → 停机
#define DEF_OUT_LIMIT   MOTOR_MAX_SPEED
#define DEF_DEADZONE_L    0          // 左轮死区补偿起点（用 drive 命令实测后回填）
#define DEF_DEADZONE_R    0          // 右轮死区补偿起点（左右可不同）
#define DEF_KSP           -0.95f        // 速度环比例：起步 0（先关，直立稳了再逐步加）
#define DEF_KSI           -0.009f        // 速度环积分：起步 0
#define DEF_SPEED_TARGET   0.0f        // 速度环目标速度：0=原地驻停（巡航时用 spd 命令设非0）
#define DEF_KYAW_P         1.0f        // 转向环比例默认1.0（turn 直接当差速量；接摄像头再按像素→差速调）
#define DEF_KYAW_D         -0.5f        // 转向环阻尼起步0（先关，直行跑偏时再逐步加，止跑偏核心项）
#define DEF_TURN_TARGET    0.0f        // 转向设定：0=直行
#define DEF_LINE_EN        false       // 摄像头循迹：默认关（安全；bring-up 确认无误后 line 1 开）
#define DEF_KLINE_P        1.1f        // 循迹比例起点：deviation(±127)×1.0→差速(限幅±300)，方向反了设负
#define DEF_KLINE_D        0.0f        // 循迹微分(slope前馈)：默认关，直线跑通再逐步加

/* 速度环内部常量 */
#define SPEED_LPF          0.25f      // 速度测量一阶低通(0~1)，越大越跟手但越噪
/* 积分限幅不再用脱离量纲的固定值，改为随 Ksi 走的 BIAS_LIMIT/|Ksi|(见 speed_pi)，
 * 保证 |Ksi·积分| ≤ 偏置限幅；配合条件抗缠绕，从根上避免积分饱和缠绕 */
#define BIAS_LIMIT         8.0f       // 速度环目标角度偏置限幅(°)，防速度环把车带倒
#define SPEED_LOOP_DIV     2          // 速度环降频：每2个控制拍算一次；@200Hz环即 100Hz/10ms，与直立内环拉开时间尺度
#define TURN_LIMIT       300          // 转向差速限幅(±)：防转向抢走太多电机量程、压过直立

static balance_config_t s_cfg;
static bool             s_fallen = false;
static float            s_last_pitch = 0.0f;   // 最近一次传入的 pitch，供串口 zero 抓取
static float            s_speed_integral = 0.0f;   // 速度环积分累计
static float            s_speed_filt     = 0.0f;   // 速度测量低通后的值
static float            s_angle_target   = 0.0f;   // 速度环输出的目标角度偏置(调试)
static float            s_speed_accum    = 0.0f;   // 速度环降频：窗口内每拍速度增量的累加
static int              s_speed_div_cnt  = 0;      // 速度环降频：控制拍计数器

void balance_init(void)
{
    s_cfg.kp          = DEF_KP;
    s_cfg.kd          = DEF_KD;
    s_cfg.angle_zero  = DEF_ANGLE_ZERO;
    s_cfg.angle_limit = DEF_ANGLE_LIMIT;
    s_cfg.out_limit   = DEF_OUT_LIMIT;
    s_cfg.deadzone_l  = DEF_DEADZONE_L;
    s_cfg.deadzone_r  = DEF_DEADZONE_R;
    s_cfg.ksp         = DEF_KSP;
    s_cfg.ksi         = DEF_KSI;
    s_cfg.speed_target = DEF_SPEED_TARGET;
    s_cfg.kyaw_p      = DEF_KYAW_P;
    s_cfg.kyaw_d      = DEF_KYAW_D;
    s_cfg.turn_target = DEF_TURN_TARGET;
    s_cfg.line_en     = DEF_LINE_EN;
    s_cfg.kline_p     = DEF_KLINE_P;
    s_cfg.kline_d     = DEF_KLINE_D;
    s_fallen          = false;
    balance_reset();
}

balance_config_t *balance_config(void)
{
    return &s_cfg;
}

bool balance_is_fallen(void)
{
    return s_fallen;
}

float balance_last_pitch(void)
{
    return s_last_pitch;
}

/* 直立环内核（PD）：以 eff_zero 为有效中值。跌倒判定用【原始】倾角，与速度环偏置无关 */
static int upright_pd_inner(float pitch, float pitch_rate, float eff_zero)
{
    s_last_pitch = pitch;                 // 缓存最新倾角（供串口 zero 抓机械中值）

    /* 跌倒保护：偏太多说明已经倒了/被拿起，立即停机并清速度积分，避免趴着累积 */
    if (fabsf(pitch - s_cfg.angle_zero) > s_cfg.angle_limit) {
        s_fallen = true;
        s_speed_integral = 0.0f;
        return 0;
    }
    s_fallen = false;

    /* PD 核心：比例回复 + 微分阻尼 */
    float err = pitch - eff_zero;
    float output = s_cfg.kp * err + s_cfg.kd * pitch_rate;

    /* 输出限幅到电机量程 */
    if (output >  s_cfg.out_limit) output =  (float)s_cfg.out_limit;
    if (output < -s_cfg.out_limit) output = -(float)s_cfg.out_limit;

    return (int)output;
}

int balance_upright_pd(float pitch, float pitch_rate)
{
    return upright_pd_inner(pitch, pitch_rate, s_cfg.angle_zero);  // 纯直立环
}

/* 速度环（PI）：目标速度 0（原地驻停），输出一个目标角度偏置。
 * 关键：带【条件积分抗缠绕(clamping)】——积分只在"不会把已饱和的输出推得更饱和"时才累加，
 *      并把积分限到 |Ksi·积分| ≤ 偏置限幅。否则积分会在饱和区疯涨、事后要反向卸好几秒，
 *      这正是"一引入 Ksi、车就被顶成慢速大摆动(极限环)/失衡"的根因。*/
static float speed_pi(float speed)
{
    s_speed_filt += SPEED_LPF * (speed - s_speed_filt);   // 一阶低通抑制编码器量化噪声
    float speed_err = s_cfg.speed_target - s_speed_filt;  // 目标速度可设(spd 命令)，0=原地驻停

    /* 先用当前积分算一版输出，用来判断是否已顶到 ±偏置限幅 */
    float target = s_cfg.ksp * speed_err + s_cfg.ksi * s_speed_integral;

    if (s_cfg.ksi != 0.0f) {
        /* 本次积分会把输出往哪个方向推 = sign(Ksi·speed_err)。
         * 若输出已顶在某侧限幅、且还要往这侧更深推 → 冻结积分；只放行往回退出饱和的方向。*/
        float push = s_cfg.ksi * speed_err;
        bool blocked = (target >=  BIAS_LIMIT && push > 0.0f) ||
                       (target <= -BIAS_LIMIT && push < 0.0f);
        if (!blocked) {
            s_speed_integral += speed_err;
            /* 积分限幅随 Ksi 走：保证 |Ksi·积分| ≤ 偏置限幅，与编码器计数尺度无关 */
            float i_max = BIAS_LIMIT / fabsf(s_cfg.ksi);
            if (s_speed_integral >  i_max) s_speed_integral =  i_max;
            if (s_speed_integral < -i_max) s_speed_integral = -i_max;
            target = s_cfg.ksp * speed_err + s_cfg.ksi * s_speed_integral;  // 用更新后的积分刷新
        }
    } else {
        s_speed_integral = 0.0f;                          // Ksi=0：不积分并清零，避免残留
    }

    /* 输出限幅到 ±偏置限幅，防速度环把车带过 */
    if (target >  BIAS_LIMIT) target =  BIAS_LIMIT;
    if (target < -BIAS_LIMIT) target = -BIAS_LIMIT;
    return target;
}

int balance_compute(float pitch, float pitch_rate, float speed)
{
        /* 速度环降频：每拍(100Hz)把速度增量累加，凑满 SPEED_LOOP_DIV 拍才用【窗口平均速度】
     * 更新一次目标偏置，中间各拍沿用上一次 bias。目的：让速度外环(20Hz)比直立内环(100Hz)
     * 慢、拉开时间尺度，避免速度环的比例/积分把直立环带成往复振荡。用平均而非求和，是为了
     * 让 speed 的量纲与降频前一致，原先整定的 Ksp 基本还能沿用。*/
    s_speed_accum += speed;
    if (++s_speed_div_cnt >= SPEED_LOOP_DIV) {
        s_angle_target  = speed_pi(s_speed_accum / (float)SPEED_LOOP_DIV);
        s_speed_accum   = 0.0f;
        s_speed_div_cnt = 0;
    }
    /* 串级：速度环输出叠加到中值。前进(v>0)→目标偏置使有效中值抬高→车微后仰→减速回来 */
    float eff_zero = s_cfg.angle_zero - s_angle_target;
    return upright_pd_inner(pitch, pitch_rate, eff_zero);
}

float balance_angle_target(void)
{
    return s_angle_target;
}

/* 转向环：turn = Kyaw_p·turn_target − Kyaw_d·yaw_rate，输出左右差速量。
 *   · Kyaw_d·yaw_rate：偏航角速度阻尼——车一旦因两轮扭矩不对称开始偏航，就反向差速纠正，
 *     这才是"任何速度下都能走直"的正解（比找某个恰好走直的 spd 靠谱得多）。
 *   · turn_target：转向设定，手动 turn 命令给；日后摄像头把线偏移转成它即可循迹。
 * 差速在 balance_apply 里反对称叠加(左+turn/右−turn)，平均量不变→与前进/直立解耦。*/
int balance_steer(float yaw_rate)
{
    float turn = s_cfg.kyaw_p * s_cfg.turn_target - s_cfg.kyaw_d * yaw_rate;
    if (turn >  TURN_LIMIT) turn =  TURN_LIMIT;
    if (turn < -TURN_LIMIT) turn = -TURN_LIMIT;
    return (int)turn;
}

void balance_reset(void)
{
    s_speed_integral = 0.0f;
    s_speed_filt     = 0.0f;
    s_angle_target   = 0.0f;
    s_speed_accum    = 0.0f;
    s_speed_div_cnt  = 0;
}

/* 死区补偿：小占空比时电机因静摩擦不转，给非零输出补一个偏置推过死区 */
static int apply_deadzone(int v, int dz)
{
    if (v > 0) return v + dz;
    if (v < 0) return v - dz;
    return 0;
}

void balance_apply(int output, int turn)
{
    /* 转向差速反对称叠加：左 +turn、右 −turn。turn 是"纯差速"、不带方向符号，
     * 故物理转向方向与两轮 DIR 无关、恒定；若方向不对把 Kyaw_d/turn 取反即可。 */
    int l = BALANCE_MOTOR_L_DIR * output + turn;
    int r = BALANCE_MOTOR_R_DIR * output - turn;

    if (s_cfg.deadzone_l > 0) l = apply_deadzone(l, s_cfg.deadzone_l);
    if (s_cfg.deadzone_r > 0) r = apply_deadzone(r, s_cfg.deadzone_r);

    /* motor_set_speed 内部会把超出 ±MOTOR_MAX_SPEED 的值自动限幅 */
    motor_set_speed(MOTOR_LEFT,  l);
    motor_set_speed(MOTOR_RIGHT, r);
}
