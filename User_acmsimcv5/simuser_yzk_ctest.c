/*
 * YZK 悬浮电流环测试（模式 71）：测试信号发生 + 锁相幅相测量 + 阶跃波形抓取。
 * 只被 simuser_yzk.c 的 YZK_TestUpdateCommon / YZK_EndControlPeriod 调用；
 * 模式 7 不经过这里。说明见 README_YZK_CurrentTest.md。
 *
 * 不存波形，只给结果（看波形用 DAC 预设 17）。
 *
 * 时序约定（与 EPWM1ISR 一致）：第 k 个周期
 *   采样 i(k) -> Generate 给出 ref(k) -> 两轴 PI 输出 u(k) -> Analyze(ref(k), i(k), u(k))
 * i(k) 在 ref(k) 生效之前采样，所以测得的 H = I(k)/Ref(k) 是包含计算延时和
 * PWM 延时的真实离散闭环传函，阶跃指标的 y0 是阶跃前一拍的电流。
 */
#include "simuser_yzk_ctest.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define CT_PI     ((REAL)M_PI)
#define CT_2PI    ((REAL)(2.0 * M_PI))
#define CT_D2R    ((REAL)(M_PI / 180.0))
#define CT_R2D    ((REAL)(180.0 / M_PI))

/* ======================= 参数 ======================= */
int  yzk_ct_type          = YZK_CT_OFF;
REAL yzk_ct_amp_A         = 0.5;
REAL yzk_ct_offset_A      = 0.0;
REAL yzk_ct_psi_deg       = 0.0;
int  yzk_ct_rotate        = 0;
REAL yzk_ct_freq_hz       = 100.0;
REAL yzk_ct_step_period_s = 0.04;     /* 半周期 20 ms = 200 点，正好装满缓存 */
int  yzk_ct_inv_mask      = 3;
REAL yzk_ct_inv2_sign     = 1.0;
REAL yzk_ct_imax_A        = 3.0;
REAL yzk_ct_settle_cycles = 3.0;
REAL yzk_ct_settle_s      = 0.05;
REAL yzk_ct_meas_cycles   = 10.0;
REAL yzk_ct_meas_s        = 0.2;
REAL yzk_ct_sw_f_start_hz = 10.0;
REAL yzk_ct_sw_f_stop_hz  = 3000.0;
int  yzk_ct_sw_points     = 30;
int  yzk_ct_run           = 0;
int  yzk_ct_own_gains     = 0;
REAL yzk_ct_Kp            = 3.5;     /* = init_YZK_ALL default since 2026-11-27 */
REAL yzk_ct_Ki_CODE       = 0.25;

/* ======================= 结果 ======================= */
int  yzk_ct_status = YZK_CT_ST_IDLE;
REAL yzk_ct_f_now_hz = 0.0;
REAL yzk_ct_ref_now[2] = {0.0, 0.0};
long yzk_ct_res_cnt = 0;
REAL yzk_ct_res_f_hz = 0.0;
REAL yzk_ct_mag[2], yzk_ct_mag_db[2], yzk_ct_phase_deg[2], yzk_ct_cross[2];
long yzk_ct_res_sat[2], yzk_ct_res_samples;

int  yzk_ct_sw_idx = 0;
REAL yzk_ct_bw_hz[2], yzk_ct_peak_db[2], yzk_ct_peak_f_hz[2], yzk_ct_f90_hz[2];

long yzk_ct_step_cnt = 0;
REAL yzk_ct_step_delta[2], yzk_ct_step_y0[2], yzk_ct_step_yf[2];
REAL yzk_ct_rise_ms[2], yzk_ct_peak_ms[2], yzk_ct_overshoot_pct[2], yzk_ct_sserr_pct[2];

REAL yzk_ct_sw_f[YZK_CT_SW_MAX];
REAL yzk_ct_sw_db[2][YZK_CT_SW_MAX];
REAL yzk_ct_sw_ph[2][YZK_CT_SW_MAX];
REAL yzk_ct_sw_cross[2][YZK_CT_SW_MAX];
long yzk_ct_sw_sat[YZK_CT_SW_MAX];

/* ======================= 运行状态 ======================= */
typedef struct {
    /* 上次生效的参数（与之不同即重启） */
    int  type, rotate, mask, run, sw_points;
    REAL amp, offset, psi_deg, freq, step_T, sign2, imax;
    REAL settle_c, settle_s, meas_c, meas_s, sw_f0, sw_f1;
    int  latched;

    /* 发生器 */
    int  started;          /* 0: 下一个样本是第 0 点 */
    REAL f;                /* 当前频率 */
    REAL phi;              /* 0..2pi */
    REAL c, s;             /* cos/sin(phi)，本样本 */
    REAL cpsi, spsi;
    int  event;            /* 本样本是周期起点/阶跃上升沿/DC 设定变化 */
    int  valid;            /* 参数合法 */
    REAL ref[2];           /* 本样本的公共 αβ 指令（限幅后、未乘 mask/sign） */
    REAL g[2];             /* 逆变器 k 实际指令相对公共指令的增益（未加指令时取 1 测耦合） */

    /* 锁相 */
    int  state;            /* YZK_CT_ST_SETTLE / MEASURE */
    int  seen_first_event;
    long cyc, n_settle, n_meas, n_samp;
    long sat[2];
    REAL acc_r[4];         /* D(ref_a), D(ref_b) 的 Re/Im，D(x) = sum x e^{-j phi} */
    REAL acc_y[2][4];
    int  sw_done;

    /* 阶跃指标（在线计算，不存波形） */
    int  cap_on, cap_k, cap_n;
    REAL ref_in_prev;
    REAL cap_delta;        /* 公共指令沿 psi 的跳变量 */
    REAL cap_y0[2], cap_zp[2], cap_zmax[2], cap_zsum[2];
    REAL cap_t10[2], cap_t90[2];
    int  cap_kmax[2];
    long cap_zcnt;
} YZK_CT_Runtime;

static YZK_CT_Runtime ct;

/* ======================= 小工具 ======================= */
static REAL ct_maxr(REAL a, REAL b) { return a > b ? a : b; }

static long ct_ceil_cycles(REAL cycles, REAL seconds, REAL f)
{
    REAL n = ct_maxr(cycles, seconds * f);
    long k = (long)n;
    if ((REAL)k < n) k++;
    return k < 0 ? 0 : k;
}

static REAL ct_sweep_freq(int i)
{
    int n = yzk_ct_sw_points;
    if (n < 2) return yzk_ct_sw_f_start_hz;
    return yzk_ct_sw_f_start_hz *
           (REAL)exp(log(yzk_ct_sw_f_stop_hz / yzk_ct_sw_f_start_hz) * (REAL)i / (REAL)(n - 1));
}

/* 复数小工具：x = (re, im) */
static void ct_cdiv(REAL ar, REAL ai, REAL br, REAL bi, REAL *qr, REAL *qi)
{
    REAL d = br * br + bi * bi;
    if (d <= 0.0) { *qr = 0.0; *qi = 0.0; return; }
    *qr = (ar * br + ai * bi) / d;
    *qi = (ai * br - ar * bi) / d;
}

/* 把 D(α), D(β) 合成为“主分量”和“交叉分量”。
 * rotate == 0 : 主 = 沿 psi 投影，交叉 = 垂直 psi 投影
 * rotate == +1: 主 = 正序 (Dα + jDβ)/2，交叉 = 负序
 * rotate == -1: 主 = 负序 (Dα - jDβ)/2，交叉 = 正序 */
static void ct_project(const REAL d[4], REAL *mr, REAL *mi, REAL *xr, REAL *xi)
{
    REAL ar = d[0], ai = d[1], br = d[2], bi = d[3];
    if (ct.rotate == 0) {
        *mr =  ar * ct.cpsi + br * ct.spsi;   *mi =  ai * ct.cpsi + bi * ct.spsi;
        *xr = -ar * ct.spsi + br * ct.cpsi;   *xi = -ai * ct.spsi + bi * ct.cpsi;
    } else {
        /* j*Dβ = (-bi, br) */
        REAL pr = 0.5 * (ar - bi), pi_ = 0.5 * (ai + br);   /* 正序 */
        REAL nr = 0.5 * (ar + bi), ni  = 0.5 * (ai - br);   /* 负序 */
        if (ct.rotate > 0) { *mr = pr; *mi = pi_; *xr = nr; *xi = ni; }
        else               { *mr = nr; *mi = ni;  *xr = pr; *xi = pi_; }
    }
}

/* ======================= 参数锁存 / 重启 ======================= */
static int ct_config_changed(void)
{
    if (!ct.latched ||
        ct.type != yzk_ct_type || ct.rotate != yzk_ct_rotate || ct.mask != yzk_ct_inv_mask ||
        ct.run != yzk_ct_run || ct.sw_points != yzk_ct_sw_points ||
        ct.amp != yzk_ct_amp_A || ct.offset != yzk_ct_offset_A || ct.psi_deg != yzk_ct_psi_deg ||
        ct.freq != yzk_ct_freq_hz || ct.step_T != yzk_ct_step_period_s ||
        ct.sign2 != yzk_ct_inv2_sign || ct.imax != yzk_ct_imax_A ||
        ct.settle_c != yzk_ct_settle_cycles || ct.settle_s != yzk_ct_settle_s ||
        ct.meas_c != yzk_ct_meas_cycles || ct.meas_s != yzk_ct_meas_s ||
        ct.sw_f0 != yzk_ct_sw_f_start_hz || ct.sw_f1 != yzk_ct_sw_f_stop_hz) {
        ct.type = yzk_ct_type;           ct.rotate = yzk_ct_rotate;   ct.mask = yzk_ct_inv_mask;
        ct.run = yzk_ct_run;             ct.sw_points = yzk_ct_sw_points;
        ct.amp = yzk_ct_amp_A;           ct.offset = yzk_ct_offset_A; ct.psi_deg = yzk_ct_psi_deg;
        ct.freq = yzk_ct_freq_hz;        ct.step_T = yzk_ct_step_period_s;
        ct.sign2 = yzk_ct_inv2_sign;     ct.imax = yzk_ct_imax_A;
        ct.settle_c = yzk_ct_settle_cycles; ct.settle_s = yzk_ct_settle_s;
        ct.meas_c = yzk_ct_meas_cycles;  ct.meas_s = yzk_ct_meas_s;
        ct.sw_f0 = yzk_ct_sw_f_start_hz; ct.sw_f1 = yzk_ct_sw_f_stop_hz;
        ct.latched = 1;
        return 1;
    }
    return 0;
}

static void ct_lockin_begin_settle(void)
{
    ct.state = YZK_CT_ST_SETTLE;
    ct.cyc = 0;
    ct.seen_first_event = 0;
    ct.n_settle = ct_ceil_cycles(ct.settle_c, ct.settle_s, ct.f);
    ct.n_meas   = ct_ceil_cycles(ct.meas_c, ct.meas_s, ct.f);
    if (ct.n_meas < 1) ct.n_meas = 1;
}

static void ct_lockin_begin_measure(void)
{
    ct.state = YZK_CT_ST_MEASURE;
    ct.cyc = 0;
    ct.n_samp = 0;
    ct.sat[0] = ct.sat[1] = 0;
    memset(ct.acc_r, 0, sizeof(ct.acc_r));
    memset(ct.acc_y, 0, sizeof(ct.acc_y));
}

static void ct_restart(REAL Ts)
{
    int k;
    REAL psi = ct.psi_deg * CT_D2R;
    ct.cpsi = (REAL)cos(psi);
    ct.spsi = (REAL)sin(psi);
    ct.started = 0;
    ct.phi = 0.0;
    ct.event = 0;
    ct.cap_on = 0;
    ct.sw_done = 0;
    ct.valid = 1;

    switch (ct.type) {
    case YZK_CT_SINE:
        ct.f = ct.freq;
        if (!(ct.f > 0.0) || ct.f > 0.4 / Ts) ct.valid = 0;
        break;
    case YZK_CT_STEP:
        if (!(ct.step_T >= 8.0 * Ts)) { ct.valid = 0; ct.f = 0.0; }
        else ct.f = 1.0 / ct.step_T;
        break;
    case YZK_CT_SWEEP:
        if (ct.sw_points < 1 || ct.sw_points > YZK_CT_SW_MAX ||
            !(ct.sw_f0 > 0.0) || !(ct.sw_f1 > 0.0) ||
            (ct.sw_points > 1 && !(ct.sw_f1 > ct.sw_f0)) ||
            ct.sw_f0 > 0.4 / Ts || ct.sw_f1 > 0.4 / Ts) {
            ct.valid = 0;
            ct.f = 0.0;
            break;
        }
        yzk_ct_sw_idx = 0;
        for (k = 0; k < YZK_CT_SW_MAX; ++k) {
            yzk_ct_sw_f[k] = 0.0;
            yzk_ct_sw_db[0][k] = yzk_ct_sw_db[1][k] = 0.0;
            yzk_ct_sw_ph[0][k] = yzk_ct_sw_ph[1][k] = 0.0;
            yzk_ct_sw_cross[0][k] = yzk_ct_sw_cross[1][k] = 0.0;
            yzk_ct_sw_sat[k] = 0;
        }
        for (k = 0; k < 2; ++k) {
            yzk_ct_bw_hz[k] = 0.0;      /* 0 = 扫频范围内没找到 */
            yzk_ct_f90_hz[k] = 0.0;
            yzk_ct_peak_db[k] = -200.0;
            yzk_ct_peak_f_hz[k] = 0.0;
        }
        ct.f = ct_sweep_freq(0);
        break;
    default:
        ct.f = 0.0;
        break;
    }
    if (ct.type == YZK_CT_SINE || ct.type == YZK_CT_SWEEP) ct_lockin_begin_settle();
}

void YZK_CT_ResetRuntime(void)
{
    /* PWM 关断重新初始化时调用：清运行状态，下次进入模式 71 从头开始。
     * 参数和已有结果保留（便于关 PWM 后读数）。 */
    memset(&ct, 0, sizeof(ct));
}

/* ======================= 发生器 ======================= */
void YZK_CT_Generate(REAL Ts, REAL ref1[2], REAL ref2[2])
{
    REAL ra = 0.0, rb = 0.0, mag;

    if (ct_config_changed()) ct_restart(Ts);
    ct.event = 0;

    if (!ct.valid) {
        yzk_ct_status = YZK_CT_ST_BAD_PARAM;
    } else switch (ct.type) {
    case YZK_CT_DC:
        if (!ct.started) { ct.started = 1; ct.event = 1; }
        ra = ct.amp * ct.cpsi;
        rb = ct.amp * ct.spsi;
        yzk_ct_status = YZK_CT_ST_DC;
        break;

    case YZK_CT_SINE:
    case YZK_CT_SWEEP:
    case YZK_CT_STEP:
        if (ct.type == YZK_CT_SWEEP && ct.sw_done) {
            yzk_ct_status = YZK_CT_ST_SWEEP_DONE;
            break;
        }
        if (!ct.started) {
            ct.started = 1;
            ct.phi = 0.0;
            ct.event = 1;
        } else {
            ct.phi += CT_2PI * ct.f * Ts;
            if (ct.phi >= CT_2PI) {
                ct.phi -= CT_2PI;
                if (ct.phi >= CT_2PI) ct.phi = 0.0;   /* 频率被改得极高时的保护 */
                ct.event = 1;
            }
        }
        ct.c = (REAL)cos(ct.phi);
        ct.s = (REAL)sin(ct.phi);
        if (ct.type == YZK_CT_STEP) {
            REAL r = ct.offset + ((ct.phi < CT_PI) ? ct.amp : 0.0);
            ra = r * ct.cpsi;
            rb = r * ct.spsi;
            yzk_ct_status = YZK_CT_ST_STEP;
        } else {
            if (ct.rotate == 0) {
                REAL r = ct.offset + ct.amp * ct.s;
                ra = r * ct.cpsi;
                rb = r * ct.spsi;
            } else {
                REAL d = (ct.rotate > 0) ? 1.0 : -1.0;
                ra = ct.amp * ct.c     + ct.offset * ct.cpsi;
                rb = ct.amp * d * ct.s + ct.offset * ct.spsi;
            }
            yzk_ct_status = ct.state;
        }
        break;

    default:
        yzk_ct_status = YZK_CT_ST_IDLE;
        break;
    }

    /* 指令矢量限幅 */
    mag = (REAL)sqrt(ra * ra + rb * rb);
    if (ct.imax > 0.0 && mag > ct.imax) {
        REAL k = ct.imax / mag;
        ra *= k;
        rb *= k;
    }
    ct.ref[0] = ra;
    ct.ref[1] = rb;
    yzk_ct_ref_now[0] = ra;
    yzk_ct_ref_now[1] = rb;
    yzk_ct_f_now_hz = ct.f;

    ct.g[0] = 1.0;
    ct.g[1] = (ct.mask & 2) ? ct.sign2 : 1.0;
    ref1[0] = (ct.mask & 1) ? ra : 0.0;
    ref1[1] = (ct.mask & 1) ? rb : 0.0;
    ref2[0] = (ct.mask & 2) ? ct.sign2 * ra : 0.0;
    ref2[1] = (ct.mask & 2) ? ct.sign2 * rb : 0.0;
}

/* ======================= 分析：锁相结果 ======================= */
static void ct_lockin_publish(void)
{
    REAL rmr, rmi, rxr, rxi, rabs;
    int k;

    ct_project(ct.acc_r, &rmr, &rmi, &rxr, &rxi);
    rabs = (REAL)sqrt(rmr * rmr + rmi * rmi);
    if (!(rabs > 1e-6 * (REAL)(ct.n_samp > 0 ? ct.n_samp : 1))) return;  /* 幅值为 0 */

    for (k = 0; k < 2; ++k) {
        REAL ymr, ymi, yxr, yxi, hr, hi;
        ct_project(ct.acc_y[k], &ymr, &ymi, &yxr, &yxi);
        ct_cdiv(ymr, ymi, rmr * ct.g[k], rmi * ct.g[k], &hr, &hi);
        yzk_ct_mag[k] = (REAL)sqrt(hr * hr + hi * hi);
        yzk_ct_mag_db[k] = (yzk_ct_mag[k] > 1e-6) ? 20.0 * (REAL)log10(yzk_ct_mag[k]) : -120.0;
        yzk_ct_phase_deg[k] = (REAL)atan2(hi, hr) * CT_R2D;
        yzk_ct_cross[k] = (REAL)sqrt(yxr * yxr + yxi * yxi) / rabs;
        yzk_ct_res_sat[k] = ct.sat[k];
    }
    yzk_ct_res_samples = ct.n_samp;
    yzk_ct_res_f_hz = ct.f;
    yzk_ct_res_cnt++;

    if (ct.type == YZK_CT_SWEEP) {
        int i = yzk_ct_sw_idx;
        yzk_ct_sw_f[i] = ct.f;
        yzk_ct_sw_sat[i] = ct.sat[0] + ct.sat[1];
        for (k = 0; k < 2; ++k) {
            REAL ph = yzk_ct_phase_deg[k];
            if (i > 0) {   /* 相位展开，便于看是否越过 -180 */
                REAL prev = yzk_ct_sw_ph[k][i - 1];
                while (ph - prev >  180.0) ph -= 360.0;
                while (ph - prev < -180.0) ph += 360.0;
            }
            yzk_ct_sw_db[k][i] = yzk_ct_mag_db[k];
            yzk_ct_sw_ph[k][i] = ph;
            yzk_ct_sw_cross[k][i] = yzk_ct_cross[k];
            if (yzk_ct_mag_db[k] > yzk_ct_peak_db[k]) {
                yzk_ct_peak_db[k] = yzk_ct_mag_db[k];
                yzk_ct_peak_f_hz[k] = ct.f;
            }
            if (i > 0) {
                REAL f0 = yzk_ct_sw_f[i - 1], f1 = ct.f;
                REAL d0 = yzk_ct_sw_db[k][i - 1], d1 = yzk_ct_sw_db[k][i];
                REAL p0 = yzk_ct_sw_ph[k][i - 1], p1 = ph;
                if (yzk_ct_bw_hz[k] <= 0.0 && d0 >= -3.0 && d1 < -3.0 && d1 != d0) {
                    REAL t = (-3.0 - d0) / (d1 - d0);
                    yzk_ct_bw_hz[k] = f0 * (REAL)pow(f1 / f0, t);
                }
                if (yzk_ct_f90_hz[k] <= 0.0 && p0 >= -90.0 && p1 < -90.0 && p1 != p0) {
                    REAL t = (-90.0 - p0) / (p1 - p0);
                    yzk_ct_f90_hz[k] = f0 * (REAL)pow(f1 / f0, t);
                }
            }
        }
    }
}

/* ======================= 分析：阶跃指标 ======================= */
static void ct_step_metrics(REAL Ts, REAL r_in, const REAL y_in[2])
{
    int k;
    if (!ct.cap_on && ct.event) {
        ct.cap_on = 1;
        ct.cap_k = 0;
        ct.cap_n = YZK_CT_STEP_N;
        if (ct.type == YZK_CT_STEP) {
            long half = (long)(0.5 * ct.step_T / Ts);
            if (half < ct.cap_n) ct.cap_n = (int)half;
        }
        if (ct.cap_n < 8) ct.cap_n = 8;
        ct.cap_delta = r_in - ct.ref_in_prev;
        ct.cap_zcnt = 0;
        for (k = 0; k < 2; ++k) {
            ct.cap_y0[k] = y_in[k];
            ct.cap_zp[k] = 0.0;
            ct.cap_zmax[k] = 0.0;
            ct.cap_kmax[k] = 0;
            ct.cap_zsum[k] = 0.0;
            ct.cap_t10[k] = -1.0;
            ct.cap_t90[k] = -1.0;
        }
    }
    if (!ct.cap_on) return;

    /* 阶跃指标（在线，归一化 z = (y - y0) / 指令跳变量） */
    if (fabs(ct.cap_delta) >= 0.02) {
        for (k = 0; k < 2; ++k) {
            REAL d = ct.g[k] * ct.cap_delta;
            REAL z = (y_in[k] - ct.cap_y0[k]) / d;
            if (ct.cap_k > 0) {
                REAL zp = ct.cap_zp[k];
                if (ct.cap_t10[k] < 0.0 && z >= 0.1 && z != zp)
                    ct.cap_t10[k] = ((REAL)(ct.cap_k - 1) + (0.1 - zp) / (z - zp)) * Ts;
                if (ct.cap_t90[k] < 0.0 && z >= 0.9 && z != zp)
                    ct.cap_t90[k] = ((REAL)(ct.cap_k - 1) + (0.9 - zp) / (z - zp)) * Ts;
            }
            if (z > ct.cap_zmax[k]) { ct.cap_zmax[k] = z; ct.cap_kmax[k] = ct.cap_k; }
            if (ct.cap_k >= (3 * ct.cap_n) / 4) ct.cap_zsum[k] += z;
            ct.cap_zp[k] = z;
        }
        if (ct.cap_k >= (3 * ct.cap_n) / 4) ct.cap_zcnt++;
    }

    ct.cap_k++;
    if (ct.cap_k >= ct.cap_n) {
        ct.cap_on = 0;
        if (fabs(ct.cap_delta) >= 0.02 && ct.cap_zcnt > 0) {
            yzk_ct_step_cnt++;
            for (k = 0; k < 2; ++k) {
                REAL zf = ct.cap_zsum[k] / (REAL)ct.cap_zcnt;
                REAL d = ct.g[k] * ct.cap_delta;
                yzk_ct_step_delta[k] = d;
                yzk_ct_step_y0[k] = ct.cap_y0[k];
                yzk_ct_step_yf[k] = ct.cap_y0[k] + zf * d;
                yzk_ct_rise_ms[k] = (ct.cap_t10[k] >= 0.0 && ct.cap_t90[k] >= 0.0)
                                    ? 1000.0 * (ct.cap_t90[k] - ct.cap_t10[k]) : -1.0;
                yzk_ct_peak_ms[k] = 1000.0 * (REAL)ct.cap_kmax[k] * Ts;
                yzk_ct_overshoot_pct[k] = (zf > 0.05) ? 100.0 * (ct.cap_zmax[k] - zf) / zf : -1.0;
                yzk_ct_sserr_pct[k] = 100.0 * (1.0 - zf);
            }
        }
    }
}

/* ======================= 分析入口 ======================= */
void YZK_CT_Analyze(REAL Ts, const REAL i1[2], const REAL i2[2],
                    const REAL u1[2], const REAL u2[2], int sat1, int sat2)
{
    REAL r_in, y_in[2];
    int k;
    (void)u1; (void)u2;   /* 电压只用于饱和判断（sat1/sat2 已由调用者算好） */

    if (!ct.latched || !ct.valid || ct.type == YZK_CT_OFF) return;

    /* 阶跃指标：只在 DC / 阶跃时算，沿 psi 投影 */
    if (ct.type == YZK_CT_STEP || ct.type == YZK_CT_DC) {
        r_in    = ct.ref[0] * ct.cpsi + ct.ref[1] * ct.spsi;
        y_in[0] = i1[0] * ct.cpsi + i1[1] * ct.spsi;
        y_in[1] = i2[0] * ct.cpsi + i2[1] * ct.spsi;
        ct_step_metrics(Ts, r_in, y_in);
        ct.ref_in_prev = r_in;
        return;
    }

    if (ct.type != YZK_CT_SINE && ct.type != YZK_CT_SWEEP) return;
    if (ct.sw_done) return;

    if (ct.event) {
        if (ct.seen_first_event) ct.cyc++;
        else ct.seen_first_event = 1;

        if (ct.state == YZK_CT_ST_SETTLE) {
            if (ct.cyc >= ct.n_settle) ct_lockin_begin_measure();
        } else if (ct.cyc >= ct.n_meas) {
            ct_lockin_publish();               /* 本样本不计入：窗正好是整数周期 */
            if (ct.type == YZK_CT_SWEEP) {
                yzk_ct_sw_idx++;
                if (yzk_ct_sw_idx >= ct.sw_points) {
                    ct.sw_done = 1;
                    return;
                }
                ct.f = ct_sweep_freq(yzk_ct_sw_idx);
                ct_lockin_begin_settle();
                ct.seen_first_event = 1;       /* 本样本就是新频率稳定段的起点 */
            } else {
                ct_lockin_begin_measure();     /* 定频：连续刷新 */
            }
        }
    }

    if (ct.state == YZK_CT_ST_MEASURE) {
        REAL c = ct.c, s = ct.s;
        ct.acc_r[0] += ct.ref[0] * c;  ct.acc_r[1] -= ct.ref[0] * s;
        ct.acc_r[2] += ct.ref[1] * c;  ct.acc_r[3] -= ct.ref[1] * s;
        for (k = 0; k < 2; ++k) {
            const REAL *y = (k == 0) ? i1 : i2;
            ct.acc_y[k][0] += y[0] * c;  ct.acc_y[k][1] -= y[0] * s;
            ct.acc_y[k][2] += y[1] * c;  ct.acc_y[k][3] -= y[1] * s;
        }
        if (sat1) ct.sat[0]++;
        if (sat2) ct.sat[1]++;
        ct.n_samp++;
    }
}
