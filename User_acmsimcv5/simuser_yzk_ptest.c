/*
 * YZK 悬浮位置环在线扫频（模式 72）。接口和变量说明见 simuser_yzk_ptest.h，
 * 使用步骤见 README_YZK_PosLoopSweep.md。
 *
 * 时序（一个控制周期 k）：
 *   位移 x(k) -> 位置环算出 u_c(k) -> YZK_PT_Inject 给出 d(k) -> iF(k) = u_c(k) + d(k)
 * x(k) 在 iF(k) 生效之前采样，所以测得的 P、L 包含真实的计算延时。
 * 每个频点的周期取整数个采样点（f 实际 = 1/(Nc*Ts)），相位由整数计数生成，
 * 锁相窗是整周期，直流（重力前馈、静态位移）完全抵消。
 */
#include "simuser_yzk_ptest.h"
#include <math.h>
#include <string.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif
#define PT_2PI  ((REAL)(2.0 * M_PI))
#define PT_R2D  ((REAL)(180.0 / M_PI))

/* 结果数组放 RAMGS13（链接段 YZK_PTBUF），.ebss 已经快满 */
#ifdef __TI_COMPILER_VERSION__
#pragma DATA_SECTION(yzk_pt_f,     "YZK_PTBUF")
#pragma DATA_SECTION(yzk_pt_amp,   "YZK_PTBUF")
#pragma DATA_SECTION(yzk_pt_P_db,  "YZK_PTBUF")
#pragma DATA_SECTION(yzk_pt_P_deg, "YZK_PTBUF")
#pragma DATA_SECTION(yzk_pt_L_db,  "YZK_PTBUF")
#pragma DATA_SECTION(yzk_pt_L_deg, "YZK_PTBUF")
#pragma DATA_SECTION(yzk_pt_S_db,  "YZK_PTBUF")
#pragma DATA_SECTION(yzk_pt_x_um,  "YZK_PTBUF")
#pragma DATA_SECTION(yzk_pt_sat,   "YZK_PTBUF")
#pragma DATA_SECTION(yzk_pt_raw,   "YZK_PTBUF")
#endif

/* ======================= 参数 ======================= */
int  yzk_pt_run            = 0;
int  yzk_pt_axis           = 0;
REAL yzk_pt_f_start_hz     = 2.0;
REAL yzk_pt_f_stop_hz      = 300.0;
int  yzk_pt_points         = 20;
REAL yzk_pt_amp_A          = 0.15;
REAL yzk_pt_amp_corner_hz  = 30.0;
REAL yzk_pt_amp_max_A      = 0.8;
REAL yzk_pt_settle_cycles  = 3.0;
REAL yzk_pt_settle_s       = 0.3;
REAL yzk_pt_meas_cycles    = 5.0;
REAL yzk_pt_meas_s         = 1.0;
REAL yzk_pt_abort_mm       = 0.06;

/* ======================= 结果 ======================= */
int  yzk_pt_status = YZK_PT_ST_IDLE;
int  yzk_pt_idx = 0;
REAL yzk_pt_f_now_hz = 0.0, yzk_pt_amp_now_A = 0.0, yzk_pt_d_now_A = 0.0;
REAL yzk_pt_f[2][YZK_PT_N];
REAL yzk_pt_amp[2][YZK_PT_N];
REAL yzk_pt_P_db[2][YZK_PT_N], yzk_pt_P_deg[2][YZK_PT_N];
REAL yzk_pt_L_db[2][YZK_PT_N], yzk_pt_L_deg[2][YZK_PT_N];
REAL yzk_pt_S_db[2][YZK_PT_N];
REAL yzk_pt_x_um[2][YZK_PT_N];
long yzk_pt_sat[2][YZK_PT_N];
REAL yzk_pt_raw[2][YZK_PT_RAW_CH][YZK_PT_N];
REAL yzk_pt_fc_hz[2], yzk_pt_pm_deg[2], yzk_pt_Smax_db[2], yzk_pt_Smax_hz[2];

/* ======================= 运行状态 ======================= */
#define PT_NCH 5   /* 锁相通道: d, x0, x1, u0, u1 */

typedef struct {
    int  run_seen, run_prev;     /* 第一次只锁存 yzk_pt_run，不启动 */
    int  active, measuring, inj_called;
    /* 启动时锁存的参数 */
    int  axis, points;
    REAL f0, f1, amp, corner, amp_max, settle_c, settle_s, meas_c, meas_s, abort_mm;
    /* 当前频点 */
    REAL f, a;
    long Nc, n, cyc, n_settle, n_meas, n_samp, sat;
    REAL base[PT_NCH];
    REAL acc[PT_NCH][2];         /* sum v*e^{-j phi} 的 Re/Im */
} YZK_PT_Runtime;

static YZK_PT_Runtime pt;

/* ======================= 小工具 ======================= */
static REAL pt_maxr(REAL a, REAL b) { return a > b ? a : b; }

static long pt_ceil(REAL v)
{
    long k = (long)v;
    if ((REAL)k < v) k++;
    return k < 1 ? 1 : k;
}

static REAL pt_wrap180(REAL d)
{
    while (d > 180.0)   d -= 360.0;
    while (d <= -180.0) d += 360.0;
    return d;
}

static void pt_cdiv(REAL ar, REAL ai, REAL br, REAL bi, REAL *qr, REAL *qi)
{
    REAL m = br * br + bi * bi;
    if (!(m > 0.0)) { *qr = 0.0; *qi = 0.0; return; }
    *qr = (ar * br + ai * bi) / m;
    *qi = (ai * br - ar * bi) / m;
}

static REAL pt_db(REAL re, REAL im)
{
    REAL m = (REAL)sqrt(re * re + im * im);
    return 20.0 * (REAL)log10(m > 1e-12 ? m : 1e-12);
}

static REAL pt_deg(REAL re, REAL im) { return (REAL)atan2(im, re) * PT_R2D; }

static void pt_begin_point(REAL Ts, int i)
{
    REAL f = pt.f0, Nc;
    if (pt.points > 1)
        f = pt.f0 * (REAL)exp(log(pt.f1 / pt.f0) * (REAL)i / (REAL)(pt.points - 1));
    Nc = 1.0 / (f * Ts);
    pt.Nc = (long)(Nc + 0.5);
    if (pt.Nc < 4) pt.Nc = 4;
    pt.f = 1.0 / ((REAL)pt.Nc * Ts);
    pt.a = pt.amp;
    if (pt.corner > 0.0 && pt.f > pt.corner) pt.a = pt.amp * pt.f / pt.corner;
    if (pt.a > pt.amp_max) pt.a = pt.amp_max;
    pt.n = 0;
    pt.cyc = 0;
    pt.measuring = 0;
    pt.n_settle = pt_ceil(pt_maxr(pt.settle_c, pt.settle_s * pt.f));
    pt.n_meas   = pt_ceil(pt_maxr(pt.meas_c,   pt.meas_s   * pt.f));
    yzk_pt_idx = i;
    yzk_pt_f_now_hz = pt.f;
    yzk_pt_amp_now_A = pt.a;
    yzk_pt_status = YZK_PT_ST_SETTLE;
}

static void pt_finish_point(void)
{
    int j = pt.axis, i = yzk_pt_idx, c;
    REAL dr = pt.acc[0][0], di = pt.acc[0][1];
    REAL q[4][2];          /* x0, x1, u0, u1 相对 d */
    REAL ir, ii, pr, pi_, lr, li, xr, xi;

    for (c = 0; c < 4; ++c) pt_cdiv(pt.acc[c + 1][0], pt.acc[c + 1][1], dr, di, &q[c][0], &q[c][1]);
    yzk_pt_raw[j][YZK_PT_RAW_X0_RE][i] = q[0][0];  yzk_pt_raw[j][YZK_PT_RAW_X0_IM][i] = q[0][1];
    yzk_pt_raw[j][YZK_PT_RAW_X1_RE][i] = q[1][0];  yzk_pt_raw[j][YZK_PT_RAW_X1_IM][i] = q[1][1];
    yzk_pt_raw[j][YZK_PT_RAW_U0_RE][i] = q[2][0];  yzk_pt_raw[j][YZK_PT_RAW_U0_IM][i] = q[2][1];
    yzk_pt_raw[j][YZK_PT_RAW_U1_RE][i] = q[3][0];  yzk_pt_raw[j][YZK_PT_RAW_U1_IM][i] = q[3][1];

    /* 注入轴：i = u_c + d  ->  I/D = U/D + 1 */
    xr = q[j][0];      xi = q[j][1];
    ir = q[2 + j][0] + 1.0;
    ii = q[2 + j][1];
    pt_cdiv(xr, xi, ir, ii, &pr, &pi_);
    pt_cdiv(-q[2 + j][0], -q[2 + j][1], ir, ii, &lr, &li);

    yzk_pt_f[j][i]     = pt.f;
    yzk_pt_amp[j][i]   = pt.a;
    yzk_pt_P_db[j][i]  = pt_db(pr, pi_);
    yzk_pt_P_deg[j][i] = pt_deg(pr, pi_);
    yzk_pt_L_db[j][i]  = pt_db(lr, li);
    yzk_pt_L_deg[j][i] = pt_deg(lr, li);
    yzk_pt_S_db[j][i]  = pt_db(ir, ii);
    {
        REAL ax = pt.acc[1 + j][0], ay = pt.acc[1 + j][1];
        REAL n = (pt.n_samp > 0) ? (REAL)pt.n_samp : 1.0;
        yzk_pt_x_um[j][i] = 2.0 * (REAL)sqrt(ax * ax + ay * ay) / n * 1000.0;
    }
    yzk_pt_sat[j][i] = pt.sat;
}

static void pt_summary(int j, int n)
{
    int i;
    yzk_pt_fc_hz[j] = 0.0;
    yzk_pt_pm_deg[j] = 0.0;
    yzk_pt_Smax_db[j] = -200.0;
    yzk_pt_Smax_hz[j] = 0.0;
    for (i = 0; i < n; ++i) {
        if (yzk_pt_S_db[j][i] > yzk_pt_Smax_db[j]) {
            yzk_pt_Smax_db[j] = yzk_pt_S_db[j][i];
            yzk_pt_Smax_hz[j] = yzk_pt_f[j][i];
        }
    }
    /* 最高频的 |L| 1 穿越：从高频往低频找第一个 (>=0 dB, <0 dB) 相邻对 */
    for (i = n - 1; i >= 1; --i) {
        REAL a = yzk_pt_L_db[j][i - 1], b = yzk_pt_L_db[j][i];
        if (a >= 0.0 && b < 0.0) {
            REAL t = (0.0 - a) / (b - a);
            REAL fa = yzk_pt_f[j][i - 1], fb = yzk_pt_f[j][i];
            REAL pa = yzk_pt_L_deg[j][i - 1];
            REAL ph = pa + t * pt_wrap180(yzk_pt_L_deg[j][i] - pa);
            yzk_pt_fc_hz[j] = fa * (REAL)exp(t * log(fb / fa));
            yzk_pt_pm_deg[j] = pt_wrap180(ph + 180.0);
            break;
        }
    }
}

static int pt_params_ok(REAL Ts)
{
    if (pt.axis != 0 && pt.axis != 1) return 0;
    if (pt.points < 1 || pt.points > YZK_PT_N) return 0;
    if (!(pt.f0 > 0.0) || pt.f0 > 0.25 / Ts) return 0;
    if (pt.points > 1 && (!(pt.f1 > pt.f0) || pt.f1 > 0.25 / Ts)) return 0;
    if (!(pt.amp > 0.0) || !(pt.amp_max >= pt.amp) || pt.amp_max > 3.0) return 0;
    if (!(pt.abort_mm > 0.0)) return 0;
    if (!(pt.meas_c >= 1.0 || pt.meas_s > 0.0)) return 0;
    return 1;
}

static void pt_stop(int status)
{
    pt.active = 0;
    pt.measuring = 0;
    yzk_pt_d_now_A = 0.0;
    yzk_pt_status = status;
}

/* ======================= 接口 ======================= */
void YZK_PT_ResetRuntime(void)
{
    /* PWM 关断重新初始化：停止注入。yzk_pt_run 当前值重新作为基准（不会自己启动）；
     * 参数和已有结果保留，关 PWM 后照样能读。 */
    memset(&pt, 0, sizeof(pt));
    yzk_pt_d_now_A = 0.0;
    if (yzk_pt_status == YZK_PT_ST_SETTLE || yzk_pt_status == YZK_PT_ST_MEASURE)
        yzk_pt_status = YZK_PT_ST_NOT_LEVITATED;
}

void YZK_PT_Inject(REAL Ts, int pos_state, const REAL x[2], const REAL err[2],
                   const REAL uc[2], REAL imax, REAL d[2])
{
    REAL phi, c, s, v[PT_NCH];
    int k;

    d[0] = d[1] = 0.0;
    pt.inj_called = 1;
    if (!pt.active || pos_state != 2) { yzk_pt_d_now_A = 0.0; return; }

    if (!(fabs(err[0]) <= pt.abort_mm) || !(fabs(err[1]) <= pt.abort_mm)) {
        pt_stop(YZK_PT_ST_ABORT_ERR);      /* 也挡住 NaN */
        return;
    }

    phi = PT_2PI * (REAL)pt.n / (REAL)pt.Nc;
    c = (REAL)cos(phi);
    s = (REAL)sin(phi);
    d[pt.axis] = pt.a * s;
    yzk_pt_d_now_A = d[pt.axis];

    if (pt.measuring) {
        v[0] = d[pt.axis];
        v[1] = x[0];  v[2] = x[1];
        v[3] = uc[0]; v[4] = uc[1];
        if (pt.n_samp == 0) {
            for (k = 0; k < PT_NCH; ++k) pt.base[k] = v[k];
        }
        for (k = 0; k < PT_NCH; ++k) {
            REAL w = v[k] - pt.base[k];   /* 去掉大直流（如 Y 的 4.4 A）再累加，减小舍入 */
            pt.acc[k][0] += w * c;
            pt.acc[k][1] -= w * s;
        }
        {
            REAL ix = uc[0] + d[0], iy = uc[1] + d[1];
            if (imax > 0.0 && ix * ix + iy * iy > imax * imax) pt.sat++;
        }
        pt.n_samp++;
    }

    /* 推进相位；整周期边界上换状态/换频点（此时 sin = 0，注入连续） */
    if (++pt.n >= pt.Nc) {
        pt.n = 0;
        pt.cyc++;
        if (!pt.measuring) {
            if (pt.cyc >= pt.n_settle) {
                pt.measuring = 1;
                pt.cyc = 0;
                pt.n_samp = 0;
                pt.sat = 0;
                memset(pt.acc, 0, sizeof(pt.acc));
                yzk_pt_status = YZK_PT_ST_MEASURE;
            }
        } else if (pt.cyc >= pt.n_meas) {
            pt_finish_point();
            if (yzk_pt_idx + 1 < pt.points) {
                pt_begin_point(Ts, yzk_pt_idx + 1);
            } else {
                pt_summary(pt.axis, pt.points);
                yzk_pt_idx = pt.points;
                pt_stop(YZK_PT_ST_DONE);
            }
        }
    }
}

void YZK_PT_Supervise(REAL Ts, int pos_state, int mismatch)
{
    int injected = pt.inj_called;
    pt.inj_called = 0;

    if (!pt.run_seen) {                 /* 上电/初始化后第一次：只锁存 */
        pt.run_seen = 1;
        pt.run_prev = yzk_pt_run;
        return;
    }

    if (yzk_pt_run != pt.run_prev) {    /* 触发 */
        int i, c;
        pt.run_prev = yzk_pt_run;
        pt.active = 0;
        pt.axis = yzk_pt_axis;          pt.points = yzk_pt_points;
        pt.f0 = yzk_pt_f_start_hz;      pt.f1 = yzk_pt_f_stop_hz;
        pt.amp = yzk_pt_amp_A;          pt.corner = yzk_pt_amp_corner_hz;
        pt.amp_max = yzk_pt_amp_max_A;
        pt.settle_c = yzk_pt_settle_cycles; pt.settle_s = yzk_pt_settle_s;
        pt.meas_c = yzk_pt_meas_cycles;     pt.meas_s = yzk_pt_meas_s;
        pt.abort_mm = yzk_pt_abort_mm;
        if (mismatch)                         { pt_stop(YZK_PT_ST_MODE_MISMATCH); return; }
        if (!pt_params_ok(Ts)) { pt_stop(YZK_PT_ST_BAD_PARAM); return; }
        if (pos_state != 2)                   { pt_stop(YZK_PT_ST_NOT_LEVITATED); return; }
        for (i = 0; i < YZK_PT_N; ++i) {
            int j = pt.axis;
            yzk_pt_f[j][i] = yzk_pt_amp[j][i] = 0.0;
            yzk_pt_P_db[j][i] = yzk_pt_P_deg[j][i] = 0.0;
            yzk_pt_L_db[j][i] = yzk_pt_L_deg[j][i] = 0.0;
            yzk_pt_S_db[j][i] = yzk_pt_x_um[j][i] = 0.0;
            yzk_pt_sat[j][i] = 0;
            for (c = 0; c < YZK_PT_RAW_CH; ++c) yzk_pt_raw[j][c][i] = 0.0;
        }
        yzk_pt_fc_hz[pt.axis] = yzk_pt_pm_deg[pt.axis] = 0.0;
        yzk_pt_Smax_db[pt.axis] = yzk_pt_Smax_hz[pt.axis] = 0.0;
        pt.active = 1;
        pt_begin_point(Ts, 0);
        return;
    }

    if (pt.active) {
        if (mismatch)                        pt_stop(YZK_PT_ST_MODE_MISMATCH);
        else if (!injected || pos_state != 2) pt_stop(YZK_PT_ST_NOT_LEVITATED);
    }
}
