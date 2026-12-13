#ifndef SIMUSER_YZK_CTEST_H
#define SIMUSER_YZK_CTEST_H
/*
 * YZK 悬浮电流环测试信号 + 在线分析（模式 71 专用，模式 7 不调用）。
 * 本模块只依赖 typedef.h / math.h，可在主机上单独编译测试（tests/test_yzk_ctest.py）。
 *
 * 所有控制量都是“改值生效、不自动清零”：
 *   - 改任何参数 -> 自动从头开始（重新稳定、重新测量/扫频）；
 *   - yzk_ct_run 改成任意别的值 -> 同样参数重跑一遍；
 * 说明见 README_YZK_CurrentTest.md。
 */
#include "typedef.h"

#define YZK_CT_STEP_N  200   /* 阶跃指标窗口最长点数（另受半个方波周期限制），间隔 CL_TS */
#define YZK_CT_SW_MAX  40    /* 扫频最多点数 */

/* yzk_ct_type */
#define YZK_CT_OFF    0      /* 电流指令 0，电流环照常闭环 */
#define YZK_CT_DC     1      /* 固定矢量：amp 沿 psi 方向（力方向测试） */
#define YZK_CT_SINE   2      /* 定频正弦 + 锁相测幅相（连续刷新） */
#define YZK_CT_STEP   3      /* 方波阶跃：offset -> offset+amp，自动算上升时间/超调 */
#define YZK_CT_SWEEP  4      /* 自动步进正弦扫频，结果存表 + 求 -3 dB 带宽 */

/* yzk_ct_status */
#define YZK_CT_ST_MODE_MISMATCH  (-1)  /* debug_1/debug_2.mode_select 不一致（双逆变器运行时） */
#define YZK_CT_ST_BAD_PARAM      (-2)  /* 频率/周期/扫频参数不合法，指令输出 0 */
#define YZK_CT_ST_IDLE           0
#define YZK_CT_ST_DC             1
#define YZK_CT_ST_SETTLE         2
#define YZK_CT_ST_MEASURE        3
#define YZK_CT_ST_SWEEP_DONE     4
#define YZK_CT_ST_STEP           5

/* ---------- 参数（CCS 里改） ---------- */
extern int  yzk_ct_type;
extern REAL yzk_ct_amp_A;          /* 幅值 A（DC/正弦/阶跃高度） */
extern REAL yzk_ct_offset_A;       /* 偏置 A，沿 psi */
extern REAL yzk_ct_psi_deg;        /* 方向，静止 αβ（转矩绕组 αβ）坐标，度 */
extern int  yzk_ct_rotate;         /* 正弦/扫频: 0 沿 psi 直线; +1 正序旋转; -1 负序旋转 */
extern REAL yzk_ct_freq_hz;        /* 正弦频率 */
extern REAL yzk_ct_step_period_s;  /* 方波周期（前半高、后半低） */
extern int  yzk_ct_inv_mask;       /* 1: 只给逆变器1, 2: 只给逆变器2, 3: 两套 */
extern REAL yzk_ct_inv2_sign;      /* 逆变器2 指令 = sign * 逆变器1 指令（模式 7 现为 +1） */
extern REAL yzk_ct_imax_A;         /* 指令矢量幅值限幅 */
extern REAL yzk_ct_settle_cycles, yzk_ct_settle_s;  /* 测量前稳定：取两者较长 */
extern REAL yzk_ct_meas_cycles,   yzk_ct_meas_s;    /* 测量窗：取两者较长，整周期 */
extern REAL yzk_ct_sw_f_start_hz, yzk_ct_sw_f_stop_hz;
extern int  yzk_ct_sw_points;
extern int  yzk_ct_run;
extern int  yzk_ct_own_gains;      /* 1: 每周期把下面 PI 参数写进 YZK_CTRL.pids（两套） */
extern REAL yzk_ct_Kp, yzk_ct_Ki_CODE;

/* ---------- 结果（只读） ---------- */
extern int  yzk_ct_status;
extern REAL yzk_ct_f_now_hz;
extern REAL yzk_ct_ref_now[2];
extern long yzk_ct_res_cnt;
extern REAL yzk_ct_res_f_hz;
extern REAL yzk_ct_mag[2], yzk_ct_mag_db[2], yzk_ct_phase_deg[2], yzk_ct_cross[2];
extern long yzk_ct_res_sat[2], yzk_ct_res_samples;

extern int  yzk_ct_sw_idx;
extern REAL yzk_ct_bw_hz[2], yzk_ct_peak_db[2], yzk_ct_peak_f_hz[2], yzk_ct_f90_hz[2];
extern REAL yzk_ct_sw_f[YZK_CT_SW_MAX];
extern REAL yzk_ct_sw_db[2][YZK_CT_SW_MAX];
extern REAL yzk_ct_sw_ph[2][YZK_CT_SW_MAX];
extern REAL yzk_ct_sw_cross[2][YZK_CT_SW_MAX];
extern long yzk_ct_sw_sat[YZK_CT_SW_MAX];

extern long yzk_ct_step_cnt;
extern REAL yzk_ct_step_delta[2], yzk_ct_step_y0[2], yzk_ct_step_yf[2];
extern REAL yzk_ct_rise_ms[2], yzk_ct_peak_ms[2], yzk_ct_overshoot_pct[2], yzk_ct_sserr_pct[2];

/* ---------- 接口 ---------- */
void YZK_CT_ResetRuntime(void);
/* 每控制周期一次（模式 71 公共部分）：给出两套逆变器的 αβ 电流指令 */
void YZK_CT_Generate(REAL Ts, REAL ref1[2], REAL ref2[2]);
/* 每控制周期一次（两轴都算完后）：本周期实测 iAB、电压指令、是否饱和 */
void YZK_CT_Analyze(REAL Ts, const REAL i1[2], const REAL i2[2],
                    const REAL u1[2], const REAL u2[2], int sat1, int sat2);

#endif
