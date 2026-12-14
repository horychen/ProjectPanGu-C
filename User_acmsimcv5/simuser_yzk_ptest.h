#ifndef SIMUSER_YZK_PTEST_H
#define SIMUSER_YZK_PTEST_H
/*
 * YZK 悬浮位置环在线扫频（模式 72 专用，模式 7 / 71 不调用）。
 * 悬浮状态下，在位置环输出（力坐标系电流 iF，A）上叠加一个小正弦 d，
 * 锁相测出每个频率点：
 *   P = x / i        对象（含电流环、探头、延时），mm/A
 *   L = -u_c / i     位置环开环（在对象输入处断开），无量纲
 *   S = i / d        输入灵敏度 = 1/(1+L)
 * 其中 u_c = 控制器输出（前馈 + PID，不含注入），i = u_c + d = 实际下发的 iF。
 * 另存两轴 x、u_c 相对 d 的复数（raw），X、Y 各扫一遍后可离线求 2x2 MIMO 对象。
 * 说明见 README_YZK_PosLoopSweep.md。本模块只依赖 typedef.h / math.h，可在主机上单独测试
 * （tests/test_yzk_ptest.py）。
 *
 * 触发方式与模式 71 相同："改值生效、不自动清零"：
 *   yzk_pt_run 改成任意别的值 -> 锁存当前参数，从第 0 点开始扫；
 *   扫频过程中改参数不生效（防止悬浮中误启动），必须再改一次 yzk_pt_run。
 * 只有位置环处于 yzk_pos_state == 2（悬浮运行）时才注入；否则拒绝（status -3）。
 */
#include "typedef.h"

#define YZK_PT_N  24      /* 每轴最多频点 */

/* yzk_pt_status */
#define YZK_PT_ST_MODE_MISMATCH  (-4)  /* debug_1/debug_2.mode_select 不一致 */
#define YZK_PT_ST_NOT_LEVITATED  (-3)  /* 触发时没在悬浮，或扫频中位置环停止/跳闸 */
#define YZK_PT_ST_ABORT_ERR      (-2)  /* |位置误差| 超过 yzk_pt_abort_mm，已停止注入（悬浮继续） */
#define YZK_PT_ST_BAD_PARAM      (-1)
#define YZK_PT_ST_IDLE           0
#define YZK_PT_ST_SETTLE         2
#define YZK_PT_ST_MEASURE        3
#define YZK_PT_ST_DONE           4

/* raw 通道：相对注入 d 的复数比（d 本身归一为 1） */
#define YZK_PT_RAW_X0_RE  0
#define YZK_PT_RAW_X0_IM  1
#define YZK_PT_RAW_X1_RE  2
#define YZK_PT_RAW_X1_IM  3
#define YZK_PT_RAW_U0_RE  4
#define YZK_PT_RAW_U0_IM  5
#define YZK_PT_RAW_U1_RE  6
#define YZK_PT_RAW_U1_IM  7
#define YZK_PT_RAW_CH     8

/* ---------- 参数（CCS 里改，yzk_pt_run 改变时锁存） ---------- */
extern int  yzk_pt_run;
extern int  yzk_pt_axis;            /* 0: 注入 X, 1: 注入 Y */
extern REAL yzk_pt_f_start_hz, yzk_pt_f_stop_hz;
extern int  yzk_pt_points;          /* 1..YZK_PT_N，对数等分；1 = 只测 f_start */
extern REAL yzk_pt_amp_A;           /* 低频注入幅值 */
extern REAL yzk_pt_amp_corner_hz;   /* 高于此频率幅值按 f/corner 加大（高频位移太小） */
extern REAL yzk_pt_amp_max_A;       /* 注入幅值上限 */
extern REAL yzk_pt_settle_cycles, yzk_pt_settle_s;  /* 每点先稳定：取两者较长 */
extern REAL yzk_pt_meas_cycles,   yzk_pt_meas_s;    /* 测量窗：取两者较长，整周期 */
extern REAL yzk_pt_abort_mm;        /* 任一轴 |误差| 超过即停注入（应小于 yzk_pos_trip_mm） */

/* ---------- 结果（只读） ---------- */
extern int  yzk_pt_status;
extern int  yzk_pt_idx;             /* 正在测/已测完的点数 */
extern REAL yzk_pt_f_now_hz, yzk_pt_amp_now_A;
extern REAL yzk_pt_d_now_A;         /* 本周期注入值（DAC/CCS 观察） */
/* 每个注入轴一组：[axis][point] */
extern REAL yzk_pt_f[2][YZK_PT_N];      /* 实际频率（整数个采样点一周期） */
extern REAL yzk_pt_amp[2][YZK_PT_N];    /* 实际注入幅值 A */
extern REAL yzk_pt_P_db[2][YZK_PT_N], yzk_pt_P_deg[2][YZK_PT_N];  /* 20log10(mm/A) */
extern REAL yzk_pt_L_db[2][YZK_PT_N], yzk_pt_L_deg[2][YZK_PT_N];
extern REAL yzk_pt_S_db[2][YZK_PT_N];
extern REAL yzk_pt_x_um[2][YZK_PT_N];   /* 注入轴位移响应幅值 um（和探头噪声 3/6 um rms 比较） */
extern long yzk_pt_sat[2][YZK_PT_N];    /* 测量窗内 |iF| > imax 的样本数（应为 0） */
extern REAL yzk_pt_raw[2][YZK_PT_RAW_CH][YZK_PT_N];
/* 扫完后的汇总：[axis] */
extern REAL yzk_pt_fc_hz[2];        /* |L| 最高频的 1 穿越（0 = 范围内没找到） */
extern REAL yzk_pt_pm_deg[2];       /* 该处相位裕度 */
extern REAL yzk_pt_Smax_db[2], yzk_pt_Smax_hz[2];

/* ---------- 接口 ---------- */
void YZK_PT_ResetRuntime(void);     /* init_YZK_ALL：停止注入，参数和结果保留 */
/* 位置环内部每周期一次（只在模式 72、位置环 ramp/run 分支里调用）：
 *   x  = 本周期位移（未滤波，mm），err = 位置误差（mm），
 *   uc = 控制器输出（前馈 + PID，限幅前，不含注入，A），imax = 位置环电流限幅。
 * 输出 d[2] 加到 uc 上。 */
void YZK_PT_Inject(REAL Ts, int pos_state, const REAL x[2], const REAL err[2],
                   const REAL uc[2], REAL imax, REAL d[2]);
/* 模式 72 每周期一次（位置环之后）：检测 yzk_pt_run 触发；位置环不在悬浮运行、
 * 或本周期没调用 YZK_PT_Inject（位置环停/跳闸）时终止扫频。
 * pos_state = 本周期 yzk_pos_state；mismatch = 两套 mode_select 不一致 */
void YZK_PT_Supervise(REAL Ts, int pos_state, int mismatch);

#endif
