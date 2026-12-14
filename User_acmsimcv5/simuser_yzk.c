#include "ACMSim.h"
#include "All_Definition.h"
#include <string.h>
#include <float.h>

#define DC_BUS_VOLTAGE_INVERSE_1 (1.732 / Axis_1.vdc)
#define DC_BUS_VOLTAGE_INVERSE_2 (1.732 / Axis_2.vdc)
// YZK_2025_TIA_CTRL *YZK_CTRL;
// LowPassFilter *YZK_LPF;
// st_pid_regulator *YZK_PID;
// p4ps5_motor_suspension_parameters *YZK_p4ps5;
// filters_t *g_filters;

const REAL I_ampa;
const REAL I_ampb;
const REAL I_ampc;
const REAL I_ampd;
const REAL F_freq_1;
const REAL F_freq_2;
const REAL virtual_angle;
REAL I_DQ[2];
REAL I_x;
REAL I_y;
REAL CMD_I_x_1;
REAL CMD_I_y_1;
REAL CMD_I_x_2;
REAL CMD_I_y_2;
REAL A1_id = 0;
REAL A1_iq = 0;
REAL A1_ix = 0;
REAL A1_iy = 0;
REAL A2_id = 0;
REAL A2_iq = 0;
REAL A2_ix = 0;
REAL A2_iy = 0;
REAL B1_id = 0;
REAL B1_iq = 0;
REAL B1_ix = 0;
REAL B1_iy = 0;
REAL B2_id = 0;
REAL B2_iq = 0;
REAL B2_ix = 0;
REAL B2_iy = 0;
REAL rot = 0.0;
REAL pseudo_Encoder;
REAL BOOL_CurrentProfileGenerator = FALSE;
CurrentProfileGenerator my_gen;
int rotation_direction = 1; // 1=正向, -1=反向; change at runtime before calling Update
// REAL I_wgtrsgfbjhgx[4]={0,0,0,0};
// REAL asdhkjfg;
REAL I_temp[8]={0,0,0,0,0,0,0,0};
struct YZK_2025_TIA_CTRL YZK_CTRL;

extern float test_sus = 0.0;
extern BOOL BOOL_DIRECT_FIELD_TEST = TRUE;
REAL ONLY_CURRENT_LOOP_TEST = TRUE;
REAL BOOL_eccentricity = FALSE;
REAL sensor_1;
REAL sensor_2;
REAL sensor_3;
REAL sensor_4;
// REAL r_0;
// REAL r_45;
REAL S_0;               // 形参
REAL S_45;              // 形参
REAL A_r = 20;            // 半长轴
REAL B_r = 12;            // 半短轴
REAL r_0;               // 极径 0
REAL r_45;              // 极径 45
REAL SQRT_ARCTG_0_num;
REAL SQRT_ARCTG_45_num;
REAL SQRT_ARCTG_0_den;
REAL SQRT_ARCTG_45_den;
REAL varTHETA_0;
REAL varTHETA_45;
REAL V0_V45_N;
REAL V0_V45_P;
extern REAL place_sensor[8];

/* Preserve sensor calibration across PWM stop/start and controller resets. */
static BOOL yzk_ellipse_initialized = FALSE;

/* The old repeated-subtraction wrap ran once per accumulated turn of the
 * continuous ellipse angle and could exceed the 100 us interrupt (or never
 * finish once 2*pi fell below the float spacing). It now uses the
 * constant-time YZK_EllipseWrapPi() from ellipse_angle.c (host-tested).
 */
static BOOL yzk_is_finite(REAL x)
{
    return x >= -FLT_MAX && x <= FLT_MAX;
}

// K = tan(pi * fc / fs)1
// norm = 1 + K/Q + K^2
// b0 = K^2 / norm
// b1 = 2*b0
// b2 = b0
// a1 = 2*(K^2 - 1) / norm
// a2 = (1 - K/Q + K^2) / norm

    /* IIR */
static const REAL LP0_b0 = 0.003621681514928641;       //0.003621681514928641;             0.000087655375;
static const REAL LP0_b1 = 0.007243363029857282;       //0.007243363029857282;            0.000175310749;
static const REAL LP0_b2 = 0.003621681514928641;       //0.003621681514928641;             0.000087655375;
static const REAL LP0_a1 = -1.822694925196308;      //-1.822694925196308;                -1.973340329766;
static const REAL LP0_a2 = 0.8371816512560227;       //0.8371816512560227;    200Hz       0.973690951265;

static const REAL LP1_b0 = 0.003621681514928641;                          //0.000087655375;              //0.013359200027856523f;                   //0.020083365564211256f;                          //0.04613180207
static const REAL LP1_b1 = 0.007243363029857282;                          //0.000175310749;              //0.026718400055713045f;                   //0.04016673112842251f;                            //0.09226360415
static const REAL LP1_b2 = 0.003621681514928641;                          //0.000087655375;              //0.013359200027856523f;                   //0.020083365564211256f;                          //0.04613180207
static const REAL LP1_a1 = -1.822694925196308;                          //-1.973340329766;             //-1.6474599810769766f;                    //-1.561018075800718f;                            //-1.30728502829
static const REAL LP1_a2 = 0.8371816512560227;   //200Hz                       //0.973690951265;    //30Hz          //0.7008967811884026f;     //400Hz            //0.6413515380575631f;    //500Hz        //0.49181223659      //800Hz

static const REAL C3 = -1.29166723e-18;
static const REAL C2 =  1.36515629e-10;
static const REAL C1 = -4.80387525e-03;
static const REAL C0 =  5.62798031e+04;

static const REAL L_A = 1.76766429e-07;
static const REAL L_B = -5.89365901e+00;
// static const REAL KP_X = 0.2;
// static const REAL KP_Y = 0.5;

// static const REAL YZK_CTRL->KI_X = 0.0;
// static const REAL YZK_CTRL->KI_Y = 0.0;
// static const REAL YZK_CTRL->KD_X = 0.0;
// static const REAL YZK_CTRL->KD_Y = 0.0;
static void yzk_dfpi_reset(void);   /* dual-frame current PI, defined below */
static void yzk_pos_reset(void);    /* suspension position loop, defined below */

/* Initialising */
void init_YZK_ALL(){
    yzk_dfpi_reset();
    yzk_pos_reset();         /* position loop needs a fresh yzk_pos_enable 0 -> 1 edge */
    YZK_CT_ResetRuntime();   /* mode 71 test restarts from scratch; its parameters are kept */
    YZK_PT_ResetRuntime();   /* mode 72 sweep stops; parameters and results are kept */
    /* XY方向 */
    /* disFbk_X/Y 已改为相对几何中心的位移（mm，见 main.c disp_gap0_mm），中心指令为 0。
     * 旧值（绝对间隙）：CMD_X = 1.68; CMD_Y = 1.10; */
    YZK_CTRL.CMD_X = 0.0;
    YZK_CTRL.CMD_Y = 0.0;
    YZK_CTRL.Err_X_1 = 0.0;
    YZK_CTRL.Err_Y_1 = 0.0;
    YZK_CTRL.Err_X_2 = 0.0;
    YZK_CTRL.Err_Y_2 = 0.0;
    YZK_CTRL.KP_X = 100;
    YZK_CTRL.KP_Y = 250;
    YZK_CTRL.KI_X = 0.0;
    YZK_CTRL.KI_Y = 0.0;
    YZK_CTRL.KD_X = 0.1;
    YZK_CTRL.KD_Y = 8e-3;
    /* 磁链 */
    YZK_CTRL.CMD_psi_alpha = 0.0;
    YZK_CTRL.CMD_psi_beta  = 0.0;
    YZK_CTRL.Err_psi_alpha = 0.0;
    YZK_CTRL.Err_psi_beta  = 0.0;
    YZK_CTRL.CMD_F_X       = 0.0;
    YZK_CTRL.CMD_F_Y       = 0.0;
    YZK_CTRL.CMD_F_X_prime = 0.0;
    YZK_CTRL.CMD_F_Y_prime = 0.0;
    YZK_CTRL.CMD_F_X_Kp    = 0.0;
    YZK_CTRL.CMD_F_X_Kd    = 0.0;
    YZK_CTRL.CMD_F_Y_Kp    = 0.0;
    YZK_CTRL.CMD_F_Y_Kd    = 0.0;
    YZK_CTRL.CMD_F_alpha   = 0.0;
    YZK_CTRL.CMD_F_beta    = 0.0;
    YZK_CTRL.KDLimit       = 40.0;
    YZK_CTRL.CMD_I_alpha_1   = 0.0;
    YZK_CTRL.CMD_I_beta_1    = 0.0;
    YZK_CTRL.CMD_U_alpha_1   = 0.0;
    YZK_CTRL.CMD_U_beta_1    = 0.0;
    YZK_CTRL.Err_I_alpha_1   = 0.0;
    YZK_CTRL.Err_I_beta_1    = 0.0;
    YZK_CTRL.OutPrev_alpha_1 = 0.0;
    YZK_CTRL.OutPrev_beta_1 = 0.0;
    YZK_CTRL.Out_alpha_1 = 0.0;
    YZK_CTRL.Out_beta_1 = 0.0;
    YZK_CTRL.Out_alpha_KI_1 = 0.0;
    YZK_CTRL.Out_beta_KI_1 = 0.0;
    
    YZK_CTRL.CMD_I_alpha_2   = 0.0;
    YZK_CTRL.CMD_I_beta_2    = 0.0;
    YZK_CTRL.CMD_U_alpha_2   = 0.0;
    YZK_CTRL.CMD_U_beta_2    = 0.0;
    YZK_CTRL.Err_I_alpha_2   = 0.0;
    YZK_CTRL.Err_I_beta_2    = 0.0;
    YZK_CTRL.OutPrev_alpha_2 = 0.0;
    YZK_CTRL.OutPrev_beta_2 = 0.0;
    YZK_CTRL.Out_alpha_2 = 0.0;
    YZK_CTRL.Out_beta_2 = 0.0;
    YZK_CTRL.Out_alpha_KI_2 = 0.0;
    YZK_CTRL.Out_beta_KI_2 = 0.0;
    
    // YZK_CTRL.I_Term_prev_iD = 0.0;
    // YZK_CTRL.I_Term_prev_iQ = 0.0;
    // YZK_CTRL.K_INVERSE_iD = 0.0;
    // YZK_CTRL.K_INVERSE_iQ = 0.0;
    /* LPFs*/
    YZK_CTRL.LPFs_x.TAU_x = 3.978873577e-4 * 2;
    YZK_CTRL.LPFs_y.TAU_y = 3.978873577e-4 * 2;

    /* FOC */
    YZK_CTRL.disFbk_X = 0.0;
    YZK_CTRL.disFbk_Y = 0.0;
    YZK_CTRL.encFbk   = 0.0;
    YZK_CTRL.prev_error_X_1 = 0.0;
    YZK_CTRL.prev_error_Y_1 = 0.0;
    YZK_CTRL.prev_error_X_2 = 0.0;
    YZK_CTRL.prev_error_Y_2 = 0.0;
    YZK_CTRL.prev_error_I_alpha_1 = 0.0;
    YZK_CTRL.prev_error_I_beta_1 = 0.0;
    YZK_CTRL.prev_error_I_alpha_2 = 0.0;
    YZK_CTRL.prev_error_I_beta_2 = 0.0;

    /* 2026-11-27 mode-71 sweep (offset 1.5 A, amp 0.3 A): Kp 5/Ki 0.35 gave a
     * +7.5 dB peak (PM ~30 deg). Kp 3.5/Ki 0.25: bw 1.12/1.04 kHz, peak
     * +3.0/+2.0 dB, PM ~43 deg. Loop limited by 1 Ts delay + ~1.9 kHz pole of
     * the LEM burden filter (RM 24R || C 4.7uF on SensorLEM). */
    YZK_CTRL.pids.Kp_alpha_1 = 3.5;
    YZK_CTRL.pids.Kp_beta_1 = 3.5;
    YZK_CTRL.pids.Ki_CODE_alpha_1 = 2500e-4;
    YZK_CTRL.pids.Ki_CODE_beta_1 = 2500e-4;
    // YZK_CTRL.pids.Kd = 0.0;
    YZK_CTRL.pids.OutLimit_1 = 14;
    YZK_CTRL.pids.OutLimit_alphaKI_1 = 5;
    YZK_CTRL.pids.OutLimit_betaKI_1 = 5;

    YZK_CTRL.pids.Kp_alpha_2 = 3.5;
    YZK_CTRL.pids.Kp_beta_2 = 3.5;
    YZK_CTRL.pids.Ki_CODE_alpha_2 = 2500e-4;
    YZK_CTRL.pids.Ki_CODE_beta_2 = 2500e-4;
    // YZK_CTRL.pids.Kd = 0.0;
    YZK_CTRL.pids.OutLimit_2 = 14;
    YZK_CTRL.pids.OutLimit_alphaKI_2 = 5;
    YZK_CTRL.pids.OutLimit_betaKI_2 = 5;

    /* 参数初始化 */
    YZK_CTRL.motor.npp = 4;
    YZK_CTRL.motor.npp_inv = 0.2;
    YZK_CTRL.motor.Js = 1;
    YZK_CTRL.motor.Js_inv = 1;
    YZK_CTRL.motor.M_rotor = 1.50;  // rotor mass
    YZK_CTRL.motor.ge = 3800;       // air gap length
    YZK_CTRL.motor.mu_0 = 4*M_PI*1e-7;     // 真空磁导率
    YZK_CTRL.motor.S = 1;        // alpha正对的面积
    YZK_CTRL.motor.N_alpha = 120;  // alpha线圈匝数
    YZK_CTRL.motor.N_beta = 120;   // beta线圈匝数
    YZK_CTRL.motor.g = 10;
    // YZK_CTRL.motor.K_X = 50000;
    // YZK_CTRL.motor.K_Y = 50000;
    YZK_CTRL.motor.K_X = 0.1;  // 1 A / 10 N
    YZK_CTRL.motor.K_Y = 0.1;  // 1 A / 10 N
    YZK_CTRL.dc_bus_utilization_ratio_1 = 0;
    YZK_CTRL.dc_bus_utilization_ratio_2 = 0;

    YZK_CTRL.varTheta = 0;
    YZK_CTRL.varThetaOffset = -2.464; /* 2026-12-01 step A: was -2.96; fwd/rev drag gave +28.4 deg elec (lag 0.7 deg) */
    if (!yzk_ellipse_initialized) {
        YZK_EllipseInit(&YZK_CTRL.ellipse);
        YZK_CTRL.ellipse_theta_mech_deg = 0.0;
        yzk_ellipse_initialized = TRUE;
    }

    // TEST //
    YZK_CTRL.id_iq_amps[0] = 1.0f;
    YZK_CTRL.id_iq_amps[1] = 2.0f;
    YZK_CTRL.id_iq_amps[2] = 3.0f;
    // YZK_CTRL.id_iq_amps[3] = 1.5f;
    // YZK_CTRL.id_iq_amps[4] = 3.0f;

    YZK_CTRL.ix_amps[0] = - 3.0f;
    YZK_CTRL.ix_amps[1] = - 1.5f;
    YZK_CTRL.ix_amps[2] = 0.0f;
    YZK_CTRL.ix_amps[3] = 1.5f;
    YZK_CTRL.ix_amps[4] = 3.0f;

    // YZK_CTRL.iy_amps[0] = - 3.0f;
    // YZK_CTRL.iy_amps[1] = - 1.5f;
    // YZK_CTRL.iy_amps[2] = 0.0f;
    // YZK_CTRL.iy_amps[3] = 1.5f;
    // YZK_CTRL.iy_amps[4] = 3.0f;
}


// void incremental_PI_YZK(st_pid_regulator *r){
//     r->Err = r->Ref - r->Fbk;
//     r->Out = r->OutPrev + r->Kp * ( r->Err - r->ErrPrev ) + r->Ki_CODE * r->Err;
//     if(r->Out > r->OutLimit) r->Out = r->OutLimit;
//     else if(r->Out < -r->OutLimit) r->Out = -r->OutLimit;
//     r->ErrPrev = r->Err;
//     r->OutPrev = r->Out;
//     YZK_CTRL.Out = r->Out;
// }

// 一阶低通滤波器 (离散化: Tustin/双线性近似)
REAL lowpass_update_x(LPFs *f_x, REAL input_x) {
    REAL alpha_x = CL_TS / (f_x->TAU_x + CL_TS);   // 滤波系数
    f_x->prev_output_x = f_x->prev_output_x + alpha_x * (input_x - f_x->prev_output_x);
    return f_x->prev_output_x;
}

REAL lowpass_update_y(LPFs *f_y, REAL input_y) {
    REAL alpha_y = CL_TS / (f_y->TAU_y + CL_TS);   // 滤波系数
    f_y->prev_output_y = f_y->prev_output_y + alpha_y * (input_y - f_y->prev_output_y);
    return f_y->prev_output_y;
}

/* One control period is one EPWM1 interrupt, including both active axes. */
static BOOL yzk_common_ready = FALSE;
static unsigned int yzk_controlled_axes = 0;
static REAL yzk_control_cos = 1.0;
static REAL yzk_control_sin = 0.0;
static REAL yzk_position_cos = 1.0;
static REAL yzk_position_sin = 0.0;
static BOOL yzk_ct_ran = FALSE;        /* mode 71 prepared this period's commands */

/* ===== Dual synchronous-frame current PI (DPNV, p = 4 torque / ps = 5 suspension) =====
 * Each DPNV path current (CTRL_k.i->iAB) is measured in the torque winding's
 * alpha-beta frame. In that frame the two command components rotate in
 * OPPOSITE directions at the same electrical speed w_e = 4*w_mech:
 *   torque     : MT2A/MT2B(cmd_iDQ, theta_c)       = R(+theta_c) * iDQ  -> +w_e (positive sequence)
 *   suspension : K * R(-theta_s) * F_xy            (YZK_UpdateCommon)   -> -w_e (negative sequence)
 * A plain alpha-beta PI only integrates DC, so both components lag at speed.
 * Here the error is integrated in BOTH synchronous frames (+theta_c and
 * -theta_s), each with Ki/2, with one shared stationary Kp:
 *   u = Kp*e + R(+theta_c) * sum(Ki/2 * R(-theta_c) e) + R(-theta_s) * sum(Ki/2 * R(+theta_s) e)
 * At w_e = 0 this is exactly the original alpha-beta PI (Kp + Ki/(1-z^-1));
 * at speed it is a PR controller resonant at +w_e and -w_e.
 * Set yzk_use_dual_frame_PI = 0 in CCS to fall back to the original loop
 * (switching is bumpless in both directions).
 */
REAL yzk_use_dual_frame_PI = TRUE;

typedef struct {
    REAL Ip_d, Ip_q;   /* integrator in +theta_c frame (torque, positive sequence)     */
    REAL In_d, In_q;   /* integrator in -theta_s frame (suspension, negative sequence) */
    BOOL active;       /* FALSE -> re-seed from OutPrev on next entry (bumpless)      */
} YZK_DualFramePI;
static YZK_DualFramePI yzk_dfpi[2];

static void yzk_dfpi_reset(void){
    memset(yzk_dfpi, 0, sizeof(yzk_dfpi));   /* active = FALSE -> seeded on first use */
}

static REAL yzk_clamp(REAL x, REAL lim){
    if (x > lim)  return lim;
    if (x < -lim) return -lim;
    return x;
}

/* One step of the dual-frame PI. eA/eB: alpha-beta current error.
 * out_prev_A/B: last applied voltage (used only to seed on entry).
 * Writes the saturated alpha-beta voltage to uA/uB and the integral part to iA/iB. */
static void yzk_dual_frame_PI(YZK_DualFramePI *s,
                              REAL eA, REAL eB,
                              REAL Kp_A, REAL Kp_B, REAL Ki_A, REAL Ki_B,
                              REAL out_lim, REAL out_prev_A, REAL out_prev_B,
                              REAL *uA, REAL *uB, REAL *iA, REAL *iB)
{
    const REAL cp = yzk_control_cos,  sp = yzk_control_sin;   /* theta_c: torque frame     */
    const REAL cn = yzk_position_cos, sn = yzk_position_sin;  /* theta_s: suspension frame */
    REAL ep_d, ep_q, en_d, en_q;
    REAL Ip_d, Ip_q, In_d, In_q;
    REAL intA, intB, rawA, rawB;

    if (!s->active) {
        /* Bumpless entry: split the last output equally between both frames. */
        s->Ip_d = 0.5 * AB2M(out_prev_A, out_prev_B, cp, sp);
        s->Ip_q = 0.5 * AB2T(out_prev_A, out_prev_B, cp, sp);
        s->In_d = 0.5 * MT2A(out_prev_A, out_prev_B, cn, sn);
        s->In_q = 0.5 * MT2B(out_prev_A, out_prev_B, cn, sn);
        s->active = TRUE;
    }

    /* Error seen from +theta_c frame: R(-theta_c) e */
    ep_d = AB2M(eA, eB, cp, sp);
    ep_q = AB2T(eA, eB, cp, sp);
    /* Error seen from -theta_s frame: R(+theta_s) e */
    en_d = MT2A(eA, eB, cn, sn);
    en_q = MT2B(eA, eB, cn, sn);

    Ip_d = yzk_clamp(s->Ip_d + 0.5 * Ki_A * ep_d, out_lim);
    Ip_q = yzk_clamp(s->Ip_q + 0.5 * Ki_B * ep_q, out_lim);
    In_d = yzk_clamp(s->In_d + 0.5 * Ki_A * en_d, out_lim);
    In_q = yzk_clamp(s->In_q + 0.5 * Ki_B * en_q, out_lim);

    /* Back to alpha-beta: R(+theta_c) Ip + R(-theta_s) In */
    intA = MT2A(Ip_d, Ip_q, cp, sp) + AB2M(In_d, In_q, cn, sn);
    intB = MT2B(Ip_d, Ip_q, cp, sp) + AB2T(In_d, In_q, cn, sn);

    rawA = Kp_A * eA + intA;
    rawB = Kp_B * eB + intB;

    if (rawA > out_lim || rawA < -out_lim || rawB > out_lim || rawB < -out_lim) {
        /* Conditional integration (anti-windup): keep old integrator states. */
        intA = MT2A(s->Ip_d, s->Ip_q, cp, sp) + AB2M(s->In_d, s->In_q, cn, sn);
        intB = MT2B(s->Ip_d, s->Ip_q, cp, sp) + AB2T(s->In_d, s->In_q, cn, sn);
        rawA = Kp_A * eA + intA;
        rawB = Kp_B * eB + intB;
    } else {
        s->Ip_d = Ip_d;  s->Ip_q = Ip_q;
        s->In_d = In_d;  s->In_q = In_q;
    }

    *uA = yzk_clamp(rawA, out_lim);
    *uB = yzk_clamp(rawB, out_lim);
    *iA = intA;
    *iB = intB;
}

/* ===================== Dead-time compensation (YZK, modes 7 / 71) =====================
 * Feed-forward on top of the current-PI output; the PI state is not touched.
 * Pole voltage error of phase k:  e_k = -Vph * s(i_k)  (dead time + device drops),
 * so we add  +Vph * s(i_k)  and Clarke it (amplitude invariant, zero sequence drops out).
 * For a current along phase A this gives  du_alpha = 4/3 * Vph.
 *
 * s(i) = clamp(i / i_band, -1, 1): a ramp instead of sign() so that currents
 * near zero (suspension operating point) do not chatter.
 *
 * Polarity source: yzk_dtc_use_ref = 1 uses the current REFERENCE (no noise, no
 * 1 Ts + 1.9 kHz sensor lag); 0 uses the measured iAB.
 *
 * Default Vph = 1.2 V: 2026-11-27 R test on inverter 2 at Vdc 23.9 V gave an
 * alpha-axis offset of 1.61 V  =>  Vph = 1.61 * 3/4.  (Pure 2 us dead time alone
 * would be 0.48 V; the rest is device drops / switching delays.)  Scales roughly
 * with Vdc for the dead-time part, so re-check if Vdc changes a lot.
 *
 * All parameters are plain globals (not reset by init_YZK_ALL / PWM off-on).
 * 2026-11-28 board tuning (mode 71, Kp 3.5 / Ki_CODE 0.25, Vdc ~24 V):
 *   uncompensated offset-0 sweeps fit a soft dead-time e = -Vph*sat(i/I0) with
 *   Vph ~1.2 V on both inverters, I0 ~0.045 A (inv 1) and ~0.08 A (inv 2).
 *   With one i_band = 0.1, amp 0.3/1.0 matched the offset-1.5 curve within
 *   0.5 dB up to ~650 Hz, but amp 0.1 left inverter 1 3.3 dB low (band wider
 *   than its soft zone) -> i_band is now per inverter.
 *   amp-0.1 board check of inverter 1: band 0.10 -> -3.3 dB (under), 0.05 ->
 *   +2.2 dB with low-frequency phase lead (over = negative resistance), 0.065
 *   -> within 0.5 dB of the offset-1.5 curve up to ~300 Hz.  Inverter 2 at
 *   0.08 within 0.5 dB likewise.  Slope above the real one (band too small)
 *   acts as a negative resistance near zero current - watch for phase lead.
 * Compensation is ON by default since 2026-11-28 (set yzk_dtc_enable = 0 to get
 * the old behavior back).
 */
REAL yzk_dtc_enable    = 1;            /* 0 off, 1 on (both inverters, see mask) */
int  yzk_dtc_inv_mask  = 3;            /* bit0 inverter 1, bit1 inverter 2 */
REAL yzk_dtc_Vph[2]    = {1.2, 1.2};   /* V, per-phase error amplitude */
REAL yzk_dtc_i_band_A[2] = {0.065, 0.08}; /* A, per inverter: |i| above this -> full compensation */
REAL yzk_dtc_use_ref   = 1;            /* 1 reference current, 0 measured current */
REAL yzk_dtc_uAB[2][2] = {{0.0, 0.0}, {0.0, 0.0}};  /* watch: added alpha/beta voltage */

static REAL yzk_dtc_shape(REAL i, REAL inv_band)
{
    REAL s = i * inv_band;
    if (s > 1.0) s = 1.0;
    else if (s < -1.0) s = -1.0;
    return s;
}

/* k = 0/1 (inverter 1/2). iA/iB: current used for polarity. u[2]: in/out alpha-beta
 * voltage to the inverter, re-limited to out_lim afterwards. */
static void yzk_dtc_apply(int k, REAL iA, REAL iB, REAL u[2], REAL out_lim)
{
    REAL inv_band, su, sv, sw, V, dA, dB;

    if (!yzk_dtc_enable || !(yzk_dtc_inv_mask & (1 << k))) {
        yzk_dtc_uAB[k][0] = yzk_dtc_uAB[k][1] = 0.0;
        return;
    }
    inv_band = (yzk_dtc_i_band_A[k] > 1e-3) ? 1.0 / yzk_dtc_i_band_A[k] : 1000.0;
    su = yzk_dtc_shape(AB2U_AI(iA, iB), inv_band);
    sv = yzk_dtc_shape(AB2V_AI(iA, iB), inv_band);
    sw = yzk_dtc_shape(AB2W_AI(iA, iB), inv_band);
    V  = yzk_dtc_Vph[k];
    dA = V * UVW2A_AI(su, sv, sw);
    dB = V * UVW2B_AI(su, sv, sw);
    yzk_dtc_uAB[k][0] = dA;
    yzk_dtc_uAB[k][1] = dB;
    u[0] = yzk_clamp(u[0] + dA, out_lim);
    u[1] = yzk_clamp(u[1] + dB, out_lim);
}

/* Ellipse slot -> ADC channel. Slots are nominally 0, 45, 180, 225 deg; the real
 * beam directions are YZK_CTRL.ellipse.probe_deg[] (ellipse_angle.c, 2026-12-01 fit
 * {0, 55.97, 184.18, 236.89}). 2026-11-25 board check: ADC6 is the 225 deg probe and
 * ADC7 is the 180 deg probe, so slot 2 (180 deg) reads ADC7 and slot 3
 * (225 deg) reads ADC6.
 */
static const int yzk_ellipse_adc_channel[4] = {4, 5, 7, 6};

void YZK_UpdateEllipseAngle(void){
    int i;
    BOOL valid;
    REAL adc_raw_by_slot[4];
    for (i = 0; i < 4; ++i) {
        YZK_CTRL.ellipse.voltage_v[i] = place_sensor[yzk_ellipse_adc_channel[i]];
        adc_raw_by_slot[i] = (REAL)Axis_2.adc_data[yzk_ellipse_adc_channel[i]];
    }
    /* Rotation-sweep calibration runs independently of BOOL_eccentricity. */
    YZK_EllipseSweepUpdate(&YZK_CTRL.ellipse, A_r, B_r);
    if (!BOOL_eccentricity) {
        YZK_CTRL.ellipse.valid = FALSE;
        YZK_CTRL.ellipse.status = YZK_ELLIPSE_DISABLED;
        YZK_EllipseCaptureSample(&YZK_CTRL.ellipse, adc_raw_by_slot, A_r, B_r);
        return;
    }

    valid = YZK_EllipseUpdate(&YZK_CTRL.ellipse, A_r, B_r);
    YZK_EllipseCaptureSample(&YZK_CTRL.ellipse, adc_raw_by_slot, A_r, B_r);
    /* Ray coordinates (mm from the fixed origin) of slots 0..3. */
    sensor_1 = YZK_CTRL.ellipse.radius_mm[0];
    sensor_2 = YZK_CTRL.ellipse.radius_mm[1];
    sensor_3 = YZK_CTRL.ellipse.radius_mm[2];
    sensor_4 = YZK_CTRL.ellipse.radius_mm[3];
    if (!valid) return; /* Keep the last valid angle; status explains rejection. */

    r_0 = 0.5 * (YZK_CTRL.ellipse.radius_mm[0] + YZK_CTRL.ellipse.radius_mm[2]);
    r_45 = 0.5 * (YZK_CTRL.ellipse.radius_mm[1] + YZK_CTRL.ellipse.radius_mm[3]);
    S_0 = A_r * B_r / r_0;
    S_45 = A_r * B_r / r_45;
    varTHETA_0 = YZK_CTRL.ellipse.theta_mech_rad; /* bounded to (-pi, pi] */
    varTHETA_45 = YZK_CTRL.ellipse.theta_base_rad;
    /* Watch value stays continuous: bounded angle plus counted whole turns. */
    YZK_CTRL.ellipse_theta_mech_deg = (varTHETA_0 + (2.0 * M_PI) * (REAL)YZK_CTRL.ellipse.theta_turns) * (180.0 / M_PI);
    {
        /* npp is integral, so whole mechanical turns do not change the
         * electrical angle; only the bounded part is needed here.
         */
        REAL electrical = varTHETA_0 * YZK_CTRL.motor.npp - YZK_CTRL.varThetaOffset;
        if (yzk_is_finite(electrical)) {
            YZK_CTRL.varTheta = YZK_EllipseWrapPi(electrical);
        } /* else keep the last control angle; an edited NaN offset cannot hang the ISR */
    }
    V0_V45_N = varTHETA_45 - varTHETA_0;
    V0_V45_P = varTHETA_45 + varTHETA_0;
}

void YZK_BeginControlPeriod(void){
    yzk_common_ready = FALSE;
    yzk_controlled_axes = 0;
    yzk_ct_ran = FALSE;
}

/* Shared angle part of the common update (mode 7 and mode 71). */
static void yzk_update_angle(void){
    /* pseudo encoder */
    if (fabsf(debug_2.Overwrite_Current_Frequency) > 0){
        debug_2.Overwrite_theta_d += CL_TS * debug_2.Overwrite_Current_Frequency * 2 * M_PI;
        if (debug_2.Overwrite_theta_d > M_PI)  debug_2.Overwrite_theta_d -= 2 * M_PI;
        if (debug_2.Overwrite_theta_d < - M_PI) debug_2.Overwrite_theta_d += 2 * M_PI;
    }
    else{
        debug_2.Overwrite_theta_d = 0.0;
    }

    yzk_position_cos = cos(YZK_CTRL.varTheta);
    yzk_position_sin = sin(YZK_CTRL.varTheta);
    if (pseudo_Encoder){
        yzk_control_cos = cos(debug_2.Overwrite_theta_d);
        yzk_control_sin = sin(debug_2.Overwrite_theta_d);
    }else{
        yzk_control_cos = yzk_position_cos;
        yzk_control_sin = yzk_position_sin;
    }
}

/* ===== Suspension force -> alpha-beta current mapping (2026-12-02, F1/F2) =====
 * Measured on the board (mode 71, contact-angle method, 5 rotor angles,
 * 2 A / 3 A):  phi_F = C - (psi + theta_e),   theta_e = YZK_CTRL.varTheta,
 *   psi   = angle of the suspension current vector in the alpha-beta frame,
 *   phi_F = force direction in the X/Y displacement frame (disFbk_X/Y),
 *   C     ~ 141 deg (+-5 deg, depends on the touchdown-circle centre).
 * i.e. the force is the MIRROR of the current (s = -1, n = -4), not a rotation.
 * Inverse used here:  i = |i| e^{j(C - theta_e - phi_F)} = e^{j(C - theta_e)} * conj(G),
 *   G = (K_X*F_x, K_Y*F_y)  [A].
 * With a = C - theta_e the matrix [[cos a, sin a],[sin a, -cos a]] is its own
 * inverse, so the same function maps alpha-beta current back to force frame.
 * yzk_force_mirror = 0 restores the original mapping
 *   i = R(-theta_e) * G   (old code, assumed s = +1, n = +4; ignores C).
 */
REAL yzk_force_mirror = 1;      /* 1: measured mirror mapping, 0: original rotation */
REAL yzk_force_C_deg  = 141.0;  /* constant C of phi_F = C - (psi + theta_e) [deg]  */
/* Mode 71 type 1 (DC) and type 2 (sine; rotate +-1 = rotating force vector):
 * 1 = the generated vector (psi / amp / rotation) is read as FORCE direction /
 * force-frame current (A) and mapped with the function below every period
 * (follows theta_e).  0 = raw alpha-beta current (old behaviour).
 * With type 2 the lock-in results compare a force-frame reference with the
 * measured alpha-beta current and are meaningless -- use yzk_log_* instead. */
int  yzk_ct_force_frame = 0;

/* g = force-frame current (A) -> alpha-beta current (A), uses this period's theta_e. */
static void yzk_force_to_iab(REAL gx, REAL gy, REAL *ia, REAL *ib)
{
    if (yzk_force_mirror) {
        REAL cC = cos(yzk_force_C_deg * (M_PI / 180.0));
        REAL sC = sin(yzk_force_C_deg * (M_PI / 180.0));
        /* a = C - theta_e */
        REAL ca = cC * yzk_position_cos + sC * yzk_position_sin;
        REAL sa = sC * yzk_position_cos - cC * yzk_position_sin;
        *ia = ca * gx + sa * gy;
        *ib = sa * gx - ca * gy;
    } else {
        *ia =  gx * yzk_position_cos + gy * yzk_position_sin;
        *ib = -gx * yzk_position_sin + gy * yzk_position_cos;
    }
}

/* alpha-beta current (A) -> force-frame current (A); inverse of yzk_force_to_iab. */
static void yzk_iab_to_force(REAL ia, REAL ib, REAL *gx, REAL *gy)
{
    if (yzk_force_mirror) {
        yzk_force_to_iab(ia, ib, gx, gy);   /* reflection: self-inverse */
    } else {
        *gx = yzk_position_cos * ia - yzk_position_sin * ib;
        *gy = yzk_position_sin * ia + yzk_position_cos * ib;
    }
}

/* ===== Suspension position loop (mode 7, 2026-12-02) =====
 * Design: User_acmsimcv5/README_YZK_PositionLoop.md, tests/yzk_pos_design.py.
 * Everything in force-frame CURRENT (A); x in mm (disFbk_X/Y, +X toward X probe, +Y up).
 *   xf  = 1st-order LPF(x, yzk_pos_lpf_hz)               (probe noise 3 / 6 um rms)
 *   e   = r - xf,   r ramps from the lift-off position to CMD_X/Y in yzk_pos_ramp_s
 *   i_F = Iff + Kp*e + I - Kd*D(xf)                      (D on measurement, LPF fd)
 *   I  += Ki*Ts*e  only while |i_F| is not limited (conditional integration)
 *   |i_F| <= yzk_pos_imax_A ; i_F -> yzk_force_to_iab -> CMD_I_*_1, set 2 = set 1
 * Board data 2026-12-02: I_W ~4.1 A at phi_F ~80 deg (T2), refined by step R to
 * 3.5-3.9 A at 84-94 deg -> defaults 3.8 A / 88 deg; Kneg ~3 A/mm, probe updates
 * every ISR (disp_diag_fresh 1999/2000).
 * Start/stop: yzk_pos_enable 0 -> 1 (edge) starts; 1 -> 0 stops and zeroes the
 * suspension current.  Trips are LATCHED (current 0) until yzk_pos_enable is set 0.
 * After PWM off/on (init_YZK_ALL) a fresh 0 -> 1 edge is required.
 * yzk_pos_enable = 0 leaves the legacy path (ONLY_CURRENT_LOOP_TEST) untouched.
 */
int  yzk_pos_enable   = 0;
/* 2026-12-03: gains are PER AXIS, index [0] = X, [1] = Y (Y probe noisier, Y reads ~10-20% larger).
 * Board history: 9.9/310/0.111 -> ~110 Hz osc; 7.1/225/0.08 -> ~3 Hz divergence (Kp too close to Kneg);
 * 9/60/0.08 -> 40-100 Hz limit cycle on Y with FY saturating.
 * 2026-12-03 FIRST STABLE LEVITATION, Y tuned live on board: Kp 7.5 / Ki 55 / Kd 0.052
 * (Y p-p ~0.04 mm = probe noise level); X not yet tuned (9 / 60 / 0.08). */
REAL yzk_pos_Kp[2]    = {9.0, 7.5};     /* A/mm        */
REAL yzk_pos_Ki[2]    = {60.0, 55.0};   /* A/(mm*s)    */
REAL yzk_pos_Kd[2]    = {0.08, 0.052};  /* A/(mm/s)    */
REAL yzk_pos_fd_hz    = 200.0;    /* derivative filter */
REAL yzk_pos_lpf_hz   = 500.0;    /* measurement LPF, 0 = off */
REAL yzk_pos_Iff_A    = 4.5;      /* gravity feed-forward magnitude. 2026-12-14 board: 3.8 could not lift at theta_m 166/180
                                     (needed iF_y up to 5.0 A there); 4.5 lifts at every angle tried. */
REAL yzk_pos_Iff_deg  = 88.0;     /* its force direction; step R: phi_g -86..-96 => anti-gravity 84..94 deg (T2 gave 80) */
REAL yzk_pos_imax_A   = 8.0;      /* force-frame current vector limit (6.5 left only 2.7 A above Iff -> sat limit cycle) */
REAL yzk_pos_ramp_s   = 1.5;      /* lift-off reference ramp (2026-12-14 working value; was 0.5) */
/* 2026-12-14 once-per-revolution feed-forward (magnetic eccentricity), ADDED to Iff,
 * PER AXIS (k = 0 X, 1 Y; user request, so X and Y can be tuned/zeroed independently):
 *   iF_ff1[k] = ff1_A[k] * cos(th - ff1_phi_deg[k]),  th = theta_m (+180 deg if ff1_flip)
 * Full-turn levitated fit (Iff 3.8 and 4.5 sessions, same result within 0.15 A):
 *   iF_x = -0.43 + 0.51 cos(th - 42),  iF_y = 4.41 + 0.56 cos(th - 139)
 *   (phases ~90 deg apart, equal amplitude -> a ~0.53 A vector turning WITH the rotor;
 *   the per-axis defaults are the raw fit). With ff1 on, use Iff 4.43 A @ 95.6 deg.
 * Steady iF does not depend on Iff/Kp/Ki/Kd; a probe ZERO shift only changes the constant
 * part (Kneg*shift), which the integrator absorbs -> ff1 coefficients are a rotor property.
 * CAUTION theta_m is only known modulo 180 deg: the ellipse branch is chosen when the
 * angle first becomes valid (BOOL_eccentricity=1 + calibrated=1). Do that with the rotor at
 * its natural rest (~45 deg) so the branch matches the fit. Wrong branch => ff1 doubles
 * the error instead of cancelling it: watch yzk_pos_ff1_chk (see below), fix with ff1_flip. */
int  yzk_pos_ff1_enable = 0;
REAL yzk_pos_ff1_A[2]       = {0.51, 0.56};    /* A,  [0] X, [1] Y (0 = that axis off) */
REAL yzk_pos_ff1_phi_deg[2] = {42.0, 139.0};   /* deg, theta_m where that axis' term peaks */
int  yzk_pos_ff1_flip   = 0;      /* 1 = add 180 deg (other ellipse branch) */
/* read-only: applied ff1 vector, and int_A projected on its direction.
 * Right branch: chk ~ 0 (|chk| < ~0.4, only probe-zero drift). Wrong branch: chk ~ -1.0..-1.14. */
REAL yzk_pos_ff1_now_A[2];
REAL yzk_pos_ff1_chk = 0.0;
REAL yzk_pos_trip_mm  = 0.10;     /* |e| limit after the ramp (was 0.15) */
REAL yzk_pos_trip_ms  = 3.0;      /* ... for this long (was 20) */
/* read-only */
int  yzk_pos_state    = 0;        /* 0 off, 1 ramp, 2 run, 3 tripped */
int  yzk_pos_trip     = 0;        /* 0 none, 1 error, 2 disp_out_of_range, 3 non-finite */
REAL yzk_pos_ref_mm[2], yzk_pos_err_mm[2], yzk_pos_xf_mm[2], yzk_pos_dx_mmps[2];
REAL yzk_pos_iF_A[2], yzk_pos_int_A[2];
int  yzk_pos_sat = 0;

extern int disp_out_of_range;      /* main.c: bit0 X, bit1 Y outside the probe linear range */

static int  yzk_pos_prev_enable = 1;   /* 1: needs a 0 -> 1 edge */
static REAL yzk_pos_r0[2], yzk_pos_t, yzk_pos_trip_t;
static REAL yzk_pos_prev_xf[2];

/* Mode 72 only: TRUE while YZK_PosTestUpdateCommon runs the common update, so the
 * position loop adds the sweep injection (simuser_yzk_ptest.c). Mode 7: always FALSE. */
static BOOL yzk_pt_hook = FALSE;

static void yzk_pos_reset(void)
{
    int k;
    yzk_pos_prev_enable = 1;
    yzk_pos_state = 0;
    for (k = 0; k < 2; ++k) {
        yzk_pos_int_A[k] = yzk_pos_iF_A[k] = 0.0;
        yzk_pos_dx_mmps[k] = 0.0;
    }
}

static REAL yzk_pos_alpha(REAL f_hz)
{
    if (!(f_hz > 0.0)) return 1.0;                 /* filter off */
    return 1.0 - exp(-2.0 * M_PI * f_hz * CL_TS);
}

/* Returns TRUE if it wrote CMD_I_*; FALSE = loop disabled (legacy path runs). */
static BOOL yzk_pos_update(void)
{
    REAL x[2], cmd[2], u[2], mag;
    REAL a_lp = yzk_pos_alpha(yzk_pos_lpf_hz), a_d = yzk_pos_alpha(yzk_pos_fd_hz);
    int k, en = (yzk_pos_enable != 0);

    if (!en) {
        if (yzk_pos_prev_enable == 1 && yzk_pos_state != 0) {
            /* falling edge: remove the suspension current once, then hand back */
            YZK_CTRL.CMD_I_alpha_1 = YZK_CTRL.CMD_I_beta_1 = 0.0;
            YZK_CTRL.CMD_I_alpha_2 = YZK_CTRL.CMD_I_beta_2 = 0.0;
            YZK_CTRL.CMD_F_X = YZK_CTRL.CMD_F_Y = 0.0;
        }
        yzk_pos_prev_enable = 0;
        yzk_pos_state = 0;
        yzk_pos_trip = 0;
        return FALSE;
    }
    if (yzk_pos_prev_enable != 0 && yzk_pos_state == 0) {
        return FALSE;               /* enabled before PWM on / init: wait for a new edge */
    }

    x[0] = YZK_CTRL.disFbk_X;
    x[1] = YZK_CTRL.disFbk_Y;
    cmd[0] = YZK_CTRL.CMD_X;
    cmd[1] = YZK_CTRL.CMD_Y;

    if (yzk_pos_prev_enable == 0) {
        /* rising edge: start from where the rotor is */
        for (k = 0; k < 2; ++k) {
            yzk_pos_xf_mm[k] = yzk_pos_prev_xf[k] = x[k];
            yzk_pos_r0[k] = x[k];
            yzk_pos_int_A[k] = 0.0;
            yzk_pos_dx_mmps[k] = 0.0;
        }
        yzk_pos_t = 0.0;
        yzk_pos_trip_t = 0.0;
        yzk_pos_trip = 0;
        yzk_pos_state = 1;
        yzk_pos_prev_enable = 1;
    }

    if (yzk_pos_state != 3) {
        if (!yzk_is_finite(x[0]) || !yzk_is_finite(x[1])) yzk_pos_trip = 3;
        else if (disp_out_of_range) yzk_pos_trip = 2;
        if (yzk_pos_trip) yzk_pos_state = 3;
    }

    if (yzk_pos_state == 3) {
        for (k = 0; k < 2; ++k) { yzk_pos_iF_A[k] = 0.0; yzk_pos_int_A[k] = 0.0; }
    } else {
        REAL s = (yzk_pos_ramp_s > 0.0) ? yzk_pos_t / yzk_pos_ramp_s : 1.0;
        if (s >= 1.0) { s = 1.0; yzk_pos_state = 2; }
        yzk_pos_t += CL_TS;

        for (k = 0; k < 2; ++k) {
            REAL xf = yzk_pos_xf_mm[k] + a_lp * (x[k] - yzk_pos_xf_mm[k]);
            REAL raw = (xf - yzk_pos_prev_xf[k]) * CL_TS_INVERSE;
            yzk_pos_prev_xf[k] = xf;
            yzk_pos_xf_mm[k] = xf;
            yzk_pos_dx_mmps[k] += a_d * (raw - yzk_pos_dx_mmps[k]);
            yzk_pos_ref_mm[k] = yzk_pos_r0[k] + (cmd[k] - yzk_pos_r0[k]) * s;
            yzk_pos_err_mm[k] = yzk_pos_ref_mm[k] - xf;
        }
        u[0] = yzk_pos_Iff_A * cos(yzk_pos_Iff_deg * (M_PI / 180.0));
        u[1] = yzk_pos_Iff_A * sin(yzk_pos_Iff_deg * (M_PI / 180.0));
        yzk_pos_ff1_now_A[0] = yzk_pos_ff1_now_A[1] = 0.0;
        if (yzk_pos_ff1_enable) {
            /* bounded (-pi, pi] angle, same branch as ellipse_theta_mech_deg; the unwrapped
             * degree watch value loses float resolution after many turns (spinning). */
            REAL th = YZK_CTRL.ellipse.theta_mech_rad + (yzk_pos_ff1_flip ? M_PI : 0.0);
            for (k = 0; k < 2; ++k) {
                REAL a = th - yzk_pos_ff1_phi_deg[k] * (M_PI / 180.0);
                if (yzk_is_finite(a) && yzk_is_finite(yzk_pos_ff1_A[k])) {
                    yzk_pos_ff1_now_A[k] = yzk_pos_ff1_A[k] * cos(a);
                    u[k] += yzk_pos_ff1_now_A[k];
                }
            }
        }
        for (k = 0; k < 2; ++k) {
            u[k] += yzk_pos_Kp[k] * yzk_pos_err_mm[k] + yzk_pos_int_A[k] - yzk_pos_Kd[k] * yzk_pos_dx_mmps[k];
        }
        if (yzk_pt_hook) {
            /* mode 72 sweep: sine added at the plant input; u (FF + PID) is the controller output */
            REAL d[2];
            YZK_PT_Inject(CL_TS, yzk_pos_state, x, yzk_pos_err_mm, u, yzk_pos_imax_A, d);
            u[0] += d[0];
            u[1] += d[1];
        }
        mag = sqrt(u[0] * u[0] + u[1] * u[1]);
        yzk_pos_sat = (yzk_pos_imax_A > 0.0 && mag > yzk_pos_imax_A);
        if (yzk_pos_sat) {
            REAL g = yzk_pos_imax_A / mag;
            u[0] *= g; u[1] *= g;
        } else {
            for (k = 0; k < 2; ++k) {
                REAL in = yzk_pos_int_A[k] + yzk_pos_Ki[k] * CL_TS * yzk_pos_err_mm[k];
                REAL lim = yzk_pos_imax_A > 0.0 ? yzk_pos_imax_A : 8.0;
                if (in > lim) in = lim; else if (in < -lim) in = -lim;
                yzk_pos_int_A[k] = in;
            }
        }
        yzk_pos_iF_A[0] = u[0];
        yzk_pos_iF_A[1] = u[1];
        {
            REAL m = sqrt(yzk_pos_ff1_now_A[0] * yzk_pos_ff1_now_A[0] + yzk_pos_ff1_now_A[1] * yzk_pos_ff1_now_A[1]);
            yzk_pos_ff1_chk = (m > 1e-6) ? (yzk_pos_int_A[0] * yzk_pos_ff1_now_A[0] + yzk_pos_int_A[1] * yzk_pos_ff1_now_A[1]) / m : 0.0;
        }

        if (yzk_pos_state == 2 &&
            (fabs(yzk_pos_err_mm[0]) > yzk_pos_trip_mm || fabs(yzk_pos_err_mm[1]) > yzk_pos_trip_mm)) {
            yzk_pos_trip_t += CL_TS;
            if (yzk_pos_trip_t * 1000.0 >= yzk_pos_trip_ms) {
                yzk_pos_trip = 1;
                yzk_pos_state = 3;
                yzk_pos_iF_A[0] = yzk_pos_iF_A[1] = 0.0;
                yzk_pos_int_A[0] = yzk_pos_int_A[1] = 0.0;
            }
        } else {
            yzk_pos_trip_t = 0.0;
        }
    }

    YZK_CTRL.CMD_F_X = yzk_pos_iF_A[0];      /* unit: A (force-frame current) */
    YZK_CTRL.CMD_F_Y = yzk_pos_iF_A[1];
    yzk_force_to_iab(yzk_pos_iF_A[0], yzk_pos_iF_A[1],
                     &YZK_CTRL.CMD_I_alpha_1, &YZK_CTRL.CMD_I_beta_1);
    YZK_CTRL.CMD_I_alpha_2 = YZK_CTRL.CMD_I_alpha_1;
    YZK_CTRL.CMD_I_beta_2  = YZK_CTRL.CMD_I_beta_1;
    return TRUE;
}

void YZK_UpdateCommon(void){
    /* Mode 7 calls this for either axis; shared states advance only once. */
    if (yzk_common_ready) return;

    yzk_update_angle();

    if (yzk_pos_update()) {
        /* position loop owns CMD_I_* this period */
    } else if(! ONLY_CURRENT_LOOP_TEST){
        /* 位置环 */
        YZK_CTRL.Err_X_1 = YZK_CTRL.CMD_X - YZK_CTRL.disFbk_X;
        YZK_CTRL.Err_X_2 = YZK_CTRL.CMD_X - YZK_CTRL.disFbk_X;
        YZK_CTRL.Err_Y_1 = YZK_CTRL.CMD_Y - YZK_CTRL.disFbk_Y;
        YZK_CTRL.Err_Y_2 = YZK_CTRL.CMD_Y - YZK_CTRL.disFbk_Y;

        YZK_CTRL.Err_X_1 = _lpf(YZK_CTRL.Err_X_1, YZK_CTRL.prev_error_X_1, 2513.27); // 400Hz
        YZK_CTRL.Err_Y_1 = _lpf(YZK_CTRL.Err_Y_1, YZK_CTRL.prev_error_Y_1, 2513.27); // 400Hz

        YZK_CTRL.Err_X_2 = _lpf(YZK_CTRL.Err_X_2, YZK_CTRL.prev_error_X_2, 2513.27); // 400Hz
        YZK_CTRL.Err_Y_2 = _lpf(YZK_CTRL.Err_Y_2, YZK_CTRL.prev_error_Y_2, 2513.27); // 400Hz

        YZK_CTRL.LPFs_x.de_raw_X = (YZK_CTRL.Err_X_1 - YZK_CTRL.prev_error_X_1) * CL_TS_INVERSE;
        YZK_CTRL.LPFs_y.de_raw_Y = (YZK_CTRL.Err_Y_1 - YZK_CTRL.prev_error_Y_1) * CL_TS_INVERSE;

        YZK_CTRL.LPFs_x.de_X = lowpass_update_x(&YZK_CTRL.LPFs_x, YZK_CTRL.LPFs_x.de_raw_X);
        YZK_CTRL.LPFs_y.de_Y = lowpass_update_y(&YZK_CTRL.LPFs_y, YZK_CTRL.LPFs_y.de_raw_Y);

        YZK_CTRL.CMD_F_X_Kp = YZK_CTRL.KP_X * YZK_CTRL.Err_X_1;
        YZK_CTRL.CMD_F_X_Kd = YZK_CTRL.KD_X * YZK_CTRL.LPFs_x.de_X;
        if(YZK_CTRL.CMD_F_X_Kd > YZK_CTRL.KDLimit) YZK_CTRL.CMD_F_X_Kd = YZK_CTRL.KDLimit;
        else if(YZK_CTRL.CMD_F_X_Kd < -YZK_CTRL.KDLimit) YZK_CTRL.CMD_F_X_Kd = -YZK_CTRL.KDLimit;
        /* Preserve the existing manual force path; PD force feedback stays disabled. */
        /* YZK_CTRL.CMD_F_X = YZK_CTRL.CMD_F_X_Kp + YZK_CTRL.CMD_F_X_Kd; */

        YZK_CTRL.CMD_F_Y_Kp = YZK_CTRL.KP_Y * YZK_CTRL.Err_Y_1;
        YZK_CTRL.CMD_F_Y_Kd = YZK_CTRL.KD_Y * YZK_CTRL.LPFs_y.de_Y;
        if(YZK_CTRL.CMD_F_Y_Kd > YZK_CTRL.KDLimit) YZK_CTRL.CMD_F_Y_Kd = YZK_CTRL.KDLimit;
        else if(YZK_CTRL.CMD_F_Y_Kd < -YZK_CTRL.KDLimit) YZK_CTRL.CMD_F_Y_Kd = -YZK_CTRL.KDLimit;
        /* YZK_CTRL.CMD_F_Y = YZK_CTRL.CMD_F_Y_Kp + YZK_CTRL.CMD_F_Y_Kd; */
        YZK_CTRL.CMD_F_alpha = YZK_CTRL.CMD_F_X;
        YZK_CTRL.CMD_F_beta  = YZK_CTRL.CMD_F_Y;

        /* Force (X/Y frame) -> suspension alpha-beta current; see yzk_force_to_iab. */
        yzk_force_to_iab(YZK_CTRL.motor.K_X * YZK_CTRL.CMD_F_alpha,
                         YZK_CTRL.motor.K_Y * YZK_CTRL.CMD_F_beta,
                         &YZK_CTRL.CMD_I_alpha_1, &YZK_CTRL.CMD_I_beta_1);
        YZK_CTRL.CMD_I_alpha_2 = YZK_CTRL.CMD_I_alpha_1;
        YZK_CTRL.CMD_I_beta_2 = YZK_CTRL.CMD_I_beta_1;

        YZK_CTRL.prev_error_X_1 = YZK_CTRL.Err_X_1;
        YZK_CTRL.prev_error_Y_1 = YZK_CTRL.Err_Y_1;
        YZK_CTRL.prev_error_X_2 = YZK_CTRL.Err_X_2;
        YZK_CTRL.prev_error_Y_2 = YZK_CTRL.Err_Y_2;
    }
    /* Torque current: set 2 is NEGATED (2026-12-01 step M, mode 71 DC test:
     * inv2 = -inv1 rotates the rotor = torque mode; inv2 = +inv1 = suspension mode).
     * Suspension lines above (CMD_I_*_2 = CMD_I_*_1) keep the same sign. */
    CTRL_1.i->cmd_iDQ[0] =  0.5 * debug_2.set_id_command;
    CTRL_1.i->cmd_iDQ[1] =  0.5 * debug_2.set_iq_command;
    CTRL_2.i->cmd_iDQ[0] = -0.5 * debug_2.set_id_command;
    CTRL_2.i->cmd_iDQ[1] = -0.5 * debug_2.set_iq_command;

    if (BOOL_CurrentProfileGenerator){
        CurrentProfileGenerator_SetLoopEnable(&my_gen, 1, 0);
        /* Share one sample between axes; advance my_gen by CL_TS once. */
        CurrentProfileGenerator_Update(&my_gen, &A1_id, &A1_iq, &A1_ix, &A1_iy,
                                       my_gen.id_iq_amplitudes, my_gen.num_idiq_amplitudes,
                                       my_gen.ix_amplitudes, my_gen.num_ix_amplitudes,
                                       my_gen.iy_amplitudes, my_gen.num_iy_amplitudes,
                                       "iab", 1);
        A2_id = A1_id;
        A2_iq = A1_iq;
        A2_ix = A1_ix;
        A2_iy = A1_iy;
        CTRL_1.i->cmd_iDQ[0] = -(A1_ix + B1_id);
        CTRL_1.i->cmd_iDQ[1] = -(A1_iy + B1_iq);
        CTRL_2.i->cmd_iDQ[0] = A2_ix + B2_id;
        CTRL_2.i->cmd_iDQ[1] = A2_iy + B2_iq;
        YZK_CTRL.CMD_I_alpha_1 = A1_id + B1_ix;
        YZK_CTRL.CMD_I_beta_1 = A1_iq + B1_iy;
        YZK_CTRL.CMD_I_alpha_2 = A2_id + B2_ix;
        YZK_CTRL.CMD_I_beta_2 = A2_iq + B2_iy;
    }
    yzk_common_ready = TRUE;
}

/* ===== Mode 71 data logger (2026-12-02, force-direction model) =====
 * Decimated record of command / displacement / angle / measured current,
 * one row every yzk_log_period_s (window mean, except varTheta).
 *   yzk_log_buf[ch][k], ch:
 *     0 phiF_cmd_deg  generator vector angle, UNWRAPPED (force frame if
 *                     yzk_ct_force_frame = 1, else alpha-beta)       mean
 *     1 amp_cmd_A     |generator vector|                              mean
 *     2 x_mm, 3 y_mm  YZK_CTRL.disFbk_X / disFbk_Y                    mean
 *     4 theta_m_deg   YZK_CTRL.ellipse_theta_mech_deg (continuous)    mean
 *     5 varTheta_rad  electrical angle used by the mapping           at window end
 *     6..9 iA1 iB1 iA2 iB2  measured alpha-beta currents (A)         mean
 * Start: change yzk_log_run to any other value (never auto-cleared); the value
 * seen on the first call is only latched.  Stops when full (status 2).
 * Buffer lives in RAMGS12 (section YZK_LOGBUF, 10*200 floats = 4000 words).
 */
#define YZK_LOG_CH 10
#define YZK_LOG_N  200
#ifdef __TI_COMPILER_VERSION__
#pragma DATA_SECTION(yzk_log_buf, "YZK_LOGBUF")
#endif
REAL yzk_log_buf[YZK_LOG_CH][YZK_LOG_N];
int  yzk_log_run       = 0;      /* change -> new capture */
REAL yzk_log_period_s  = 0.1;    /* row spacing; 200 rows = 20 s at 0.1 s */
int  yzk_log_status    = 0;      /* 0 idle, 1 recording, 2 done, -1 bad period */
int  yzk_log_idx       = 0;      /* rows written */
long yzk_log_decim     = 0;      /* ISR samples per row actually used */

static struct {
    int  latched, run_seen, rec;
    long cnt;
    REAL ph_prev, ph_unw;
    REAL acc[9];
} ylog;

static void yzk_log_update(void)
{
    REAL ra = yzk_ct_ref_now[0], rb = yzk_ct_ref_now[1], ph, d;
    int k;

    if (!ylog.latched) { ylog.latched = 1; ylog.run_seen = yzk_log_run; }
    if (ylog.run_seen != yzk_log_run) {
        REAL n = yzk_log_period_s / CL_TS + 0.5;
        ylog.run_seen = yzk_log_run;
        ylog.rec = 0;
        yzk_log_idx = 0;
        if (!(n >= 1.0 && n < 1.0e7)) { yzk_log_status = -1; return; }
        yzk_log_decim = (long)n;
        ylog.cnt = 0;
        for (k = 0; k < 9; ++k) ylog.acc[k] = 0.0;
        ylog.ph_prev = (REAL)atan2(rb, ra);
        ylog.ph_unw  = ylog.ph_prev;
        for (k = 0; k < YZK_LOG_CH * YZK_LOG_N; ++k) (&yzk_log_buf[0][0])[k] = 0.0;
        ylog.rec = 1;
        yzk_log_status = 1;
    }
    if (!ylog.rec) return;

    ph = (REAL)atan2(rb, ra);
    d = ph - ylog.ph_prev;
    if (d > M_PI) d -= 2.0 * M_PI; else if (d < -M_PI) d += 2.0 * M_PI;
    ylog.ph_unw += d;
    ylog.ph_prev = ph;

    ylog.acc[0] += ylog.ph_unw;
    ylog.acc[1] += (REAL)sqrt(ra * ra + rb * rb);
    ylog.acc[2] += YZK_CTRL.disFbk_X;
    ylog.acc[3] += YZK_CTRL.disFbk_Y;
    ylog.acc[4] += YZK_CTRL.ellipse_theta_mech_deg;
    ylog.acc[5] += CTRL_1.i->iAB[0];
    ylog.acc[6] += CTRL_1.i->iAB[1];
    ylog.acc[7] += CTRL_2.i->iAB[0];
    ylog.acc[8] += CTRL_2.i->iAB[1];
    if (++ylog.cnt >= yzk_log_decim) {
        REAL inv = 1.0 / (REAL)ylog.cnt;
        int i = yzk_log_idx;
        yzk_log_buf[0][i] = ylog.acc[0] * inv * (180.0 / M_PI);
        yzk_log_buf[1][i] = ylog.acc[1] * inv;
        yzk_log_buf[2][i] = ylog.acc[2] * inv;
        yzk_log_buf[3][i] = ylog.acc[3] * inv;
        yzk_log_buf[4][i] = ylog.acc[4] * inv;
        yzk_log_buf[5][i] = YZK_CTRL.varTheta;
        for (k = 6; k < 10; ++k) yzk_log_buf[k][i] = ylog.acc[k - 1] * inv;
        for (k = 0; k < 9; ++k) ylog.acc[k] = 0.0;
        ylog.cnt = 0;
        yzk_log_idx = i + 1;
        if (yzk_log_idx >= YZK_LOG_N) { ylog.rec = 0; yzk_log_status = 2; }
    }
}

/* ===== Mode 71: suspension current-loop test (simuser_yzk_ctest.c) =====
 * Same angle, same YZK_ControlAxis1/2 PI and PWM path as mode 7; only the
 * command source differs: the test generator writes CMD_I_alpha/beta_1/2,
 * the torque current command is forced to 0, the position loop and
 * CurrentProfileGenerator are not run. Mode 7 never calls this.
 */
void YZK_TestUpdateCommon(void){
    REAL r1[2], r2[2];

    if (use_first_set_three_phase == -1 && debug_1.mode_select != debug_2.mode_select) {
        /* Mixed 7/71: whichever runs first owns the commands; refuse to test. */
        yzk_ct_status = YZK_CT_ST_MODE_MISMATCH;
        if (yzk_common_ready) return;
        yzk_update_angle();
        YZK_CTRL.CMD_I_alpha_1 = YZK_CTRL.CMD_I_beta_1 = 0.0;
        YZK_CTRL.CMD_I_alpha_2 = YZK_CTRL.CMD_I_beta_2 = 0.0;
        CTRL_1.i->cmd_iDQ[0] = CTRL_1.i->cmd_iDQ[1] = 0.0;
        CTRL_2.i->cmd_iDQ[0] = CTRL_2.i->cmd_iDQ[1] = 0.0;
        yzk_common_ready = TRUE;
        return;
    }
    if (yzk_common_ready) return;

    yzk_update_angle();

    if (yzk_ct_own_gains) {
        /* Gains that survive PWM off/on (init_YZK_ALL restores the defaults). */
        YZK_CTRL.pids.Kp_alpha_1 = YZK_CTRL.pids.Kp_beta_1 = yzk_ct_Kp;
        YZK_CTRL.pids.Kp_alpha_2 = YZK_CTRL.pids.Kp_beta_2 = yzk_ct_Kp;
        YZK_CTRL.pids.Ki_CODE_alpha_1 = YZK_CTRL.pids.Ki_CODE_beta_1 = yzk_ct_Ki_CODE;
        YZK_CTRL.pids.Ki_CODE_alpha_2 = YZK_CTRL.pids.Ki_CODE_beta_2 = yzk_ct_Ki_CODE;
    }

    YZK_CT_Generate(CL_TS, r1, r2);
    if (yzk_ct_force_frame && (yzk_ct_type == YZK_CT_DC || yzk_ct_type == YZK_CT_SINE)) {
        /* r1/r2 are force-frame currents (psi = force direction); map with live theta_e.
         * Mapping is linear, so inv2_sign / inv_mask carry through unchanged. */
        REAL a, b;
        yzk_force_to_iab(r1[0], r1[1], &a, &b);  r1[0] = a;  r1[1] = b;
        yzk_force_to_iab(r2[0], r2[1], &a, &b);  r2[0] = a;  r2[1] = b;
    }
    YZK_CTRL.CMD_I_alpha_1 = r1[0];
    YZK_CTRL.CMD_I_beta_1  = r1[1];
    YZK_CTRL.CMD_I_alpha_2 = r2[0];
    YZK_CTRL.CMD_I_beta_2  = r2[1];
    CTRL_1.i->cmd_iDQ[0] = 0.0;
    CTRL_1.i->cmd_iDQ[1] = 0.0;
    CTRL_2.i->cmd_iDQ[0] = 0.0;
    CTRL_2.i->cmd_iDQ[1] = 0.0;

    yzk_log_update();
    yzk_ct_ran = TRUE;
    yzk_common_ready = TRUE;
}

/* ===== Mode 72: position-loop sweep while levitated (simuser_yzk_ptest.c) =====
 * Exactly mode 7 (same angle, position loop, torque command, current PI); the only
 * difference is that the position loop adds the YZK_PT_Inject sine to iF.
 * Both axes must be 72 (debug_1/debug_2.mode_select); switch modes with PWM off.
 */
void YZK_PosTestUpdateCommon(void){
    int mismatch = (use_first_set_three_phase == -1 && debug_1.mode_select != debug_2.mode_select);
    if (yzk_common_ready) return;
    yzk_pt_hook = !mismatch;
    YZK_UpdateCommon();
    yzk_pt_hook = FALSE;
    YZK_PT_Supervise(CL_TS, yzk_pos_state, mismatch);
}

static int yzk_ct_saturated(REAL ua, REAL ub, REAL lim, REAL util){
    REAL th = 0.98 * lim;
    return (ua >= th || ua <= -th || ub >= th || ub <= -th || util >= 0.98);
}

void YZK_ControlAxis1(void){
    /* Update only axis 1 feedback, PI history and voltage outputs. */
    CTRL_1.s->cosT = yzk_control_cos;
    CTRL_1.s->sinT = yzk_control_sin;
    CTRL_1.o->cmd_iAB[0] = MT2A(CTRL_1.i->cmd_iDQ[0], CTRL_1.i->cmd_iDQ[1], CTRL_1.s->cosT, CTRL_1.s->sinT);
    CTRL_1.o->cmd_iAB[1] = MT2B(CTRL_1.i->cmd_iDQ[0], CTRL_1.i->cmd_iDQ[1], CTRL_1.s->cosT, CTRL_1.s->sinT);
    CTRL_1.i->iDQ[0] = AB2M(CTRL_1.i->iAB[0], CTRL_1.i->iAB[1], CTRL_1.s->cosT, CTRL_1.s->sinT);
    CTRL_1.i->iDQ[1] = AB2T(CTRL_1.i->iAB[0], CTRL_1.i->iAB[1], CTRL_1.s->cosT, CTRL_1.s->sinT);
    YZK_CTRL.Err_I_alpha_1 = CTRL_1.o->cmd_iAB[0] + YZK_CTRL.CMD_I_alpha_1 - CTRL_1.i->iAB[0];
    YZK_CTRL.Err_I_beta_1  = CTRL_1.o->cmd_iAB[1] + YZK_CTRL.CMD_I_beta_1 - CTRL_1.i->iAB[1];

    /* 电流环 */
    if (yzk_use_dual_frame_PI) {
        yzk_dual_frame_PI(&yzk_dfpi[0],
                          YZK_CTRL.Err_I_alpha_1, YZK_CTRL.Err_I_beta_1,
                          YZK_CTRL.pids.Kp_alpha_1, YZK_CTRL.pids.Kp_beta_1,
                          YZK_CTRL.pids.Ki_CODE_alpha_1, YZK_CTRL.pids.Ki_CODE_beta_1,
                          YZK_CTRL.pids.OutLimit_1,
                          YZK_CTRL.OutPrev_alpha_1, YZK_CTRL.OutPrev_beta_1,
                          &YZK_CTRL.Out_alpha_1, &YZK_CTRL.Out_beta_1,
                          &YZK_CTRL.Out_alpha_KI_1, &YZK_CTRL.Out_beta_KI_1);
        /* Keep the incremental-PI history valid for a bumpless switch back. */
        YZK_CTRL.prev_error_I_alpha_1 = YZK_CTRL.Err_I_alpha_1;
        YZK_CTRL.prev_error_I_beta_1  = YZK_CTRL.Err_I_beta_1;
        YZK_CTRL.OutPrev_alpha_1 = YZK_CTRL.Out_alpha_1;
        YZK_CTRL.OutPrev_beta_1  = YZK_CTRL.Out_beta_1;
        YZK_CTRL.CMD_U_alpha_1 = YZK_CTRL.Out_alpha_1;
        YZK_CTRL.CMD_U_beta_1  = YZK_CTRL.Out_beta_1;
        CTRL_1.o->cmd_uAB_to_inverter[0] = YZK_CTRL.CMD_U_alpha_1;
        CTRL_1.o->cmd_uAB_to_inverter[1] = YZK_CTRL.CMD_U_beta_1;
    } else {
    yzk_dfpi[0].active = FALSE;   /* re-seed when the dual-frame loop is re-enabled */
    YZK_CTRL.Out_alpha_KI_1 = YZK_CTRL.pids.Ki_CODE_alpha_1 * YZK_CTRL.Err_I_alpha_1;

    if(YZK_CTRL.Out_alpha_KI_1 > YZK_CTRL.pids.OutLimit_alphaKI_1)       YZK_CTRL.Out_alpha_KI_1 = YZK_CTRL.pids.OutLimit_alphaKI_1;
    else if(YZK_CTRL.Out_alpha_KI_1 < - YZK_CTRL.pids.OutLimit_alphaKI_1) YZK_CTRL.Out_alpha_KI_1 = -YZK_CTRL.pids.OutLimit_alphaKI_1;

    YZK_CTRL.Out_alpha_1 = YZK_CTRL.OutPrev_alpha_1 + YZK_CTRL.pids.Kp_alpha_1 * ( YZK_CTRL.Err_I_alpha_1 - YZK_CTRL.prev_error_I_alpha_1 ) \
    + YZK_CTRL.Out_alpha_KI_1;

    if(YZK_CTRL.Out_alpha_1 > YZK_CTRL.pids.OutLimit_1)       YZK_CTRL.Out_alpha_1 = YZK_CTRL.pids.OutLimit_1;
    else if(YZK_CTRL.Out_alpha_1 < - YZK_CTRL.pids.OutLimit_1) YZK_CTRL.Out_alpha_1 = -YZK_CTRL.pids.OutLimit_1;

    YZK_CTRL.prev_error_I_alpha_1 = YZK_CTRL.Err_I_alpha_1;
    YZK_CTRL.OutPrev_alpha_1 = YZK_CTRL.Out_alpha_1;
    YZK_CTRL.CMD_U_alpha_1 = YZK_CTRL.Out_alpha_1;

    CTRL_1.o->cmd_uAB_to_inverter[0] = YZK_CTRL.CMD_U_alpha_1;

    YZK_CTRL.Out_beta_KI_1 = YZK_CTRL.pids.Ki_CODE_beta_1 * YZK_CTRL.Err_I_beta_1;

    if(YZK_CTRL.Out_beta_KI_1 > YZK_CTRL.pids.OutLimit_betaKI_1)       YZK_CTRL.Out_beta_KI_1 = YZK_CTRL.pids.OutLimit_betaKI_1;
    else if(YZK_CTRL.Out_beta_KI_1 < - YZK_CTRL.pids.OutLimit_betaKI_1) YZK_CTRL.Out_beta_KI_1 = -YZK_CTRL.pids.OutLimit_betaKI_1;

    YZK_CTRL.Out_beta_1 = YZK_CTRL.OutPrev_beta_1 + YZK_CTRL.pids.Kp_beta_1 * ( YZK_CTRL.Err_I_beta_1 - YZK_CTRL.prev_error_I_beta_1 ) \
    + YZK_CTRL.Out_beta_KI_1;

    if(YZK_CTRL.Out_beta_1 > YZK_CTRL.pids.OutLimit_1)       YZK_CTRL.Out_beta_1 = YZK_CTRL.pids.OutLimit_1;
    else if(YZK_CTRL.Out_beta_1 < - YZK_CTRL.pids.OutLimit_1) YZK_CTRL.Out_beta_1 = -YZK_CTRL.pids.OutLimit_1;

    YZK_CTRL.prev_error_I_beta_1 = YZK_CTRL.Err_I_beta_1;
    YZK_CTRL.OutPrev_beta_1 = YZK_CTRL.Out_beta_1;
    YZK_CTRL.CMD_U_beta_1 = YZK_CTRL.Out_beta_1;

    CTRL_1.o->cmd_uAB_to_inverter[1] = YZK_CTRL.CMD_U_beta_1;
    }
    {   /* dead-time feed-forward: only the voltage sent to the inverter changes */
        REAL iA = yzk_dtc_use_ref ? (CTRL_1.o->cmd_iAB[0] + YZK_CTRL.CMD_I_alpha_1) : CTRL_1.i->iAB[0];
        REAL iB = yzk_dtc_use_ref ? (CTRL_1.o->cmd_iAB[1] + YZK_CTRL.CMD_I_beta_1)  : CTRL_1.i->iAB[1];
        yzk_dtc_apply(0, iA, iB, CTRL_1.o->cmd_uAB_to_inverter, YZK_CTRL.pids.OutLimit_1);
    }
    YZK_CTRL.dc_bus_utilization_ratio_1 = DC_BUS_VOLTAGE_INVERSE_1 * sqrtf( YZK_CTRL.CMD_U_alpha_1
                                                                        * YZK_CTRL.CMD_U_alpha_1
                                                                        + YZK_CTRL.CMD_U_beta_1
                                                                        * YZK_CTRL.CMD_U_beta_1 );
    yzk_controlled_axes |= 1U;
}

void YZK_ControlAxis2(void){
    /* Update only axis 2 feedback, PI history and voltage outputs. */
    CTRL_2.s->cosT = yzk_control_cos;
    CTRL_2.s->sinT = yzk_control_sin;
    CTRL_2.o->cmd_iAB[0] = MT2A(CTRL_2.i->cmd_iDQ[0], CTRL_2.i->cmd_iDQ[1], CTRL_2.s->cosT, CTRL_2.s->sinT);
    CTRL_2.o->cmd_iAB[1] = MT2B(CTRL_2.i->cmd_iDQ[0], CTRL_2.i->cmd_iDQ[1], CTRL_2.s->cosT, CTRL_2.s->sinT);
    CTRL_2.i->iDQ[0] = AB2M(CTRL_2.i->iAB[0], CTRL_2.i->iAB[1], CTRL_2.s->cosT, CTRL_2.s->sinT);
    CTRL_2.i->iDQ[1] = AB2T(CTRL_2.i->iAB[0], CTRL_2.i->iAB[1], CTRL_2.s->cosT, CTRL_2.s->sinT);
    YZK_CTRL.Err_I_alpha_2 = CTRL_2.o->cmd_iAB[0] + YZK_CTRL.CMD_I_alpha_2 - CTRL_2.i->iAB[0];
    YZK_CTRL.Err_I_beta_2  = CTRL_2.o->cmd_iAB[1] + YZK_CTRL.CMD_I_beta_2 - CTRL_2.i->iAB[1];

    /* 电流环 */
    if (yzk_use_dual_frame_PI) {
        yzk_dual_frame_PI(&yzk_dfpi[1],
                          YZK_CTRL.Err_I_alpha_2, YZK_CTRL.Err_I_beta_2,
                          YZK_CTRL.pids.Kp_alpha_2, YZK_CTRL.pids.Kp_beta_2,
                          YZK_CTRL.pids.Ki_CODE_alpha_2, YZK_CTRL.pids.Ki_CODE_beta_2,
                          YZK_CTRL.pids.OutLimit_2,
                          YZK_CTRL.OutPrev_alpha_2, YZK_CTRL.OutPrev_beta_2,
                          &YZK_CTRL.Out_alpha_2, &YZK_CTRL.Out_beta_2,
                          &YZK_CTRL.Out_alpha_KI_2, &YZK_CTRL.Out_beta_KI_2);
        /* Keep the incremental-PI history valid for a bumpless switch back. */
        YZK_CTRL.prev_error_I_alpha_2 = YZK_CTRL.Err_I_alpha_2;
        YZK_CTRL.prev_error_I_beta_2  = YZK_CTRL.Err_I_beta_2;
        YZK_CTRL.OutPrev_alpha_2 = YZK_CTRL.Out_alpha_2;
        YZK_CTRL.OutPrev_beta_2  = YZK_CTRL.Out_beta_2;
        YZK_CTRL.CMD_U_alpha_2 = YZK_CTRL.Out_alpha_2;
        YZK_CTRL.CMD_U_beta_2  = YZK_CTRL.Out_beta_2;
        CTRL_2.o->cmd_uAB_to_inverter[0] = YZK_CTRL.CMD_U_alpha_2;
        CTRL_2.o->cmd_uAB_to_inverter[1] = YZK_CTRL.CMD_U_beta_2;
    } else {
    yzk_dfpi[1].active = FALSE;   /* re-seed when the dual-frame loop is re-enabled */
    YZK_CTRL.Out_alpha_KI_2 = YZK_CTRL.pids.Ki_CODE_alpha_2 * YZK_CTRL.Err_I_alpha_2;

    if(YZK_CTRL.Out_alpha_KI_2 > YZK_CTRL.pids.OutLimit_alphaKI_2)       YZK_CTRL.Out_alpha_KI_2 = YZK_CTRL.pids.OutLimit_alphaKI_2;
    else if(YZK_CTRL.Out_alpha_KI_2 < - YZK_CTRL.pids.OutLimit_alphaKI_2) YZK_CTRL.Out_alpha_KI_2 = -YZK_CTRL.pids.OutLimit_alphaKI_2;

    YZK_CTRL.Out_alpha_2 = YZK_CTRL.OutPrev_alpha_2 + YZK_CTRL.pids.Kp_alpha_2 * ( YZK_CTRL.Err_I_alpha_2 - YZK_CTRL.prev_error_I_alpha_2 ) \
    + YZK_CTRL.Out_alpha_KI_2;

    if(YZK_CTRL.Out_alpha_2 > YZK_CTRL.pids.OutLimit_2)       YZK_CTRL.Out_alpha_2 = YZK_CTRL.pids.OutLimit_2;
    else if(YZK_CTRL.Out_alpha_2 < - YZK_CTRL.pids.OutLimit_2) YZK_CTRL.Out_alpha_2 = -YZK_CTRL.pids.OutLimit_2;

    YZK_CTRL.prev_error_I_alpha_2 = YZK_CTRL.Err_I_alpha_2;
    YZK_CTRL.OutPrev_alpha_2 = YZK_CTRL.Out_alpha_2;
    YZK_CTRL.CMD_U_alpha_2 = YZK_CTRL.Out_alpha_2;

    CTRL_2.o->cmd_uAB_to_inverter[0] = YZK_CTRL.CMD_U_alpha_2;

    YZK_CTRL.Out_beta_KI_2 = YZK_CTRL.pids.Ki_CODE_beta_2 * YZK_CTRL.Err_I_beta_2;

    if(YZK_CTRL.Out_beta_KI_2 > YZK_CTRL.pids.OutLimit_betaKI_2)       YZK_CTRL.Out_beta_KI_2 = YZK_CTRL.pids.OutLimit_betaKI_2;
    else if(YZK_CTRL.Out_beta_KI_2 < - YZK_CTRL.pids.OutLimit_betaKI_2) YZK_CTRL.Out_beta_KI_2 = -YZK_CTRL.pids.OutLimit_betaKI_2;

    YZK_CTRL.Out_beta_2 = YZK_CTRL.OutPrev_beta_2 + YZK_CTRL.pids.Kp_beta_2 * ( YZK_CTRL.Err_I_beta_2 - YZK_CTRL.prev_error_I_beta_2 ) \
    + YZK_CTRL.Out_beta_KI_2;

    if(YZK_CTRL.Out_beta_2 > YZK_CTRL.pids.OutLimit_2)       YZK_CTRL.Out_beta_2 = YZK_CTRL.pids.OutLimit_2;
    else if(YZK_CTRL.Out_beta_2 < - YZK_CTRL.pids.OutLimit_2) YZK_CTRL.Out_beta_2 = -YZK_CTRL.pids.OutLimit_2;

    YZK_CTRL.prev_error_I_beta_2 = YZK_CTRL.Err_I_beta_2;
    YZK_CTRL.OutPrev_beta_2 = YZK_CTRL.Out_beta_2;
    YZK_CTRL.CMD_U_beta_2 = YZK_CTRL.Out_beta_2;

    CTRL_2.o->cmd_uAB_to_inverter[1] = YZK_CTRL.CMD_U_beta_2;
    }
    {   /* dead-time feed-forward: only the voltage sent to the inverter changes */
        REAL iA = yzk_dtc_use_ref ? (CTRL_2.o->cmd_iAB[0] + YZK_CTRL.CMD_I_alpha_2) : CTRL_2.i->iAB[0];
        REAL iB = yzk_dtc_use_ref ? (CTRL_2.o->cmd_iAB[1] + YZK_CTRL.CMD_I_beta_2)  : CTRL_2.i->iAB[1];
        yzk_dtc_apply(1, iA, iB, CTRL_2.o->cmd_uAB_to_inverter, YZK_CTRL.pids.OutLimit_2);
    }
    YZK_CTRL.dc_bus_utilization_ratio_2 = DC_BUS_VOLTAGE_INVERSE_2 * sqrtf( YZK_CTRL.CMD_U_alpha_2
                                                                        * YZK_CTRL.CMD_U_alpha_2
                                                                        + YZK_CTRL.CMD_U_beta_2
                                                                        * YZK_CTRL.CMD_U_beta_2 );
    yzk_controlled_axes |= 2U;
}

void YZK_EndControlPeriod(void){
    if (yzk_controlled_axes == 0) return;

    /* After PWM writes: active-axis feedback now belongs to the current period. */
    I_DQ[0] = -0.5 * (CTRL_2.i->iDQ[0] - CTRL_1.i->iDQ[0]);
    I_DQ[1] = -0.5 * (CTRL_2.i->iDQ[1] - CTRL_1.i->iDQ[1]);
    /* Command current expressed in the force (X/Y) frame, same mapping as the force path. */
    yzk_iab_to_force(YZK_CTRL.CMD_I_alpha_1, YZK_CTRL.CMD_I_beta_1, &CMD_I_x_1, &CMD_I_y_1);
    /* Preserve DAC mapping: I_x/I_y are command copies, not measured currents. */
    
    I_x = CMD_I_x_1;
    I_y = CMD_I_y_1;
    /* The generator handles completion/restart according to auto_restart. */

    if (yzk_ct_ran) {
        /* Mode 71 only: pair this period's command with this period's samples. */
        REAL i1[2], i2[2], u1[2], u2[2];
        i1[0] = CTRL_1.i->iAB[0];  i1[1] = CTRL_1.i->iAB[1];
        i2[0] = CTRL_2.i->iAB[0];  i2[1] = CTRL_2.i->iAB[1];
        u1[0] = YZK_CTRL.CMD_U_alpha_1;  u1[1] = YZK_CTRL.CMD_U_beta_1;
        u2[0] = YZK_CTRL.CMD_U_alpha_2;  u2[1] = YZK_CTRL.CMD_U_beta_2;
        YZK_CT_Analyze(CL_TS, i1, i2, u1, u2,
                       yzk_ct_saturated(u1[0], u1[1], YZK_CTRL.pids.OutLimit_1, YZK_CTRL.dc_bus_utilization_ratio_1),
                       yzk_ct_saturated(u2[0], u2[1], YZK_CTRL.pids.OutLimit_2, YZK_CTRL.dc_bus_utilization_ratio_2));
    }
}

// // IIR
void _IIR_lpf(biquad_t *f_out, REAL fs, REAL fc, REAL Q){
    REAL w0 = 2.0f * (REAL)M_PI * fc / fs;
    REAL cosw0 = cosf(w0);
    REAL sinw0 = sinf(w0);
    REAL alpha = sinw0 / (2.0f * Q);

    REAL b0 = (1.0f - cosw0) * 0.5f;
    REAL b1 = 1.0f - cosw0;
    REAL b2 = b0;
    REAL a0 = 1.0f + alpha;
    REAL a1 = -2.0f * cosw0;
    REAL a2 = 1.0f - alpha;

    // 归一化
    b0 /= a0; b1 /= a0; b2 /= a0;
    a1 /= a0; a2 /= a0;

    biquad_init(f_out, b0, b1, b2, a1, a2);
}

// REAL biq_X = 0.0;
// REAL biq_Y = 0.0;
REAL biquad_process(biquad_t *f, REAL x0) {
    // f->y0s = f->b0*x0 + f->b1*f->x1s + f->b2*f->x2s - f->a1*f->y1s - f->a2*f->y2s;
    // shift
    // f->x2s = f->x1s;
    // f->y2s = f->y1s;
    // f->y1s = f->y0s;
    // return f->y0s;
    REAL y = f->b0 * x0 + f->s1x;
    // f->x1s = x0;
    REAL s1_new = f->b1 * x0 - f->a1 * y + f->s2x;
    REAL s2_new = f->b2 * x0 - f->a2 * y;
    // write back
    f->s1x = s1_new;
    f->s2x = s2_new;
    return y;
}

void biquad_init(biquad_t *f, REAL b0, REAL b1, REAL b2, REAL a1, REAL a2) {
    f->b0 = b0; f->b1 = b1; f->b2 = b2;
    f->a1 = a1; f->a2 = a2;
    f->s1x = 0.0f; f->s2x = 0.0f;
}

void filters_init(void) {
    biquad_init(&YZK_CTRL.biq, LP0_b0, LP0_b1, LP0_b2, LP0_a1, LP0_a2);
    biquad_init(&YZK_CTRL.biq, LP1_b0, LP1_b1, LP1_b2, LP1_a1, LP1_a2);
}

/* 传感器三次拟合 暂时弃用*/
// REAL sensor_to_distance(REAL dis_input, double valid_min, double valid_max) {
    // REAL x = ((C3 * dis_input + C2) * dis_input + C1) * dis_input + C0;
    // sanity checks
    // if (!isfinite(x)) {
        // fallback
        // x = L_A * dis_input + L_B;
    // }
// 
    // If cubic gives an out-of-range result, clamp to valid range.
    // Optionally, you can fallback to linear if outside by large margin.
    // if (x < valid_min || x > valid_max) {
        // double xl = L_A * dis_input + L_B;
        // choose the one closer to the valid interval center
        // double mid = 0.5 * (valid_min + valid_max);
        // double d_cubic = (x < valid_min) ? (valid_min - x) : (x - valid_max);
        // double d_lin = fabs(xl - mid);
        // If linear seems reasonable, use it; otherwise clamp cubic
        // if (isfinite(xl) && d_lin < d_cubic*10.0) {
            // x = xl;
        // } else {
            // if (x < valid_min) x = valid_min;
            // if (x > valid_max) x = valid_max;
        // }
    // }
    // return x;
// }

// static inline float safe_atan2f(float y, float x, float last_angle) 
// {
//     if (isnanf(x) || isnanf(y)) return last_angle;
//     if (x == 0.0f && y == 0.0f) return last_angle; // 没有信息，返回上一值（或者 0）
//     return atan2f(y, x); // 返回 (-pi, pi]
// }

// static inline float wrap_to_pi(float a) {

//     float r = fmodf(a + M_PI, 2*M_PI);
//     if (r < 0.0f) r += 2*M_PI;
//     return r - M_PI;
// }

// /* 计算两个角度之间的最短差值，返回范围 (-pi, pi] */
// static inline float ang_diff(float to, float from) {
//     float d = to - from;
//     // 折叠到 (-pi, pi]
//     if (d <= -M_PI) d += 2*M_PI;
//     else if (d > M_PI) d -= 2*M_PI;
//     return d;
// }


/* ========================================================================
 *  电流轮廓生成器实现 (Current Profile Generator Implementation)
 * ========================================================================
 *  用途: 生成多层级的Id, Iq电流指令，用于电机测试
 *  
 *  工作原理:
 *  - 三层嵌套循环: Ix幅值 -> Id/Iq幅值 -> 角度
 *  - 在dq平面上画圆，每个圆由多个角度段组成
 *  - 每个角度段持续固定时间
 *  - 适合实时嵌入式系统，无需大数组存储
 * ======================================================================== */

void CurrentProfileGenerator_Init(CurrentProfileGenerator *gen,
                                   REAL *id_iq_amps, int num_idiq,
                                   REAL *ix_amps, int num_ix,
                                   REAL *iy_amps, int num_iy,
                                   int num_angles,
                                   int circles_per_amplitude,
                                   REAL platform_duration,
                                   int cycles_per_segment,
                                   REAL sample_time,
                                   REAL pause_duration,
                                   int auto_restart)
{
    int i;

    // 参数检查（确保不越界）
    if (num_idiq > MAX_IDIQ_AMPLITUDES) num_idiq = MAX_IDIQ_AMPLITUDES;
    if (num_ix   > MAX_IX_AMPLITUDES)   num_ix   = MAX_IX_AMPLITUDES;
    if (num_iy   > MAX_IX_AMPLITUDES)   num_iy   = MAX_IX_AMPLITUDES; // 可改为单独 MAX_IY_AMPLITUDES
    if (num_angles > MAX_ANGLE_SEGMENTS) num_angles = MAX_ANGLE_SEGMENTS;

    // 复制配置参数
    for (i = 0; i < num_idiq; i++) {
        gen->id_iq_amplitudes[i] = id_iq_amps[i];
    }
    for (i = 0; i < num_ix; i++) {
        gen->ix_amplitudes[i] = ix_amps[i];
    }
    for (i = 0; i < num_iy; i++) {
        gen->iy_amplitudes[i] = iy_amps[i];
    }

    gen->num_idiq_amplitudes = num_idiq;
    gen->num_ix_amplitudes   = num_ix;
    gen->num_iy_amplitudes   = num_iy;
    gen->num_angle_segments  = num_angles;
    gen->circles_per_amplitude = (circles_per_amplitude > 0) ? circles_per_amplitude : 1;  // 至少1圈
    gen->cycles_per_segment  = cycles_per_segment;
    gen->sample_time = sample_time;
    
    // 如果指定了周期数(>0)，则根据周期数计算持续时间；否则使用平台时间参数
    if (cycles_per_segment > 0) {
        gen->duration_per_segment = cycles_per_segment * sample_time;
    } else {
        gen->duration_per_segment = platform_duration;
    }
    
    gen->pause_duration = pause_duration;
    gen->auto_restart = auto_restart;

    // 初始化接入序列名称为空
    gen->sequence_name[0] = '\0';

    // 初始化状态
    gen->ix_index = 0;
    gen->iy_index = 0;
    gen->amp_index = 0;
    gen->circle_index = 0;
    gen->angle_index = 0;

    // 默认启用所有外层循环
    gen->enable_ix_loop = 1;
    gen->enable_iy_loop = 1;
    gen->segment_timer = 0.0;
    gen->pause_timer = 0.0;
    gen->is_pausing = 0;

    // 计算初始电流值 (第一个角度点: theta = 0)
    if (num_idiq > 0 && num_ix > 0 && num_iy > 0) {
        gen->current_id = gen->id_iq_amplitudes[0];  // cos(0) = 1
        gen->current_iq = 0.0;                        // sin(0) = 0
        gen->current_ix = gen->ix_amplitudes[0];
        gen->current_iy = gen->iy_amplitudes[0];
    } else {
        gen->current_id = 0.0;
        gen->current_iq = 0.0;
        gen->current_ix = 0.0;
        gen->current_iy = 0.0;
    }

    // 设置标志
    gen->is_initialized = 1;
    gen->is_running = 1;
    gen->is_completed = 0;
}

void CurrentProfileGenerator_Reset(CurrentProfileGenerator *gen)
{
    gen->ix_index = 0;
    gen->iy_index = 0;
    gen->amp_index = 0;
    gen->circle_index = 0;
    gen->angle_index = 0;
    gen->segment_timer = 0.0;
    gen->pause_timer = 0.0;
    gen->is_pausing = 0;

    // 重置到初始电流值
    if (gen->num_idiq_amplitudes > 0 && gen->num_ix_amplitudes > 0 && gen->num_iy_amplitudes > 0) {
        gen->current_id = gen->id_iq_amplitudes[0];
        gen->current_iq = 0.0;
        gen->current_ix = gen->ix_amplitudes[0];
        gen->current_iy = gen->iy_amplitudes[0];
    } else {
        gen->current_id = 0.0;
        gen->current_iq = 0.0;
        gen->current_ix = 0.0;
        gen->current_iy = 0.0;
    }

    gen->is_running = 1;
    gen->is_completed = 0;

    // 保持循环使能不变（不重置为默认，便于运行时切换后保持设置）
}

void CurrentProfileGenerator_SetLoopEnable(CurrentProfileGenerator *gen, int enable_ix, int enable_iy)
{
    gen->enable_ix_loop = enable_ix ? 1 : 0;
    gen->enable_iy_loop = enable_iy ? 1 : 0;
}

void CurrentProfileGenerator_Update(CurrentProfileGenerator *gen, 
                                     REAL *id_out, 
                                     REAL *iq_out,
                                     REAL *ix_out,   // 新增输出参数，用于返回当前 ix
                                     REAL *iy_out,   // 新增输出参数，用于返回当前 iy
                                     REAL *id_iq_amps, int num_idiq,
                                     REAL *ix_amps, int num_ix,
                                     REAL *iy_amps, int num_iy,
                                     const char *sequence_name,
                                     int rotation_direction)
{
    REAL theta;
    REAL amplitude;
    REAL *use_idiq = NULL;
    REAL *use_ix = NULL;
    REAL *use_iy = NULL;
    int use_num_idiq = 0;
    int use_num_ix = 0;
    int use_num_iy = 0;

    // 如果未初始化，返回零电流
    if (!gen->is_initialized) {
        if (id_out) *id_out = 0.0;
        if (iq_out) *iq_out = 0.0;
        if (ix_out) *ix_out = 0.0;
        if (iy_out) *iy_out = 0.0;
        return;
    }

    // 记录传入的序列名称（如果有提供）
    if (sequence_name && sequence_name[0]) {
        strncpy(gen->sequence_name, sequence_name, sizeof(gen->sequence_name)-1);
        gen->sequence_name[sizeof(gen->sequence_name)-1] = '\0';
    } else {
        gen->sequence_name[0] = '\0';
    }

    // 选择使用的幅值数组：优先使用传入的参数，否则使用生成器中存储的默认数组
    if (id_iq_amps != NULL && num_idiq > 0) {
        use_idiq = id_iq_amps;
        use_num_idiq = num_idiq;
    } else {
        use_idiq = gen->id_iq_amplitudes;
        use_num_idiq = gen->num_idiq_amplitudes;
    }
    if (ix_amps != NULL && num_ix > 0) {
        use_ix = ix_amps;
        use_num_ix = num_ix;
    } else {
        use_ix = gen->ix_amplitudes;
        use_num_ix = gen->num_ix_amplitudes;
    }
    if (iy_amps != NULL && num_iy > 0) {
        use_iy = iy_amps;
        use_num_iy = num_iy;
    } else {
        use_iy = gen->iy_amplitudes;
        use_num_iy = gen->num_iy_amplitudes;
    }

    // 处理暂停状态
    if (gen->is_pausing) {
        if (id_out) *id_out = 0.0;  // 暂停期间输出零电流
        if (iq_out) *iq_out = 0.0;
        if (ix_out) *ix_out = 0.0;
        if (iy_out) *iy_out = 0.0;

        // 更新暂停计时器
        gen->pause_timer += gen->sample_time;

        // 检查暂停时间是否结束
        if (gen->pause_timer >= gen->pause_duration) {
            gen->pause_timer = 0.0;
            gen->is_pausing = 0;

            // 根据auto_restart决定是否重新开始
            if (gen->auto_restart) {
                CurrentProfileGenerator_Reset(gen);  // 自动重启
            } else {
                gen->is_completed = 1;  // 标记为完成
                gen->is_running = 0;
            }
        }
        return;
    }

    // 如果已完成（非暂停状态），返回零电流
    if (gen->is_completed) {
        if (id_out) *id_out = 0.0;
        if (iq_out) *iq_out = 0.0;
        if (ix_out) *ix_out = 0.0;
        if (iy_out) *iy_out = 0.0;
        return;
    }

    // 如果手动暂停，返回当前值
    if (!gen->is_running) {
        if (id_out) *id_out = gen->current_id;
        if (iq_out) *iq_out = gen->current_iq;
        if (ix_out) *ix_out = gen->current_ix;
        if (iy_out) *iy_out = gen->current_iy;
        return;
    }

    // 输出当前电流值
    if (id_out) *id_out = gen->current_id;
    if (iq_out) *iq_out = gen->current_iq;
    if (ix_out) *ix_out = gen->current_ix;
    if (iy_out) *iy_out = gen->current_iy;

    // 更新时间
    gen->segment_timer += gen->sample_time;

    // 检查是否需要切换到下一个段
    if (gen->segment_timer >= gen->duration_per_segment) {
        gen->segment_timer = 0.0;
        gen->angle_index++;

        // 检查是否完成一圈
        if (gen->angle_index >= gen->num_angle_segments) {
            gen->angle_index = 0;
            gen->circle_index++;  // 完成一圈，圆周计数器加1

            // 检查是否完成当前幅值的所有圆周
                if (gen->circle_index >= gen->circles_per_amplitude) {
                gen->circle_index = 0;  // 重置圆周计数器
                gen->amp_index++;       // 切换到下一个幅值

                // 检查是否完成所有Id/Iq幅值
                if (gen->amp_index >= use_num_idiq) {
                    gen->amp_index = 0;

                    // 如果启用iy外层循环，先推进iy，否则直接作为下一层推动ix
                        if (gen->enable_iy_loop) {
                        gen->iy_index++;   // 先推进 iy（内层于 ix）

                        // 检查是否完成所有Iy幅值
                        if (gen->iy_index >= use_num_iy) {
                            gen->iy_index = 0;

                            // 如果启用ix外层循环，则推进ix；否则当iy完成且ix被禁用时视为序列完成
                            if (gen->enable_ix_loop) {
                                gen->ix_index++; // 然后推进 ix（最外层）

                                // 检查是否完成所有Ix幅值
                                if (gen->ix_index >= use_num_ix) {
                                    // 如果设置了暂停时间，进入暂停状态
                                    if (gen->pause_duration > 0.0) {
                                        gen->is_pausing = 1;
                                        gen->pause_timer = 0.0;
                                        gen->current_id = 0.0;
                                        gen->current_iq = 0.0;
                                        gen->current_ix = 0.0;
                                        gen->current_iy = 0.0;
                                    } else {
                                        // 没有暂停时间，直接完成
                                        gen->is_completed = 1;
                                        gen->is_running = 0;
                                        gen->current_id = 0.0;
                                        gen->current_iq = 0.0;
                                        gen->current_ix = 0.0;
                                        gen->current_iy = 0.0;
                                    }
                                    return;
                                }
                            } else {
                                // ix被禁用，视为完成整个序列
                                if (gen->pause_duration > 0.0) {
                                    gen->is_pausing = 1;
                                    gen->pause_timer = 0.0;
                                    gen->current_id = 0.0;
                                    gen->current_iq = 0.0;
                                    gen->current_ix = 0.0;
                                    gen->current_iy = 0.0;
                                } else {
                                    gen->is_completed = 1;
                                    gen->is_running = 0;
                                    gen->current_id = 0.0;
                                    gen->current_iq = 0.0;
                                    gen->current_ix = 0.0;
                                    gen->current_iy = 0.0;
                                }
                                return;
                            }
                        }
                    } else {
                        // iy被禁用，直接推进ix（如果启用），否则序列完成
                        if (gen->enable_ix_loop) {
                            gen->ix_index++; // 然后推进 ix（最外层）
                            if (gen->ix_index >= use_num_ix) {
                                if (gen->pause_duration > 0.0) {
                                    gen->is_pausing = 1;
                                    gen->pause_timer = 0.0;
                                    gen->current_id = 0.0;
                                    gen->current_iq = 0.0;
                                    gen->current_ix = 0.0;
                                    gen->current_iy = 0.0;
                                } else {
                                    gen->is_completed = 1;
                                    gen->is_running = 0;
                                    gen->current_id = 0.0;
                                    gen->current_iq = 0.0;
                                    gen->current_ix = 0.0;
                                    gen->current_iy = 0.0;
                                }
                                return;
                            }
                        } else {
                            // ix和iy都被禁用，序列完成
                            if (gen->pause_duration > 0.0) {
                                gen->is_pausing = 1;
                                gen->pause_timer = 0.0;
                                gen->current_id = 0.0;
                                gen->current_iq = 0.0;
                                gen->current_ix = 0.0;
                                gen->current_iy = 0.0;
                            } else {
                                gen->is_completed = 1;
                                gen->is_running = 0;
                                gen->current_id = 0.0;
                                gen->current_iq = 0.0;
                                gen->current_ix = 0.0;
                                gen->current_iy = 0.0;
                            }
                            return;
                        }
                    }
                }
            }
        }

        // 计算新的电流值
        // theta = 2*PI * angle_index / num_angle_segments
        theta = 6.28318530718 * (REAL)gen->angle_index / (REAL)gen->num_angle_segments * (REAL)((rotation_direction >= 0) ? 1 : -1);
        // 使用选定的幅值数组
        if (use_num_idiq > 0) {
            amplitude = use_idiq[gen->amp_index % use_num_idiq];
        } else {
            amplitude = 0.0;
        }

        // 在dq平面上的圆周投影
        gen->current_id = amplitude * cos(theta);
        gen->current_iq = amplitude * sin(theta);
        gen->current_ix = (use_num_ix > 0) ? use_ix[gen->ix_index % use_num_ix] : 0.0;
        gen->current_iy = (use_num_iy > 0) ? use_iy[gen->iy_index % use_num_iy] : 0.0;
    }
}

/**
 * @brief 检查生成器是否完成所有序列
 * 
 * @param gen 生成器结构指针
 * @return 1=已完成, 0=未完成
 */
int CurrentProfileGenerator_IsCompleted(CurrentProfileGenerator *gen)
{
    return gen->is_completed;
}

/* ======================================================================== 
 *  使用示例:
 * ========================================================================
 *  
 *  // 1. 定义生成器变量
 *  CurrentProfileGenerator my_gen;
 *  
 *  // 2. 定义测试幅值
 *  REAL id_iq_amps[] = {1.0, 2.0, 3.0};      // 三个圆的半径
 *  REAL ix_amps[] = {0.0, 0.0, 0.0};              // 三个Ix层级
 *  
 *  // 3. 初始化生成器 (方式一：使用平台时间)
 *  CurrentProfileGenerator_Init(&my_gen,
 *                                id_iq_amps, 3,     // 3个Id/Iq幅值
 *                                ix_amps, 3,        // 3个Ix幅值
 *                                8,                 // 8个角度段 (每45度)
 *                                3,                 // 每个幅值重复3圈 (增加测量可信度)
 *                                1.0,               // 每个平台停留1秒
 *                                0,                 // 不使用周期数（设为0）
 *                                0.0001,            // 10kHz采样
 *                                0.0,               // 无暂停
 *                                0);                // 不自动重启
 *  
 *  // 或方式二：使用周期数 (更精确控制)
 *  CurrentProfileGenerator_Init(&my_gen,
 *                                id_iq_amps, 3,     // 3个Id/Iq幅值
 *                                ix_amps, 3,        // 3个Ix幅值
 *                                8,                 // 8个角度段
 *                                3,                 // 每个幅值重复3圈
 *                                0.0,               // 平台时间（当cycles_per_segment>0时被忽略）
 *                                10000,             // 每段运行10000个周期
 *                                0.0001,            // 10kHz采样 (10000*0.0001=1秒)
 *                                0.0,               // 无暂停
 *                                0);                // 不自动重启
 *  
 *  // 4. 在控制循环中调用
 *  void ControlLoop_ISR(void) {
 *      REAL id_ref, iq_ref;
 *      
 *      // 更新并获取电流指令
 *      // 新签名: id_out, iq_out, ix_out, iy_out, id_iq_amps, num_idiq, ix_amps, num_ix, iy_amps, num_iy, sequence_name, rotation_direction
 *      CurrentProfileGenerator_Update(&my_gen, &id_ref, &iq_ref, NULL, NULL,
     *                                    my_gen.id_iq_amplitudes, my_gen.num_idiq_amplitudes,
     *                                    my_gen.ix_amplitudes, my_gen.num_ix_amplitudes,
     *                                    my_gen.iy_amplitudes, my_gen.num_iy_amplitudes,
     *                                    "idq", 1);
 *      
 *      // 使用id_ref和iq_ref进行电流控制
 *      // ...
 *      
 *      // 检查是否完成
 *      if (CurrentProfileGenerator_IsCompleted(&my_gen)) {
 *          // 测试完成，可以停止或重置
 *          CurrentProfileGenerator_Reset(&my_gen);  // 重新开始
 *      }
 *  }
 * 
 * ======================================================================== */
