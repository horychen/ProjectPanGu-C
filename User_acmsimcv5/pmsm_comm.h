#ifndef PMSM_COMMISSIONING_H
#define PMSM_COMMISSIONING_H

#if ENABLE_COMMISSIONING || WHO_IS_USER == USER_WB

#define COMM_IV_SIZE_R1 200 // 300
#define COMM_IV_SIZE_L1 30
struct CommissioningDataStruct{

    int bool_comm_status;

    REAL timebase;
    int32 counterEntered;
    int16 i;

    REAL R;
    REAL L;
    REAL R3;
    REAL L3;
    REAL KE;
    REAL Js; // shaft inertia

    // R
    REAL current_command;
    REAL current_sum;
    REAL voltage_sum;
    int32 counterSS;
    int16 bool_collecting;
    REAL i_phase_data_R1[COMM_IV_SIZE_R1];
    REAL v_phase_data_R1[COMM_IV_SIZE_R1];
    REAL i_data_L1[COMM_IV_SIZE_L1];
    REAL t_data_L1[COMM_IV_SIZE_L1];
    REAL inverter_voltage_drop;

    // L
    REAL last_voltage_command;
    REAL id_prev;
    REAL iq_prev;

    // Js
    int16 number_of_repeats_Js;

    // R excitation along a chosen phase (COMM_resistanceId_v2)
    REAL iq_data_R1[COMM_IV_SIZE_R1]; // open (quadrature) axis current per step, same 0.866 scale as i_phase_data_R1
    REAL kq;                          // slope d(iq)/d(i_excited) over the high-current points

    // L step (COMM_inductanceId), raw alpha-beta amplitude (= phase-k current), NOT x0.866
    REAL iq_data_L1[COMM_IV_SIZE_L1]; // open-axis current during the step (i_data_L1 = excited-axis current)
};
extern struct CommissioningDataStruct COMM;
extern int16 bool_single_phase_excitation;

/* Per-phase resistance from three excitations (persist across runs, NOT cleared by init_COMM) */
extern int16 comm_excite_phase;     // 0: excite along A (0 deg), 1: B (120 deg), 2: C (240 deg)
extern REAL  comm_R_eq[3];          // COMM.R of the run with excitation k = 2/3*(Rk + Rm||Rn)
extern REAL  comm_drop[3];          // COMM.inverter_voltage_drop of run k
extern REAL  comm_kq[3];            // COMM.kq of run k
extern REAL  comm_ratio_nm[3];      // measured Rn/Rm from kq (m=k+1, n=k+2)
extern int16 comm_done_mask;        // bit k set when run k finished; 7 = all three done
extern REAL  comm_R_phase[3];       // solved Ra, Rb, Rc (valid when comm_done_mask==7)
extern REAL  comm_ratio_pred[3];    // Rn/Rm predicted by comm_R_phase, compare with comm_ratio_nm

/* Inductance step test along phase k (G.flag_do_inverter_characteristics=0 path: v1 R -> step L).
   Persist across runs, NOT cleared by init_COMM. Run k = comm_excite_phase. */
extern REAL  comm_L_step_ratio;     // step dU = ratio * bias voltage (original code = 1.0)
extern REAL  comm_L_dU[3];          // applied step voltage along phase-k axis [V]
extern REAL  comm_L_I0[3];          // bias current on the excited axis before the step [A]
extern REAL  comm_L_eff[3];         // 1/Gamma_kk: inductance seen along phase-k axis [H]
extern REAL  comm_L_Rfit[3];        // resistance fitted from the same step [Ohm] (sanity check)
extern REAL  comm_L_a[3];           // Gamma_ok/Gamma_kk: open-axis current per excited-axis current (inductive part)
extern REAL  comm_L_pos0[3][2];     // YZK disFbk_X/Y [mm] at step start
extern REAL  comm_L_pos1[3][2];     // YZK disFbk_X/Y [mm] at step end
extern REAL  comm_L_theta_deg[3];   // YZK ellipse mechanical angle [deg] at step start
extern REAL  comm_L_i_save[3][COMM_IV_SIZE_L1];  // copy of COMM.i_data_L1 of run k (excited axis, A), sample period CL_TS
extern REAL  comm_L_io_save[3][COMM_IV_SIZE_L1]; // copy of COMM.iq_data_L1 of run k (open axis, A)
extern int16 comm_L_done_mask;      // bit k set when run k finished; 7 = all three done
/* valid when comm_L_done_mask==7: alpha-beta inductance matrix L = Gamma^-1, Gamma = g0*I + g2*[cos2phi sin2phi; sin2phi -cos2phi] */
extern REAL  comm_L_mat[2][2];      // [H] in alpha-beta
extern REAL  comm_L_mean;           // (Lmax+Lmin)/2 [H]
extern REAL  comm_L_max;            // [H]
extern REAL  comm_L_min;            // [H]
extern REAL  comm_L_aniso;          // (Lmax-Lmin)/(Lmax+Lmin)
extern REAL  comm_L_axis_min_deg;   // alpha-beta angle of the Lmin axis [deg, electrical, 0..180)
extern REAL  comm_L_resid;          // rms misfit of the 6 equations / g0 (consistency of the 3 runs)

void COMM_PI_tuning(REAL LL, REAL RR, REAL BW_current, REAL delta, REAL JJ, REAL KE, REAL npp);

void init_COMM();
void COMM_resistanceId(REAL id_fb, REAL iq_fb);

void COMM_inductanceId(REAL id_fb, REAL iq_fb);
void COMM_inductanceId_stepK(REAL id_fb, REAL iq_fb);
void COMM_inductanceId_ver2(REAL id_fb, REAL iq_fb);
void COMM_inductanceId_ver3(REAL id_fb, REAL iq_fb);

void COMM_PMFluxId(REAL id_fb, REAL iq_fb, REAL omg_elec_fb);

void COMM_inertiaId(REAL id_fb, REAL iq_fb, REAL cosPark, REAL sinPark, REAL omg_elec_fb);
void COMM_end(REAL id_fb, REAL iq_fb);

// Main Procedure
#define USING_OLD_COMM FALSE
void StepByStepCommissioning();
void StepByStepCommissioning_NEW_WB();
void StepbyStepCommissioning_OLD();

#endif
#endif
