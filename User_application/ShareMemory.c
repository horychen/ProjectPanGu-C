/*
 * ShareMemory.c
 *
 *  Created on: 2021閿熸枻鎷�1閿熸枻鎷�15閿熸枻鎷�
 *      Author: JIAHAO
 *///cpu2 CONNECTION

#include "All_Definition.h"

extern REAL vvvf_voltage;
extern REAL vvvf_frequency;
extern Uint32 position_count_CAN_ID0x01_fromCPU2;
extern Uint32 position_count_CAN_ID0x03_fromCPU2;
extern Uint32 position_count_SCI_hip_fromCPU2;
extern Uint32 position_count_SCI_shank_fromCPU2;
extern REAL CMD_I_x_1;
extern REAL I_x;
extern REAL CMD_I_y_1;
extern REAL I_y;
extern REAL I_DQ[2];
#if WHO_IS_USER == USER_YZK
/* simuser_yzk.c suspension position loop (DAC slots 70-77) */
extern REAL yzk_pos_ref_mm[2];
extern REAL yzk_pos_int_A[2];
extern int  yzk_pos_state;
extern int  yzk_pos_sat;
#endif

st_axis *Axis4DAC;
#if NUMBER_OF_DSP_CORES == 2

struct IPC_MEMORY_WRITE Write;
struct IPC_MEMORY_READ Read;
#pragma DATA_SECTION(Write, "SHARERAMGS1"); // GS1 is write
#pragma DATA_SECTION( Read, "SHARERAMGS0");


REAL angle_error_limiter(REAL angle_error){
    if(fabs(angle_error)>M_PI){
        angle_error -= sign(angle_error) * 2*M_PI;
    }
    return angle_error;
}



//extern REAL hall_sensor_read[3];
//extern int current_pole[3];
//extern REAL hall_qep_count;
//extern int count_magnet[3];
//extern REAL hall_theta_r_elec[3];
//extern REAL hall_theta_r_elec_incremental[3];
//extern REAL hall_theta_r_elec_local_absolute[3];
//extern REAL normalizer[3];
//extern REAL hall_rotating_direction;
//extern REAL eddy_displacement[2];
//extern REAL used_theta_d_elec;
extern REAL target_position_cnt;
extern long long sci_pos;
long int counter=0;
int bool_test_dac_sinusoidal = FALSE;

//extern REAL target_position_cnt = 5000;
//extern REAL KP = 0.05;
//extern REAL direction


void write_DAC_buffer(){
    if(use_first_set_three_phase==2){
        Axis4DAC = &Axis_2;
    }else{
        Axis4DAC = &Axis_1;
    }

    if(IPCRtoLFlagBusy(IPC_FLAG7) == 0){
        // wubo:鎴戠敤鐨勮繖濂楄澶嘾ac锛歞ac_watch鍦╠sp涓緭鍑篬-1,1]V,閫氳繃dac鏉垮瓙杈撳嚭[-3,3V]
        (*Axis4DAC).dac_watch[0] = Axis_1.iuvw[0]*0.2;
        (*Axis4DAC).dac_watch[1] = Axis_1.iuvw[1]*0.2;
        (*Axis4DAC).dac_watch[2] = Axis_1.iuvw[2]*0.2;
        (*Axis4DAC).dac_watch[3] = Axis_2.iuvw[3]*0.2;
        (*Axis4DAC).dac_watch[4] = Axis_2.iuvw[4]*0.2;
        (*Axis4DAC).dac_watch[5] = Axis_2.iuvw[5]*0.2;

        (*Axis4DAC).dac_watch[6] = (*CTRL).i->iAB[0]*0.25;      // +-6A ->0-3V
        (*Axis4DAC).dac_watch[7] = (*CTRL).i->iAB[1]*0.25;
        (*Axis4DAC).dac_watch[8] = (*CTRL).o->cmd_uAB[0]*0.125; // +-12V -> 0-3V
        (*Axis4DAC).dac_watch[9] = (*CTRL).o->cmd_uAB[1]*0.125;

        (*Axis4DAC).dac_watch[17] = (*CTRL).svgen2.Ta;
        (*Axis4DAC).dac_watch[18] = (*CTRL).svgen2.Tb;
        (*Axis4DAC).dac_watch[19] = (*CTRL).svgen2.Tc;
        (*Axis4DAC).dac_watch[20] = (*CTRL).s->omega_syn * ELEC_RAD_PER_SEC_2_RPM *0.002;


        /* Speed Loop Info */
        /* !!! Noticing PID_Speed only works when ENABLE_PWM_OUT !!! */
        (*Axis4DAC).dac_watch[21] = Axis_1.Pdebug->set_rpm_speed_command * 0.002; // 500RPM - 3V
        (*Axis4DAC).dac_watch[22] = Axis_1.pCTRL->i->varOmega * MECH_RAD_PER_SEC_2_RPM * 0.002;
        (*Axis4DAC).dac_watch[23] = PID_Speed->Err * MECH_RAD_PER_SEC_2_RPM * 0.002; // 500RPM - 3V
        (*Axis4DAC).dac_watch[24] = (PID_Speed->Ref - PID_Speed->Fbk) * MECH_RAD_PER_SEC_2_RPM * 0.002;

        /* D-Current Info */
        (*Axis4DAC).dac_watch[25] = (*CTRL).i->cmd_iDQ[0] * 0.1; // 0.6V -> 2A
        (*Axis4DAC).dac_watch[26] = (*CTRL).i->iDQ[0] * 0.1;
        (*Axis4DAC).dac_watch[27] = PID_iD->Err * 0.1;
        (*Axis4DAC).dac_watch[28] = (PID_iD->Ref - PID_iD->Fbk) * 0.1;

        /* Q-Current Info */
        (*Axis4DAC).dac_watch[29] = (*CTRL).i->cmd_iDQ[1] * 0.1; // 0.6V -> 2A
        (*Axis4DAC).dac_watch[30] = (*CTRL).i->iDQ[1] * 0.1;
        (*Axis4DAC).dac_watch[31] = PID_iQ->Err * 0.1;
        (*Axis4DAC).dac_watch[32] = PID_iQ->Out * 0.1;

        /* UDQ */
        (*Axis4DAC).dac_watch[33] = (*CTRL).o->cmd_uDQ[0] * 0.02;
        (*Axis4DAC).dac_watch[34] = (*CTRL).o->cmd_uDQ[1] * 0.02;
        (*Axis4DAC).dac_watch[35] = (*CTRL).i->iDQ[0] * 0.5;
        (*Axis4DAC).dac_watch[36] = (*CTRL).i->iDQ[1] * 0.5;
        (*Axis4DAC).dac_watch[37] = (*CTRL).i->iAB[0] * 0.5;

        /* Bezier */
        (*Axis4DAC).dac_watch[40] = (*CTRL).i->cmd_varOmega * MECH_RAD_PER_SEC_2_RPM * 0.002;
        (*Axis4DAC).dac_watch[41] = (*CTRL).i->varOmega     * MECH_RAD_PER_SEC_2_RPM * 0.002;
        (*Axis4DAC).dac_watch[42] = (*CTRL).i->cmd_iDQ[1] * 0.1; // range is 1/0.1 A
        (*Axis4DAC).dac_watch[43] = (*CTRL).i->iDQ[1]     * 0.1;
        (*Axis4DAC).dac_watch[44] = (*CTRL).o->dc_bus_utilization_ratio;
        (*Axis4DAC).dac_watch[45] = Axis_1.iuvw[0]*0.1;
        (*Axis4DAC).dac_watch[46] = Axis_1.iuvw[1]*0.1;
        (*Axis4DAC).dac_watch[47] = Axis_1.iuvw[2]*0.1;

        /* Sensor Coil */
        (*Axis4DAC).dac_watch[48] = Axis->place_sensor[0];
        (*Axis4DAC).dac_watch[49] = Axis->place_sensor[1];
        (*Axis4DAC).dac_watch[50] = Axis->place_sensor[2];
        (*Axis4DAC).dac_watch[51] = Axis->place_sensor[3];

        /* Marker */
        #if WHO_IS_USER == USER_BEZIER
            (*Axis4DAC).dac_watch[52] = d_sim.user.Mark_Sweeping_Freq_ThreeDB_Point;
        #endif
        (*Axis4DAC).dac_watch[53] = (*CTRL).s->Speed->I_Term * 0.1;
        (*Axis4DAC).dac_watch[54] = (*CTRL).s->iD->I_Term * 0.02;
        (*Axis4DAC).dac_watch[55] = (*CTRL).s->iQ->I_Term * 0.02;

        /* Miscellaneous */
        (*Axis4DAC).dac_watch[56] = CpuTimer_Delta * 1e-5; // 1 / 1e-5 = 100000 = 10W
        #if WHO_IS_USER == USER_BEZIER
            (*Axis4DAC).dac_watch[57] = d_sim.user.bezier_equivalent_Kp * 0.05; // maximum 20
        #endif
        /* Motor Speed ESO */
//        (*Axis4DAC).dac_watch[60] = OFSR.esoaf.xOmg * ELEC_RAD_PER_SEC_2_RPM * 0.002;
//        (*Axis4DAC).dac_watch[61] = OFSR.esoaf.xPos * 0.1; // -pi to pi

        (*Axis4DAC).dac_watch[62] = (*CTRL).o->cmd_uAB_to_inverter[0];
        (*Axis4DAC).dac_watch[63] = (*CTRL).o->cmd_uAB_to_inverter[1];
        
        /* From Sensor */
        (*Axis4DAC).dac_watch[70] = (*CTRL).enc->varOmega * MECH_RAD_PER_SEC_2_RPM * 0.002;

        /* Suspension control */
        (*Axis4DAC).dac_watch[70] = - YZK_CTRL.disFbk_X / 15;
        (*Axis4DAC).dac_watch[71] = YZK_CTRL.CMD_F_X / 200; //YZK_CTRL.disFbk_Y / 20;
        (*Axis4DAC).dac_watch[72] = YZK_CTRL.CMD_F_X_Kp / 200;
        (*Axis4DAC).dac_watch[73] = YZK_CTRL.CMD_F_X_Kd / 200;//YZK_CTRL.LPFs_y.de_Y / 100;
        // (*Axis4DAC).dac_watch[74] = CTRL->i->iAB[0] / 10;
        // (*Axis4DAC).dac_watch[75] = CTRL->i->iAB[1] / 10;//YZK_CTRL.CMD_F_Y / 100;
        // (*Axis4DAC).dac_watch[76] = YZK_CTRL.CMD_I_alpha / 10;//YZK_CTRL.CMD_F_X_Kp / 200;
        // (*Axis4DAC).dac_watch[77] = YZK_CTRL.CMD_I_beta / 10;//YZK_CTRL.CMD_F_X_Kd / 200;
        // (*Axis4DAC).dac_watch[74] = YZK_CTRL.disFbk_Y / 15;
        // (*Axis4DAC).dac_watch[75] = YZK_CTRL.CMD_F_Y / 200;
        // (*Axis4DAC).dac_watch[76] = YZK_CTRL.CMD_F_Y_Kp / 200;
        // (*Axis4DAC).dac_watch[77] = YZK_CTRL.CMD_F_Y_Kd / 200;
        // (*Axis4DAC).dac_watch[78] = YZK_CTRL.CMD_I_alpha / 10;
        // (*Axis4DAC).dac_watch[79] = YZK_CTRL.CMD_I_be                        ta / 10;
        #if WHO_IS_USER == USER_YZK
        /* ===== 悬浮起浮观测（2026-12-02），channels_preset = 16 -> DAC0..7 = slot 70..77 =====
         * 全部归一到 [-1, 1]（dac_watch ±1 -> DAC 板 ±3 V），不含实测电流。
         *   位移：mm / 0.4      -> 1 = 0.4 mm（±3 V = ±0.4 mm，7.5 mV/um；2026-12-03 由 0.3 改，±0.25 间隙+噪声曾超 ±1）
         *   力系电流：A  / 8         -> 1 = yzk_pos_imax_A（8 A），到 ±1 即限幅
         *   角度：    rad / pi       -> ±1 = ±180 deg
         *   状态：    state*0.25 + sat*0.1 -> 0 关, 0.25 斜坡, 0.5 运行, 0.75 跳闸；+0.1 = 力指令限幅中
         */
        (*Axis4DAC).dac_watch[70] = YZK_CTRL.disFbk_X     * (1.0 / 0.4);  // X 位移 (mm)，2026-12-03 代替 Y 参考斜坡（DAC4 噪声大）
        (*Axis4DAC).dac_watch[71] = YZK_CTRL.CMD_F_X      * (1.0 / 8.0);  // X 力指令 iF_x (A)
        (*Axis4DAC).dac_watch[72] = YZK_CTRL.CMD_F_Y      * (1.0 / 8.0);  // Y 力指令 iF_y (A)，稳态≈Iff
        (*Axis4DAC).dac_watch[73] = yzk_pos_int_A[1]      * (1.0 / 8.0);  // Y 积分项 (A)，重力前馈残差
        (*Axis4DAC).dac_watch[74] = YZK_CTRL.disFbk_X     * (1.0 / 0.4);  // X 位移 (mm)
        (*Axis4DAC).dac_watch[75] = YZK_CTRL.disFbk_Y     * (1.0 / 0.4);  // Y 位移 (mm)
        (*Axis4DAC).dac_watch[76] = YZK_CTRL.varTheta     * (1.0 / M_PI); // 电角度 θe（确认冻结/实时）
        (*Axis4DAC).dac_watch[77] = yzk_pos_state * 0.25 + yzk_pos_sat * 0.1; // 位置环状态，可做示波器触发
        #else
        /* Two axis test*/
        (*Axis4DAC).dac_watch[70] = YZK_CTRL.disFbk_Y * 4; //CTRL_1.i->iAB[0] * 0.25
        (*Axis4DAC).dac_watch[71] = I_DQ[0] / 6; //CTRL_1.i->iAB[1] * 0.25
        (*Axis4DAC).dac_watch[72] = CTRL_1.i->cmd_iDQ[1] / 6; //CTRL_2.i->iAB[0] * 0.25
        (*Axis4DAC).dac_watch[73] = I_DQ[1]  / 6; //CTRL_2.i->iAB[1] * 0.25
        (*Axis4DAC).dac_watch[74] = CTRL_1.i->iAB[0] * 0.25; //CMD_I_x_1 / 6;
        (*Axis4DAC).dac_watch[75] = CTRL_1.i->iAB[1] * 0.25; //I_x / 6;
        (*Axis4DAC).dac_watch[76] = CTRL_2.i->iAB[0] * 0.25; //CMD_I_y_1 / 6;
        (*Axis4DAC).dac_watch[77] = CTRL_2.i->iAB[1] * 0.25; //I_y / 6;
        #endif
        // (*Axis4DAC).dac_watch[84] = Axis->place_sensor[4] / 11;
        // (*Axis4DAC).dac_watch[85] = Axis->place_sensor[5] / 11;

//        these two are equivalent
//        *(*CTRL).s->Speed
//        *CTRL->s->Speed··

//        #if WHO_IS_USER == USER_WB
//            (*Axis4DAC).dac_watch[0] = 0;
//            (*Axis4DAC).dac_watch[1] = vb0;
//            (*Axis4DAC).dac_watch[2] = 0;
//            (*Axis4DAC).dac_watch[3] = 0;
//            (*Axis4DAC).dac_watch[4] = 0;
//            (*Axis4DAC).dac_watch[5] = 0;
//            (*Axis4DAC).dac_watch[6] = 0;
//            (*Axis4DAC).dac_watch[7] = 0;
//        #endif

        #if WHO_IS_USER == USER_WB

        #endif

        # if ENABLE_COMMISSIONING == TRUE
            (*Axis4DAC).dac_watch[66] = COMM.Js * 1e3;
            (*Axis4DAC).dac_watch[67] = COMM.current_command*0.2;
            (*Axis4DAC).dac_watch[68] = CTRL_1.s->iQ->Ref*0.1; /// 131072.0 ;
            (*Axis4DAC).dac_watch[69] = CTRL_1.s->iQ->Fbk*0.1; /// 131072.0 ;
        # endif


        #if WHO_IS_USER == USER_YZZ
            (*Axis4DAC).dac_watch[10] = FE.htz.psi_2_ampl*0.25;
            (*Axis4DAC).dac_watch[11] = FE.htz.psi_2_ampl_lpf*0.25;
            (*Axis4DAC).dac_watch[12] = FE.htz.psi_2[0]*0.25;
            (*Axis4DAC).dac_watch[13] = FE.htz.psi_2[1]*0.25;
            (*Axis4DAC).dac_watch[14] = FE.htz.theta_d*0.1;
            (*Axis4DAC).dac_watch[15] = FE.htz.u_offset[0]*2;
            (*Axis4DAC).dac_watch[16] = FE.htz.u_offset[1]*2;
            (*Axis4DAC).dac_watch[34] = FE.htz.sat_min_time[0]*100;
            (*Axis4DAC).dac_watch[35] = FE.htz.sat_min_time[1]*100;
            (*Axis4DAC).dac_watch[51] = AFE_USED.theta_d *0.1;
            (*Axis4DAC).dac_watch[58] = (*CTRL).motor->KE;
            (*Axis4DAC).dac_watch[59] = (*CTRL).motor->Lq * 100;
            (*Axis4DAC).dac_watch[61] = (*CTRL).motor->R *0.1;
            (*Axis4DAC).dac_watch[62] = FE.htz.theta_d*0.1;
//            (*Axis4DAC).dac_watch[63] = FE.clfe4PMSM.theta_d*0.1;
            (*Axis4DAC).dac_watch[64] = FE.AFEOE.psi_2[0]*0.25;
            (*Axis4DAC).dac_watch[65] = FE.AFEOE.psi_2[1]*0.25;
            (*Axis4DAC).dac_watch[66] = (*CTRL).motor->Lq;
            (*Axis4DAC).dac_watch[67] = (*CTRL).motor->R;
            (*Axis4DAC).dac_watch[68] = OBSV.theta_d*0.1;
//            (*Axis4DAC).dac_watch[69] = FE.Bernard.theta_d*0.1;
//            (*Axis4DAC).dac_watch[70] = FE.clfe4PMSM.psi_2[0] *0.25;
//            (*Axis4DAC).dac_watch[71] = FE.clfe4PMSM.psi_2[1] *0.25;
//            (*Axis4DAC).dac_watch[72] = FE.clfe4PMSM.theta_d * 0.1;
//            (*Axis4DAC).dac_watch[73] = FE.clfe4PMSM.theta_e * 0.1;
            (*Axis4DAC).dac_watch[74] = (*CTRL).i->theta_d_elec * 0.1;
//            (*Axis4DAC).dac_watch[75] = FE.Bernard.psi_2[0]*0.25;
//            (*Axis4DAC).dac_watch[76] = FE.Bernard.psi_2[1]*0.25;
//            (*Axis4DAC).dac_watch[77] = FE.Bernard.theta_e * 0.1;
            (*Axis4DAC).dac_watch[77] = OBSV.nsoaf.xOmg * ELEC_RAD_PER_SEC_2_RPM * 0.002;;
            (*Axis4DAC).dac_watch[78] = FE.AFEOE.theta_e * 0.1;
            (*Axis4DAC).dac_watch[79] = FE.AFEOE.theta_d*0.1;

        #endif

        #if WHO_IS_USER == USER_YZK
            // /* ===== 悬浮电流→力 测试观测量（2026-11-26）=====
            //  * 只用本用户空闲的槽位：10-16, 38, 39, 52, 57, 58-61, 64, 65, 78
            //  * 比例：电流 x0.25（与 dac_watch[6] 相同）；位移 mm x1.0；角度 rad / pi（+-pi -> +-1）
            //  * 预设：channels_preset = 17 电流跟踪，18 误差/母线利用率，19 力方向（位移+角度）
            //  */
            // /* 实测电流 iAB（定子 alpha-beta 坐标） */
            // (*Axis4DAC).dac_watch[10] = CTRL_1.i->iAB[0] * 0.25;
            // (*Axis4DAC).dac_watch[11] = CTRL_1.i->iAB[1] * 0.25;
            // (*Axis4DAC).dac_watch[12] = CTRL_2.i->iAB[0] * 0.25;
            // (*Axis4DAC).dac_watch[13] = CTRL_2.i->iAB[1] * 0.25;
            // /* 电流环总指令 = 转矩部分 cmd_iAB + 悬浮部分 CMD_I（即 Err_I 所用的参考） */
            // (*Axis4DAC).dac_watch[14] = (CTRL_1.o->cmd_iAB[0] + YZK_CTRL.CMD_I_alpha_1) * 0.25;
            // (*Axis4DAC).dac_watch[15] = (CTRL_1.o->cmd_iAB[1] + YZK_CTRL.CMD_I_beta_1 ) * 0.25;
            // (*Axis4DAC).dac_watch[16] = (CTRL_2.o->cmd_iAB[0] + YZK_CTRL.CMD_I_alpha_2) * 0.25;
            // (*Axis4DAC).dac_watch[38] = (CTRL_2.o->cmd_iAB[1] + YZK_CTRL.CMD_I_beta_2 ) * 0.25;
            // /* 电流误差 */
            // (*Axis4DAC).dac_watch[39] = YZK_CTRL.Err_I_alpha_1 * 0.25;
            // (*Axis4DAC).dac_watch[58] = YZK_CTRL.Err_I_beta_1  * 0.25;
            // (*Axis4DAC).dac_watch[59] = YZK_CTRL.Err_I_alpha_2 * 0.25;
            // (*Axis4DAC).dac_watch[60] = YZK_CTRL.Err_I_beta_2  * 0.25;
            // /* 母线电压利用率（接近 1 = 饱和） */
            // (*Axis4DAC).dac_watch[61] = YZK_CTRL.dc_bus_utilization_ratio_1;
            // (*Axis4DAC).dac_watch[64] = YZK_CTRL.dc_bus_utilization_ratio_2;
            // /* 径向位移（相对几何中心，mm） */
            // (*Axis4DAC).dac_watch[65] = YZK_CTRL.disFbk_X;
            // (*Axis4DAC).dac_watch[78] = YZK_CTRL.disFbk_Y;
            // /* 角度：机械角（椭圆估角，-pi..pi）与电角度 varTheta */
            // (*Axis4DAC).dac_watch[52] = YZK_CTRL.ellipse.theta_mech_rad * (1.0 / M_PI);
            // (*Axis4DAC).dac_watch[57] = YZK_CTRL.varTheta * (1.0 / M_PI);
        #endif


        
        // ZJL IMPEDENCE CONTROL
        // FOR LAOZHU change zero to the student ID
        #if WHO_IS_USER == 0
            (*Axis4DAC).dac_watch[53] = HIP_PREV_ANGLE;
            (*Axis4DAC).dac_watch[54] = SHANK_PREV_ANGLE;
            (*Axis4DAC).dac_watch[55] = IMPENDENCE_HIP_D_ANGULAR*0.1;
            (*Axis4DAC).dac_watch[56] = IMPENDENCE_SHANK_D_ANGULAR*0.1;
            (*Axis4DAC).dac_watch[57] = IQOUT_HIP*0.1;
            (*Axis4DAC).dac_watch[58] = IQOUT_SHANK*0.1;
            (*Axis4DAC).dac_watch[59] = position_count_SCI_hip_fromCPU2*1e-08;
            (*Axis4DAC).dac_watch[60] = position_count_SCI_shank_fromCPU2*1e-08;
        #endif

        if((*Axis4DAC).channels_preset==1){(*Axis4DAC).channels_preset=0;
            /* Speed Loop info with iQ current info */
            (*Axis4DAC).channels[0] = 21; // PID_Speed->Ref
            (*Axis4DAC).channels[1] = 22; // PID_Speed->Fbk
            (*Axis4DAC).channels[2] = 29; // PID_iQ->Ref
            (*Axis4DAC).channels[3] = 30; // PID_iQ->Fbk
            (*Axis4DAC).channels[4] = 23; // PID_Speed->Err
            (*Axis4DAC).channels[5] = 24; // PID_Speed->Ref - PID_Speed->Fbk
            (*Axis4DAC).channels[6] = 31; // PID_iQ->Err
            (*Axis4DAC).channels[7] = 32; // PID_iQ->Out
        }else if((*Axis4DAC).channels_preset==2){(*Axis4DAC).channels_preset=0;
            /* iD current and iQ current info */
            (*Axis4DAC).channels[0] = 25; // PID_iD->Ref
            (*Axis4DAC).channels[1] = 26; // PID_iD->Fbk
            (*Axis4DAC).channels[2] = 29; // PID_iQ->Ref
            (*Axis4DAC).channels[3] = 30; // PID_iQ->Fbk
            (*Axis4DAC).channels[4] = 44; // DC bus utilization
            (*Axis4DAC).channels[5] = 45; // iU
            (*Axis4DAC).channels[6] = 46; // iV
            (*Axis4DAC).channels[7] = 47; // iW
        }else if((*Axis4DAC).channels_preset==3){(*Axis4DAC).channels_preset=0;
            /* DAC offset tune */
            (*Axis4DAC).channels[0] = 29; // PID_iQ->Ref
            (*Axis4DAC).channels[1] = 30; // PID_iQ->Fbk
            (*Axis4DAC).channels[2] = 2; // 0
            (*Axis4DAC).channels[3] = 3; // 0
            (*Axis4DAC).channels[4] = 44; // DC bus utilization
            (*Axis4DAC).channels[5] = 45; // iU
            (*Axis4DAC).channels[6] = 46; // iW
            (*Axis4DAC).channels[7] = 47; // iV
        }else if((*Axis4DAC).channels_preset==4){(*Axis4DAC).channels_preset=0;
            /* uDQ given test */
            (*Axis4DAC).channels[0] = 33; // 0
            (*Axis4DAC).channels[1] = 34; // 0
            (*Axis4DAC).channels[2] = 35; // 0
            (*Axis4DAC).channels[3] = 36; // 0
            (*Axis4DAC).channels[4] = 37; // 0
            (*Axis4DAC).channels[5] = 5; // 0
            (*Axis4DAC).channels[6] = 6; // 0
            (*Axis4DAC).channels[7] = 7; // 0
        }else if((*Axis4DAC).channels_preset==5){(*Axis4DAC).channels_preset=0;
            /* Bezier */
            (*Axis4DAC).channels[0] = 40;
            (*Axis4DAC).channels[1] = 41;
            (*Axis4DAC).channels[2] = 42;
            (*Axis4DAC).channels[3] = 43;
            (*Axis4DAC).channels[4] = 44;
            (*Axis4DAC).channels[5] = 45;
            (*Axis4DAC).channels[6] = 46;
            (*Axis4DAC).channels[7] = 23; // PID->Speed->Err
        }else if((*Axis4DAC).channels_preset==6){(*Axis4DAC).channels_preset=0;
            /* Load Sweeping or Current Loop Sweeping */
            (*Axis4DAC).channels[0] = 29; // PID_iQ->Ref
            (*Axis4DAC).channels[1] = 30; // PID_iQ->Fbk
            (*Axis4DAC).channels[2] = 25; // PID_iD->Ref
            (*Axis4DAC).channels[3] = 26; // PID_iD->Fbk
            (*Axis4DAC).channels[4] = 44; // DC bus utilization
            (*Axis4DAC).channels[5] = 52; // iU
            (*Axis4DAC).channels[6] = 53; // iW
            (*Axis4DAC).channels[7] = 47; // iV
        }else if((*Axis4DAC).channels_preset==7){(*Axis4DAC).channels_preset=0;
            /* Sweeping with Marker */
            (*Axis4DAC).channels[0] = 40;
            (*Axis4DAC).channels[1] = 41;
            (*Axis4DAC).channels[2] = 42;
            (*Axis4DAC).channels[3] = 43;
            (*Axis4DAC).channels[4] = 44;
            (*Axis4DAC).channels[5] = 52; // -3db marker
            (*Axis4DAC).channels[6] = 52; // -3db marker
            (*Axis4DAC).channels[7] = 52; // -3db marker
        }else if((*Axis4DAC).channels_preset==8){(*Axis4DAC).channels_preset=0;
            /* Sweeping with Marker */
            (*Axis4DAC).channels[0] = 40; // PID_Speed->Ref
            (*Axis4DAC).channels[1] = 41; // PID_Speed->Fbk
            (*Axis4DAC).channels[2] = 29; // PID_iQ->Ref
            (*Axis4DAC).channels[3] = 30; // PID_iQ->Fbk
            (*Axis4DAC).channels[4] = 44; // DC bus utilization
            (*Axis4DAC).channels[5] = 52; // -3db marker
            (*Axis4DAC).channels[6] = 56; // CpuTimer_Delta
            (*Axis4DAC).channels[7] = 23; // PID_Speed->Err
        }else if((*Axis4DAC).channels_preset==9){(*Axis4DAC).channels_preset=0;
            /* With SPEED ESO */
            (*Axis4DAC).channels[0] = 40; // PID_Speed->Ref
            (*Axis4DAC).channels[1] = 70; // (*Axis4DAC).dac_watch[70] = (*CTRL).enc->varOmega * MECH_RAD_PER_SEC_2_RPM;
            (*Axis4DAC).channels[2] = 29; // PID_iQ->Ref
            (*Axis4DAC).channels[3] = 30; // PID_iQ->Fbk
            (*Axis4DAC).channels[4] = 44; // DC bus utilization
            (*Axis4DAC).channels[5] = 60; // OBSV.esoaf.xOmg * ELEC_RAD_PER_SEC_2_RPM * 0.002;
            (*Axis4DAC).channels[6] = 52; // -3db marker
            //(*Axis4DAC).channels[6] = 57; //        (*Axis4DAC).dac_watch[57] = d_sim.user.bezier_equivalent_Kp * 0.05; // maximum 20
            (*Axis4DAC).channels[7] = 23; // PID_Speed->Err
        }else if((*Axis4DAC).channels_preset==10){(*Axis4DAC).channels_preset=0;
            /* WCtuner Debug */
            (*Axis4DAC).channels[0] = 40; // PID_Speed->Ref
            (*Axis4DAC).channels[1] = 70; // (*Axis4DAC).dac_watch[70] = (*CTRL).enc->varOmega * MECH_RAD_PER_SEC_2_RPM;
            (*Axis4DAC).channels[2] = 29; // PID_iQ->Ref
            (*Axis4DAC).channels[3] = 30; // PID_iQ->Fbk
            // (*Axis4DAC).channels[4] = 44; // DC bus utilization
            (*Axis4DAC).channels[4] = 34; //         (*Axis4DAC).dac_watch[34] = (*CTRL).o->cmd_uDQ[1];
            (*Axis4DAC).channels[5] = 60; // OBSV.esoaf.xOmg * ELEC_RAD_PER_SEC_2_RPM * 0.002;
            // (*Axis4DAC).channels[6] = 52; // -3db marker
            (*Axis4DAC).channels[6] = 44; // DC bus utilization
            (*Axis4DAC).channels[7] = 23; // PID_Speed->Err
        }else if((*Axis4DAC).channels_preset==11){(*Axis4DAC).channels_preset=0;
            /* For Sensorless */
            (*Axis4DAC).channels[0] = 40; // (*CTRL).i->cmd_varOmega * MECH_RAD_PER_SEC_2_RPM * 0.002;
            (*Axis4DAC).channels[1] = 60; // OBSV.esoaf.xOmg * ELEC_RAD_PER_SEC_2_RPM * 0.002;
            (*Axis4DAC).channels[2] = 68; // OBSV.theta_d
            (*Axis4DAC).channels[3] = 79; // FE.no_sat.theta_d*0.1;
            (*Axis4DAC).channels[4] = 69; // FE.Bernard.theta_d*0.1
            (*Axis4DAC).channels[5] = 44; // DC bus utilization
            (*Axis4DAC).channels[6] = 77; // FE.Bernard.theta_e * 0.1
            (*Axis4DAC).channels[7] = 78; // FE.no_sat.theta_e * 0.1;
        }else if((*Axis4DAC).channels_preset==12){(*Axis4DAC).channels_preset=0;
            /* For Sensorless paramters */
            (*Axis4DAC).channels[0] = 59; // (*CTRL).motor->Lq
            (*Axis4DAC).channels[1] = 61; // (*CTRL).motor->R
            (*Axis4DAC).channels[2] = 68; // OBSV.theta_d
            (*Axis4DAC).channels[3] = 79; // FE.no_sat.theta_d*0.1;
            (*Axis4DAC).channels[4] = 69; // FE.Bernard.theta_d*0.1
            (*Axis4DAC).channels[5] = 58; // (*CTRL).motor->KE
            (*Axis4DAC).channels[6] = 62; // FE.htz.theta_d * 0.1
            (*Axis4DAC).channels[7] = 63; // FE.clfe4PMSM.theta_d * 0.1;
        }else if((*Axis4DAC).channels_preset==13){(*Axis4DAC).channels_preset=0;
            /* For Sensorless psi2 clfe htz */
            (*Axis4DAC).channels[0] = 12; // FE.htz.psi_2[0]
            (*Axis4DAC).channels[1] = 13; // FE.htz.psi_2[1]
            (*Axis4DAC).channels[2] = 62; // FE.htz.theta_d * 0.1
            (*Axis4DAC).channels[3] = 63; // FE.clfe4PMSM.theta_d * 0.1;
            (*Axis4DAC).channels[4] = 70; // FE.clfe4PMSM.psi_2[0]
            (*Axis4DAC).channels[5] = 71; // FE.clfe4PMSM.psi_2[1]
            (*Axis4DAC).channels[6] = 68; // OBSV.theta_d
            (*Axis4DAC).channels[7] = 69; // FE.Bernard.theta_d*0.1
        }else if((*Axis4DAC).channels_preset==14){(*Axis4DAC).channels_preset=0;
            /* For Sensorless psi2 bernard and no sat */
            (*Axis4DAC).channels[0] = 79; // FE.no_sat.theta_d*0.1;
            (*Axis4DAC).channels[1] = 69; // FE.Bernard.theta_d*0.1
            (*Axis4DAC).channels[2] = 68; // OBSV.theta_d
            (*Axis4DAC).channels[3] = 77; // FE.Bernard.theta_e * 0.1
            (*Axis4DAC).channels[4] = 75; // FE.Bernard.psi_2[0]
            (*Axis4DAC).channels[5] = 76; // FE.Bernard.psi_2[1]
            (*Axis4DAC).channels[6] = 64; // FE.no_sat.psi_2[0]
            (*Axis4DAC).channels[7] = 65; // FE.no_sat.psi_2[1]
        }else if((*Axis4DAC).channels_preset==15){(*Axis4DAC).channels_preset=0;
            /* For Sensorless psi2 AFEOE */
            (*Axis4DAC).channels[0] = 64; // FE.AFEOE.psi_2[0]
            (*Axis4DAC).channels[1] = 65; // FE.AFEOE.psi_2[1]
            (*Axis4DAC).channels[2] = 79; // FE.AFEOE.theta_d * 0.1
            (*Axis4DAC).channels[3] = 68; // Speed->Ref
            (*Axis4DAC).channels[4] = 40; // Speed->Fbk
            (*Axis4DAC).channels[5] = 77; // OBSV.nsoaf.xOmg
            (*Axis4DAC).channels[6] = 41; // OBSV.theta_d
            (*Axis4DAC).channels[7] = 51; // AFE_USED.theta_d *0.1
        }else if((*Axis4DAC).channels_preset==16){(*Axis4DAC).channels_preset=0;
        /* For suspension PD control (YZK 2026-12-03: 70 X(was Yref) 71 FX 72 FY 73 Y-int 74 X 75 Y 76 θe 77 state) */
            (*Axis4DAC).channels[0] = 70;// 70; 78 for test square wave
            (*Axis4DAC).channels[1] = 71; // 71; 
            (*Axis4DAC).channels[2] = 72; 
            (*Axis4DAC).channels[3] = 73; 
            (*Axis4DAC).channels[4] = 74; 
            (*Axis4DAC).channels[5] = 75; 
            (*Axis4DAC).channels[6] = 76; 
            (*Axis4DAC).channels[7] = 77; 
        }else if((*Axis4DAC).channels_preset==17){(*Axis4DAC).channels_preset=0;
        /* YZK suspension: current tracking, both inverters */
            (*Axis4DAC).channels[0] = 14; // ref  alpha_1
            (*Axis4DAC).channels[1] = 10; // iAB  alpha_1
            (*Axis4DAC).channels[2] = 15; // ref  beta_1
            (*Axis4DAC).channels[3] = 11; // iAB  beta_1
            (*Axis4DAC).channels[4] = 16; // ref  alpha_2
            (*Axis4DAC).channels[5] = 12; // iAB  alpha_2
            (*Axis4DAC).channels[6] = 38; // ref  beta_2
            (*Axis4DAC).channels[7] = 13; // iAB  beta_2
        }else if((*Axis4DAC).channels_preset==18){(*Axis4DAC).channels_preset=0;
        /* YZK suspension: current error and voltage saturation */
            (*Axis4DAC).channels[0] = 39; // Err_I_alpha_1
            (*Axis4DAC).channels[1] = 58; // Err_I_beta_1
            (*Axis4DAC).channels[2] = 59; // Err_I_alpha_2
            (*Axis4DAC).channels[3] = 60; // Err_I_beta_2
            (*Axis4DAC).channels[4] = 61; // dc_bus_utilization_ratio_1
            (*Axis4DAC).channels[5] = 64; // dc_bus_utilization_ratio_2
            (*Axis4DAC).channels[6] = 10; // iAB alpha_1
            (*Axis4DAC).channels[7] = 12; // iAB alpha_2
        }else if((*Axis4DAC).channels_preset==19){(*Axis4DAC).channels_preset=0;
        /* YZK suspension: force direction (current -> displacement, with angle) */
            (*Axis4DAC).channels[0] = 65; // disFbk_X (mm)
            (*Axis4DAC).channels[1] = 78; // disFbk_Y (mm)
            (*Axis4DAC).channels[2] = 52; // ellipse.theta_mech_rad / pi
            (*Axis4DAC).channels[3] = 57; // varTheta / pi
            (*Axis4DAC).channels[4] = 10; // iAB alpha_1
            (*Axis4DAC).channels[5] = 11; // iAB beta_1
            (*Axis4DAC).channels[6] = 12; // iAB alpha_2
            (*Axis4DAC).channels[7] = 13; // iAB beta_2
        }

        if(IPCRtoLFlagBusy(IPC_FLAG7) == 0){
            // 閿熸枻鎷烽�氶敓鏂ゆ嫹DAC閿熸枻鎷烽敓鏂ゆ嫹閿熸枻鎷烽敓鏂ゆ嫹钖烽敓锟�(*Axis4DAC).channels閿熸枻鎷烽敓鏂ゆ嫹閿熸枻鎷风‘閿熸枻鎷烽敓鏂ゆ嫹閿熸枻鎷烽敓鏂ゆ嫹閿熸枻鎷烽敓鍙拷(*Axis4DAC).dac_watch閿熸枻鎷烽敓鏂ゆ嫹閿熷彨鐨勬唻鎷烽敓鏂ゆ嫹閿熸枻鎷�

            Write.dac_buffer[0] = (*Axis4DAC).dac_watch[(*Axis4DAC).channels[0]] + (*Axis4DAC).dac_offset[0];
            Write.dac_buffer[1] = (*Axis4DAC).dac_watch[(*Axis4DAC).channels[1]] + (*Axis4DAC).dac_offset[1];
            Write.dac_buffer[2] = (*Axis4DAC).dac_watch[(*Axis4DAC).channels[2]] + (*Axis4DAC).dac_offset[2];
            Write.dac_buffer[3] = (*Axis4DAC).dac_watch[(*Axis4DAC).channels[3]] + (*Axis4DAC).dac_offset[3];
            Write.dac_buffer[4] = (*Axis4DAC).dac_watch[(*Axis4DAC).channels[4]] + (*Axis4DAC).dac_offset[4];
            Write.dac_buffer[5] = (*Axis4DAC).dac_watch[(*Axis4DAC).channels[5]] + (*Axis4DAC).dac_offset[5];
            Write.dac_buffer[6] = (*Axis4DAC).dac_watch[(*Axis4DAC).channels[6]] + (*Axis4DAC).dac_offset[6];
            Write.dac_buffer[7] = (*Axis4DAC).dac_watch[(*Axis4DAC).channels[7]] + (*Axis4DAC).dac_offset[7];

            if(bool_test_dac_sinusoidal == TRUE){
                Write.dac_buffer[0] = sin(CL_TS*counter);
                Write.dac_buffer[1] = cos(CL_TS*counter);
                Write.dac_buffer[2] = sin(CL_TS*counter);
                Write.dac_buffer[3] = cos(CL_TS*counter);
                Write.dac_buffer[4] = sin(CL_TS*counter);
                Write.dac_buffer[5] = cos(CL_TS*counter);
                Write.dac_buffer[6] = sin(CL_TS*counter);
                Write.dac_buffer[7] = cos(CL_TS*counter);
            }

        ////    Write.dac_buffer[0] = AdcaResultRegs.ADCRESULT3 * 0.000244140625;
        ////    Write.dac_buffer[1] = AdccResultRegs.ADCRESULT2 * 0.000244140625;
        //    Write.dac_buffer[2] = AdcaResultRegs.ADCRESULT1 * 0.000244140625; //VSO3
        ////    Write.dac_buffer[3] = AdccResultRegs.ADCRESULT4 * 0.000244140625;
        ////    Write.dac_buffer[4] = AdccResultRegs.ADCRESULT5 * 0.000244140625;
        ////    Write.dac_buffer[5] = AdccResultRegs.ADCRESULT5 * 0.000244140625;
        //    Write.dac_buffer[6] = AdccResultRegs.ADCRESULT5 * 0.000244140625;
        ////    Write.dac_buffer[7] = AdccResultRegs.ADCRESULT2 * 0.000244140625;

        //    Write.dac_buffer[0] = (*Axis4DAC).iuvw[0];
        //    Write.dac_buffer[1] = (*Axis4DAC).iuvw[1];
        //    Write.dac_buffer[2] = (*Axis4DAC).iuvw[2];
        //    Write.dac_buffer[3] = (*Axis4DAC).iuvw[0];
        //    Write.dac_buffer[4] = (*Axis4DAC).iuvw[1];
        //    Write.dac_buffer[5] = (*Axis4DAC).iuvw[2];
        //    Write.dac_buffer[6] = (*Axis4DAC).iuvw[0];
        //    Write.dac_buffer[7] = (*Axis4DAC).iuvw[1];
            counter += 1;

            (*Axis4DAC).dac_time += CL_TS;
            /* for DAC test */
//            Write.dac_buffer[0] = sin(CL_TS*counter);
//            Write.dac_buffer[1] = cos(CL_TS*counter);
//            Write.dac_buffer[2] = sin(CL_TS*counter);
//            Write.dac_buffer[3] = cos(CL_TS*counter);
//            Write.dac_buffer[4] = sin(CL_TS*counter);
//            Write.dac_buffer[5] = cos(CL_TS*counter);
//            Write.dac_buffer[6] = sin(CL_TS*counter);
//            Write.dac_buffer[7] = cos(CL_TS*counter);



            if(((*Axis4DAC).dac_time)<3){
                (*Axis4DAC).dac_offset[0] = 0.0045;
                (*Axis4DAC).dac_offset[1] = 0.004;
                (*Axis4DAC).dac_offset[2] = 0.0055;
                (*Axis4DAC).dac_offset[3] = 0.0035;
                (*Axis4DAC).dac_offset[4] = 0.003;
                (*Axis4DAC).dac_offset[5] =-0.0045;
                (*Axis4DAC).dac_offset[6] = 0.002;
                (*Axis4DAC).dac_offset[7] =-0.001;
                #if Load_Sweeping_DAC
                    (*Axis4DAC).dac_offset[0] = 0.0;
                    (*Axis4DAC).dac_offset[1] = 0.0;
                #endif
                Write.dac_buffer[0] = (*Axis4DAC).dac_offset[0];
                Write.dac_buffer[1] = (*Axis4DAC).dac_offset[1];
                Write.dac_buffer[2] = (*Axis4DAC).dac_offset[2];
                Write.dac_buffer[3] = (*Axis4DAC).dac_offset[3];
                Write.dac_buffer[4] = (*Axis4DAC).dac_offset[4];
                Write.dac_buffer[5] = (*Axis4DAC).dac_offset[5];
                Write.dac_buffer[6] = (*Axis4DAC).dac_offset[6];
                Write.dac_buffer[7] = (*Axis4DAC).dac_offset[7];
            }
            IPCLtoRFlagSet(IPC_FLAG7);
        }
    }

#elif NUMBER_OF_DSP_CORES == 1

    float temp = 0.0;
    void single_core_dac(){
        (*Axis4DAC).dac_time += CL_TS;
        (*Axis4DAC).DAC_MAX5307_FLAG++;

        temp = sin((*Axis4DAC).dac_time);
        DAC_MAX5307(1, temp ); //71us 10khz
        DAC_MAX5307(2, temp  ); //71us 10khz
        DAC_MAX5307(3, temp  ); //71us 10khz
        DAC_MAX5307(4, temp  ); //71us 10khz
        DAC_MAX5307(5, temp  ); //71us 10khz
        DAC_MAX5307(6, temp  ); //71us 10khz
        DAC_MAX5307(7, temp  ); //71us 10khz
        DAC_MAX5307(8, temp  ); //71us 10khz
    }

    //    void single_core_dac(){
    //        (*Axis4DAC).dac_time += CL_TS;
    //        (*Axis4DAC).DAC_MAX5307_FLAG++;
    //
    //
    //
    //        if ((*Axis4DAC).DAC_MAX5307_FLAG==1)
    //        {
    //            DAC_MAX5307(1, sin(CL_TS*(*Axis4DAC).dac_time) ); //71us 10khz
    //        }
    //        if ((*Axis4DAC).DAC_MAX5307_FLAG==2)
    //        {
    //            DAC_MAX5307(2, sin(CL_TS*(*Axis4DAC).dac_time) ); //71us 10khz
    //        }
    //        if ((*Axis4DAC).DAC_MAX5307_FLAG==3)
    //        {
    //            DAC_MAX5307(3, sin(CL_TS*(*Axis4DAC).dac_time) ); //71us 10khz
    //        }
    //        if ((*Axis4DAC).DAC_MAX5307_FLAG==4)
    //        {
    //            DAC_MAX5307(4, sin(CL_TS*(*Axis4DAC).dac_time) ); //71us 10khz
    //            (*Axis4DAC).DAC_MAX5307_FLAG = 1;
    //        }
    //
    //
    //
    //        if ((*Axis4DAC).DAC_MAX5307_FLAG==5)
    //        {
    //            DAC_MAX5307(5, sin(CL_TS*(*Axis4DAC).dac_time) ); //71us 10khz
    //        }
    //        if ((*Axis4DAC).DAC_MAX5307_FLAG==6)
    //        {
    //            DAC_MAX5307(6, sin(CL_TS*(*Axis4DAC).dac_time) ); //71us 10khz
    //            //(*Axis4DAC).DAC_MAX5307_FLAG=2;//4 means from 3 to 6;
    //        }
    //        if ((*Axis4DAC).DAC_MAX5307_FLAG==7)
    //        {
    //            DAC_MAX5307(7, sin(CL_TS*(*Axis4DAC).dac_time) ); //71us 10khz
    //        }
    //        if ((*Axis4DAC).DAC_MAX5307_FLAG==8)
    //        {
    //            DAC_MAX5307(8, sin(CL_TS*(*Axis4DAC).dac_time) ); //71us 10khz
    //            (*Axis4DAC).DAC_MAX5307_FLAG = 1;
    //        }
    //    }
#endif
}

