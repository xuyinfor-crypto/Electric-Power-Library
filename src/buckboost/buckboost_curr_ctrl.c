/*
 * 模块：BuckBoost 电流环控制
 * 设计目的：电感电流闭环控制，生成 PWM 电压指令和占空比。
 * 设计原理：PI 电流调节 + Vo 前馈 + L*dIref/dt 微分前馈，再除以 Vin 得占空比。
 * 设计要点：含 Vin 除零保护和占空比限幅。
 * 输入：p_curr_ctrl->input（vin_pu, vo_pu, il_pu, iref_pu）。
 * 输出：p_curr_ctrl->output（duty, vpwm_pu, vin_fault）。
 * 输出给谁用：电压环读取占空比和故障标志。
 */
#include "buckboost_curr_ctrl.h"

void BuckBoost_Curr_Ctrl_Init(BUCKBOOST_CURR_CTRL_T *p_curr_ctrl)
{
    if(p_curr_ctrl == 0) {
        return;
    }

    p_curr_ctrl->input.i16_vin_pu  = 0;
    p_curr_ctrl->input.i16_vo_pu   = 0;
    p_curr_ctrl->input.i16_il_pu   = 0;
    p_curr_ctrl->input.i16_iref_pu = 0;

    Pi_Pu_Init(&p_curr_ctrl->inter.pi);
    p_curr_ctrl->inter.i16_iref_prev = 0;
    p_curr_ctrl->inter.i16_dIref     = 0;
    p_curr_ctrl->inter.i16_vpwm_pu   = 0;
    p_curr_ctrl->inter.ui8_first_run = 1;

    p_curr_ctrl->output.ui16_duty      = 0;
    p_curr_ctrl->output.i16_vpwm_pu    = 0;
    p_curr_ctrl->output.ui16_vin_fault = 0;

    p_curr_ctrl->config.pi_cfg.i16_kp      = 0;
    p_curr_ctrl->config.pi_cfg.i16_ki      = 0;
    p_curr_ctrl->config.pi_cfg.i16_kc      = 0;
    p_curr_ctrl->config.pi_cfg.i16_out_max = Q12_ONE;
    p_curr_ctrl->config.pi_cfg.i16_out_min = -Q12_ONE;

    p_curr_ctrl->config.i16_l_pu      = 0;
    p_curr_ctrl->config.i16_vout_max  = Q12_ONE;
    p_curr_ctrl->config.i16_vout_min  = -Q12_ONE;
    p_curr_ctrl->config.ui16_duty_max = (uint16_t)Q12_ONE;
    p_curr_ctrl->config.ui16_duty_min = 0;
}

void BuckBoost_Curr_Ctrl_Run(BUCKBOOST_CURR_CTRL_T *p_curr_ctrl)
{
    int32_t i32_vpwm;
    int32_t i32_duty_q12;

    if(p_curr_ctrl == 0) {
        return;
    }

    /* 1. 写入 PI 参考和反馈 */
    p_curr_ctrl->inter.pi.input.i16_ref = p_curr_ctrl->input.i16_iref_pu;
    p_curr_ctrl->inter.pi.input.i16_fdb = p_curr_ctrl->input.i16_il_pu;

    /* 2. PI 计算 */
    Pi_Pu_Calc(&p_curr_ctrl->inter.pi);

    /* 3. 计算 dIref = iref[k] - iref[k-1] */
    /* 首周期跳过微分前馈，避免 iref_prev=0 产生脉冲 */
    if(p_curr_ctrl->inter.ui8_first_run) {
        p_curr_ctrl->inter.i16_dIref = 0;
        p_curr_ctrl->inter.ui8_first_run = 0;
    } else {
        p_curr_ctrl->inter.i16_dIref = p_curr_ctrl->input.i16_iref_pu
                                     - p_curr_ctrl->inter.i16_iref_prev;
    }

    /* 4. 保存 iref_prev */
    p_curr_ctrl->inter.i16_iref_prev = p_curr_ctrl->input.i16_iref_pu;

    /* 5. 计算 Vpwm = PI_out + Vo + L_pu * dIref（int32_t 防溢出） */
    i32_vpwm = (int32_t)p_curr_ctrl->inter.pi.output.i16_out
             + (int32_t)p_curr_ctrl->input.i16_vo_pu
             + (int32_t)Q12_MUL(p_curr_ctrl->config.i16_l_pu, p_curr_ctrl->inter.i16_dIref);

    /* 6. 限幅 Vpwm */
    i32_vpwm = DN_LMT(i32_vpwm, (int32_t)p_curr_ctrl->config.i16_vout_min);
    i32_vpwm = UP_LMT(i32_vpwm, (int32_t)p_curr_ctrl->config.i16_vout_max);
    p_curr_ctrl->inter.i16_vpwm_pu = (int16_t)i32_vpwm;

    /* 7. Vin 除零保护 */
    if(p_curr_ctrl->input.i16_vin_pu < VIN_MIN_Q12) {
        p_curr_ctrl->output.ui16_duty      = 0;
        p_curr_ctrl->output.i16_vpwm_pu    = (int16_t)i32_vpwm;
        p_curr_ctrl->output.ui16_vin_fault = 1;
        return;
    }

    /* 8. 计算占空比：Duty = Vpwm / Vin（Q12 除法） */
    i32_duty_q12 = (i32_vpwm << Q12_SHIFT) / p_curr_ctrl->input.i16_vin_pu;

    /* 9. 限幅占空比 */
    i32_duty_q12 = DN_LMT(i32_duty_q12, (int32_t)p_curr_ctrl->config.ui16_duty_min);
    i32_duty_q12 = UP_LMT(i32_duty_q12, (int32_t)p_curr_ctrl->config.ui16_duty_max);

    /* 10. 输出 */
    p_curr_ctrl->output.ui16_duty      = (uint16_t)i32_duty_q12;
    p_curr_ctrl->output.i16_vpwm_pu    = (int16_t)i32_vpwm;
    p_curr_ctrl->output.ui16_vin_fault = 0;
}
