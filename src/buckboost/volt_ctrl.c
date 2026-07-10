/*
 * 模块：BuckBoost 电压环控制
 * 设计目的：输出电压闭环控制，生成电流参考并调度电流环。
 * 设计原理：PI 电压调节输出 + 负载电流前馈 = 电流参考，再调用电流环。
 * 设计要点：含 Iref 限幅；电流环内嵌在 inter.curr_ctrl 中。
 * 输入：p_volt_ctrl->input（vref_pu, vo_pu, iload_pu, vin_pu, il_pu）。
 * 输出：p_volt_ctrl->output（duty, iref_pu, vpwm_pu, vin_fault）。
 * 输出给谁用：编排层读取占空比和调试量。
 */
#include "volt_ctrl.h"

void Volt_Ctrl_Init(VOLT_CTRL_T *p_volt_ctrl)
{
    if(p_volt_ctrl == 0) {
        return;
    }

    p_volt_ctrl->input.i16_vref_pu  = 0;
    p_volt_ctrl->input.i16_vo_pu    = 0;
    p_volt_ctrl->input.i16_iload_pu = 0;
    p_volt_ctrl->input.i16_vin_pu   = 0;
    p_volt_ctrl->input.i16_il_pu    = 0;

    Pi_Pu_Init(&p_volt_ctrl->inter.pi);
    BuckBoost_Curr_Ctrl_Init(&p_volt_ctrl->inter.curr_ctrl);
    p_volt_ctrl->inter.i16_iref_pu = 0;

    p_volt_ctrl->output.ui16_duty      = 0;
    p_volt_ctrl->output.i16_iref_pu    = 0;
    p_volt_ctrl->output.i16_vpwm_pu    = 0;
    p_volt_ctrl->output.ui16_vin_fault = 0;

    p_volt_ctrl->config.pi_cfg.i16_kp      = 0;
    p_volt_ctrl->config.pi_cfg.i16_ki      = 0;
    p_volt_ctrl->config.pi_cfg.i16_kc      = 0;
    p_volt_ctrl->config.pi_cfg.i16_out_max = Q12_ONE;
    p_volt_ctrl->config.pi_cfg.i16_out_min = -Q12_ONE;

    p_volt_ctrl->config.i16_iref_max = Q12_ONE;
    p_volt_ctrl->config.i16_iref_min = -Q12_ONE;

    /* 初始化电流环配置（与 inter.curr_ctrl.config 保持一致） */
    p_volt_ctrl->config.curr_cfg.pi_cfg.i16_kp      = 0;
    p_volt_ctrl->config.curr_cfg.pi_cfg.i16_ki      = 0;
    p_volt_ctrl->config.curr_cfg.pi_cfg.i16_kc      = 0;
    p_volt_ctrl->config.curr_cfg.pi_cfg.i16_out_max = Q12_ONE;
    p_volt_ctrl->config.curr_cfg.pi_cfg.i16_out_min = -Q12_ONE;
    p_volt_ctrl->config.curr_cfg.i16_l_pu           = 0;
    p_volt_ctrl->config.curr_cfg.i16_vout_max       = Q12_ONE;
    p_volt_ctrl->config.curr_cfg.i16_vout_min       = -Q12_ONE;
    p_volt_ctrl->config.curr_cfg.ui16_duty_max      = (uint16_t)Q12_ONE;
    p_volt_ctrl->config.curr_cfg.ui16_duty_min      = 0;
}

void Volt_Ctrl_Run(VOLT_CTRL_T *p_volt_ctrl)
{
    int32_t i32_iref;

    if(p_volt_ctrl == 0) {
        return;
    }

    /* 1. 写入电压环 PI 参考和反馈 */
    p_volt_ctrl->inter.pi.input.i16_ref = p_volt_ctrl->input.i16_vref_pu;
    p_volt_ctrl->inter.pi.input.i16_fdb = p_volt_ctrl->input.i16_vo_pu;

    /* 2. 电压环 PI 计算 */
    Pi_Pu_Calc(&p_volt_ctrl->inter.pi);

    /* 3. 电流参考 = PI_volt_out + ILoad（int32_t 防溢出） */
    i32_iref = (int32_t)p_volt_ctrl->inter.pi.output.i16_out
             + (int32_t)p_volt_ctrl->input.i16_iload_pu;

    /* 4. 限幅 Iref */
    i32_iref = DN_LMT(i32_iref, (int32_t)p_volt_ctrl->config.i16_iref_min);
    i32_iref = UP_LMT(i32_iref, (int32_t)p_volt_ctrl->config.i16_iref_max);
    p_volt_ctrl->inter.i16_iref_pu = (int16_t)i32_iref;

    /* 5. 透传输入到电流环 */
    p_volt_ctrl->inter.curr_ctrl.input.i16_vin_pu  = p_volt_ctrl->input.i16_vin_pu;
    p_volt_ctrl->inter.curr_ctrl.input.i16_vo_pu   = p_volt_ctrl->input.i16_vo_pu;
    p_volt_ctrl->inter.curr_ctrl.input.i16_il_pu   = p_volt_ctrl->input.i16_il_pu;
    p_volt_ctrl->inter.curr_ctrl.input.i16_iref_pu = (int16_t)i32_iref;

    /* 6. 调用电流环 */
    BuckBoost_Curr_Ctrl_Run(&p_volt_ctrl->inter.curr_ctrl);

    /* 7. 输出 */
    p_volt_ctrl->output.ui16_duty      = p_volt_ctrl->inter.curr_ctrl.output.ui16_duty;
    p_volt_ctrl->output.i16_iref_pu    = (int16_t)i32_iref;
    p_volt_ctrl->output.i16_vpwm_pu    = p_volt_ctrl->inter.curr_ctrl.output.i16_vpwm_pu;
    p_volt_ctrl->output.ui16_vin_fault = p_volt_ctrl->inter.curr_ctrl.output.ui16_vin_fault;
}
