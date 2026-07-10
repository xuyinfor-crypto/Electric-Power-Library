/*
 * 模块：BuckBoost 控制器编排层
 * 设计目的：向外部调用方提供统一的 BuckBoost 控制入口。
 * 设计原理：Vin 保护后调度电压环，电压环内嵌电流环。
 * 设计要点：config 中的物理参数通过 UpdateParam 自动计算 PI 参数。
 * 输入：p_ctrl->input（vin_pu, vo_pu, iload_pu, il_pu, vref_pu）。
 * 输出：p_ctrl->output（duty, iref_pu, vpwm_pu, vin_fault）。
 * 输出给谁用：应用层读取占空比，交给 PWM 硬件。
 */
#include "buckboost_ctrl.h"
#include "volt_ctrl.h"
#include "pi_pu.h"

void BuckBoost_Ctrl_Init(BUCKBOOST_CTRL_T *p_ctrl)
{
    if(p_ctrl == 0) {
        return;
    }

    p_ctrl->input.i16_vin_pu   = 0;
    p_ctrl->input.i16_vo_pu    = 0;
    p_ctrl->input.i16_iload_pu = 0;
    p_ctrl->input.i16_il_pu    = 0;
    p_ctrl->input.i16_vref_pu  = 0;

    Volt_Ctrl_Init(&p_ctrl->inter.volt_ctrl);

    p_ctrl->output.ui16_duty      = 0;
    p_ctrl->output.i16_iref_pu    = 0;
    p_ctrl->output.i16_vpwm_pu    = 0;
    p_ctrl->output.ui16_vin_fault = 0;

    /* config 默认值 */
    p_ctrl->config.L_H       = 0.0f;
    p_ctrl->config.C_F       = 0.0f;
    p_ctrl->config.ts_s      = 0.0f;
    p_ctrl->config.vbase     = 0.0f;
    p_ctrl->config.ibase     = 0.0f;
    p_ctrl->config.PM_deg    = 60.0f;
    p_ctrl->config.i16_kc    = FLOAT_TO_Q12(0.1f);
    p_ctrl->config.i16_vout_max   = Q12_ONE;
    p_ctrl->config.i16_vout_min   = -Q12_ONE;
    p_ctrl->config.ui16_duty_max  = (uint16_t)Q12_ONE;
    p_ctrl->config.ui16_duty_min  = 0;
    p_ctrl->config.i16_iref_max   = Q12_ONE;
    p_ctrl->config.i16_iref_min   = -Q12_ONE;
    p_ctrl->config.i16_pi_out_max = Q12_ONE;
    p_ctrl->config.i16_pi_out_min = -Q12_ONE;
}

void BuckBoost_Ctrl_UpdateParam(BUCKBOOST_CTRL_T *p_ctrl)
{
    int16_t i16_curr_kp, i16_curr_ki;
    int16_t i16_volt_kp, i16_volt_ki;
    int16_t i16_l_pu;

    if(p_ctrl == 0) {
        return;
    }

    /* 计算标幺电感：L_pu = L / Lbase, Lbase = Vbase * Ts / Ibase */
    if(p_ctrl->config.vbase > 0.0f && p_ctrl->config.ibase > 0.0f) {
        float lbase = LBASE_PHYS(p_ctrl->config.vbase, p_ctrl->config.ts_s, p_ctrl->config.ibase);
        i16_l_pu = FLOAT_TO_Q12(p_ctrl->config.L_H / lbase);
    } else {
        i16_l_pu = 0;
    }

    /* 自动计算电流环 PI 参数 */
    if(p_ctrl->config.L_H > 0.0f && p_ctrl->config.ts_s > 0.0f) {
        BUCK_CURR_PI_CALC(
            i16_curr_kp, i16_curr_ki,
            p_ctrl->config.L_H, p_ctrl->config.ts_s, p_ctrl->config.PM_deg,
            p_ctrl->config.ibase, p_ctrl->config.vbase
        );
    } else {
        i16_curr_kp = 0;
        i16_curr_ki = 0;
    }

    /* 自动计算电压环 PI 参数 */
    if(p_ctrl->config.C_F > 0.0f && p_ctrl->config.ts_s > 0.0f) {
        VOLT_PI_CALC(
            i16_volt_kp, i16_volt_ki,
            p_ctrl->config.C_F, p_ctrl->config.ts_s, p_ctrl->config.PM_deg,
            p_ctrl->config.vbase, p_ctrl->config.ibase
        );
    } else {
        i16_volt_kp = 0;
        i16_volt_ki = 0;
    }

    /* 同步到电流环配置 */
    p_ctrl->inter.volt_ctrl.config.curr_cfg.pi_cfg.i16_kp      = i16_curr_kp;
    p_ctrl->inter.volt_ctrl.config.curr_cfg.pi_cfg.i16_ki      = i16_curr_ki;
    p_ctrl->inter.volt_ctrl.config.curr_cfg.pi_cfg.i16_kc      = p_ctrl->config.i16_kc;
    p_ctrl->inter.volt_ctrl.config.curr_cfg.pi_cfg.i16_out_max = p_ctrl->config.i16_pi_out_max;
    p_ctrl->inter.volt_ctrl.config.curr_cfg.pi_cfg.i16_out_min = p_ctrl->config.i16_pi_out_min;
    p_ctrl->inter.volt_ctrl.config.curr_cfg.i16_l_pu           = i16_l_pu;
    p_ctrl->inter.volt_ctrl.config.curr_cfg.i16_vout_max       = p_ctrl->config.i16_vout_max;
    p_ctrl->inter.volt_ctrl.config.curr_cfg.i16_vout_min       = p_ctrl->config.i16_vout_min;
    p_ctrl->inter.volt_ctrl.config.curr_cfg.ui16_duty_max      = p_ctrl->config.ui16_duty_max;
    p_ctrl->inter.volt_ctrl.config.curr_cfg.ui16_duty_min      = p_ctrl->config.ui16_duty_min;

    /* 同步到电压环配置 */
    p_ctrl->inter.volt_ctrl.config.pi_cfg.i16_kp      = i16_volt_kp;
    p_ctrl->inter.volt_ctrl.config.pi_cfg.i16_ki      = i16_volt_ki;
    p_ctrl->inter.volt_ctrl.config.pi_cfg.i16_kc      = p_ctrl->config.i16_kc;
    p_ctrl->inter.volt_ctrl.config.pi_cfg.i16_out_max = p_ctrl->config.i16_pi_out_max;
    p_ctrl->inter.volt_ctrl.config.pi_cfg.i16_out_min = p_ctrl->config.i16_pi_out_min;
    p_ctrl->inter.volt_ctrl.config.i16_iref_max       = p_ctrl->config.i16_iref_max;
    p_ctrl->inter.volt_ctrl.config.i16_iref_min       = p_ctrl->config.i16_iref_min;

    /* 同步配置到电流环内嵌模块 */
    p_ctrl->inter.volt_ctrl.inter.curr_ctrl.config = p_ctrl->inter.volt_ctrl.config.curr_cfg;

    /* 同步配置到电压环 PI */
    p_ctrl->inter.volt_ctrl.inter.pi.config = p_ctrl->inter.volt_ctrl.config.pi_cfg;

    /* 同步配置到电流环 PI */
    p_ctrl->inter.volt_ctrl.inter.curr_ctrl.inter.pi.config = p_ctrl->inter.volt_ctrl.config.curr_cfg.pi_cfg;
}

void BuckBoost_Ctrl_Run(BUCKBOOST_CTRL_T *p_ctrl)
{
    if(p_ctrl == 0) {
        return;
    }

    /* 1. Vin 除零保护 */
    if(p_ctrl->input.i16_vin_pu < VIN_MIN_Q12) {
        p_ctrl->output.ui16_duty      = 0;
        p_ctrl->output.i16_iref_pu    = 0;
        p_ctrl->output.i16_vpwm_pu    = 0;
        p_ctrl->output.ui16_vin_fault = 1;
        return;
    }

    /* 2. 透传输入到电压环 */
    p_ctrl->inter.volt_ctrl.input.i16_vref_pu  = p_ctrl->input.i16_vref_pu;
    p_ctrl->inter.volt_ctrl.input.i16_vo_pu    = p_ctrl->input.i16_vo_pu;
    p_ctrl->inter.volt_ctrl.input.i16_iload_pu = p_ctrl->input.i16_iload_pu;
    p_ctrl->inter.volt_ctrl.input.i16_vin_pu   = p_ctrl->input.i16_vin_pu;
    p_ctrl->inter.volt_ctrl.input.i16_il_pu    = p_ctrl->input.i16_il_pu;

    /* 3. 调用电压环 */
    Volt_Ctrl_Run(&p_ctrl->inter.volt_ctrl);

    /* 4. 输出 */
    p_ctrl->output.ui16_duty      = p_ctrl->inter.volt_ctrl.output.ui16_duty;
    p_ctrl->output.i16_iref_pu    = p_ctrl->inter.volt_ctrl.output.i16_iref_pu;
    p_ctrl->output.i16_vpwm_pu    = p_ctrl->inter.volt_ctrl.output.i16_vpwm_pu;
    p_ctrl->output.ui16_vin_fault = p_ctrl->inter.volt_ctrl.output.ui16_vin_fault;
}
