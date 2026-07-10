/*
 * 模块：BuckBoost 控制器编排层
 * 设计目的：向外部调用方提供统一的 BuckBoost 控制入口。
 * 设计原理：Vin 保护后调度电压环，电压环内嵌电流环。
 * 设计要点：本模块只编排，不承载具体控制算法；状态变化写回 BUCKBOOST_CTRL_T。
 * 输入：i16_vin_pu, i16_vo_pu, i16_iload_pu, i16_il_pu, i16_vref_pu。
 * 输出：ui16_duty, i16_iref_pu, i16_vpwm_pu, ui16_vin_fault。
 * 输出给谁用：应用层读取占空比，交给 PWM 硬件。
 */
#include "buckboost_ctrl.h"
#include "volt_ctrl.h"

void BuckBoost_Ctrl_Init(BUCKBOOST_CTRL_T *p_ctrl)
{
    if(p_ctrl == 0) {
        return;
    }

    Volt_Ctrl_Init(&p_ctrl->inter.volt_ctrl);

    p_ctrl->output.ui16_duty      = 0;
    p_ctrl->output.i16_iref_pu    = 0;
    p_ctrl->output.i16_vpwm_pu    = 0;
    p_ctrl->output.ui16_vin_fault = 0;
}

void BuckBoost_Ctrl_Run(
    BUCKBOOST_CTRL_T *p_ctrl,
    const BUCKBOOST_INPUT_T *p_input,
    BUCKBOOST_OUTPUT_T *p_output)
{
    VOLT_CTRL_INPUT_T volt_input;
    VOLT_CTRL_OUTPUT_T volt_output;

    if(p_ctrl == 0 || p_input == 0 || p_output == 0) {
        return;
    }

    /* 1. Vin 除零保护 */
    if(p_input->i16_vin_pu < VIN_MIN_Q12) {
        p_output->ui16_duty      = 0;
        p_output->i16_iref_pu    = 0;
        p_output->i16_vpwm_pu    = 0;
        p_output->ui16_vin_fault = 1;
        return;
    }

    /* 2. 同步配置到电压环 */
    p_ctrl->inter.volt_ctrl.config = p_ctrl->config.volt_cfg;

    /* 3. 构造电压环输入 */
    volt_input.i16_vref_pu  = p_input->i16_vref_pu;
    volt_input.i16_vo_pu    = p_input->i16_vo_pu;
    volt_input.i16_iload_pu = p_input->i16_iload_pu;
    volt_input.i16_vin_pu   = p_input->i16_vin_pu;
    volt_input.i16_il_pu    = p_input->i16_il_pu;

    /* 4. 调用电压环 */
    Volt_Ctrl_Run(&p_ctrl->inter.volt_ctrl, &volt_input, &volt_output);

    /* 5. 输出 */
    p_output->ui16_duty      = volt_output.ui16_duty;
    p_output->i16_iref_pu    = volt_output.i16_iref_pu;
    p_output->i16_vpwm_pu    = volt_output.i16_vpwm_pu;
    p_output->ui16_vin_fault = volt_output.ui16_vin_fault;
}
