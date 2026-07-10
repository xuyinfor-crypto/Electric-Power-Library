/*
 * 模块：BuckBoost 电压环控制
 * 设计目的：输出电压闭环控制，生成电流参考并调度电流环。
 * 设计原理：PI 电压调节输出 + 负载电流前馈 = 电流参考，再调用电流环。
 * 设计要点：含 Iref 限幅；电流环内嵌在 inter.curr_ctrl 中。
 * 输入：i16_vref_pu, i16_vo_pu, i16_iload_pu, i16_vin_pu, i16_il_pu。
 * 输出：ui16_duty, i16_iref_pu, i16_vpwm_pu, ui16_vin_fault。
 * 输出给谁用：编排层读取占空比和调试量。
 */
#include "volt_ctrl.h"
#include "pi_pu.h"
#include "buckboost_curr_ctrl.h"

void Volt_Ctrl_Init(VOLT_CTRL_T *p_volt_ctrl)
{
    if(p_volt_ctrl == 0) {
        return;
    }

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

    /* 电流环配置会从 p_volt_ctrl->config.curr_cfg 同步到 inter.curr_ctrl.config */
    /* 调用方在 Init 之后写入 config，Run 时同步 */
}

void Volt_Ctrl_Run(
    VOLT_CTRL_T *p_volt_ctrl,
    const VOLT_CTRL_INPUT_T *p_input,
    VOLT_CTRL_OUTPUT_T *p_output)
{
    int16_t i16_iref;
    BUCKBOOST_CURR_CTRL_INPUT_T curr_input;
    BUCKBOOST_CURR_CTRL_OUTPUT_T curr_output;

    if(p_volt_ctrl == 0 || p_input == 0 || p_output == 0) {
        return;
    }

    /* 0. 同步配置到电流环（config 由调用方写入，此处同步到内嵌模块） */
    p_volt_ctrl->inter.curr_ctrl.config = p_volt_ctrl->config.curr_cfg;

    /* 1. 写入电压环 PI 参考和反馈 */
    p_volt_ctrl->inter.pi.input.i16_ref = p_input->i16_vref_pu;
    p_volt_ctrl->inter.pi.input.i16_fdb = p_input->i16_vo_pu;

    /* 2. 电压环 PI 计算 */
    Pi_Pu_Calc(&p_volt_ctrl->inter.pi);

    /* 3. 电流参考 = PI_volt_out + ILoad */
    i16_iref = p_volt_ctrl->inter.pi.output.i16_out + p_input->i16_iload_pu;

    /* 4. 限幅 Iref */
    i16_iref = DN_LMT(i16_iref, p_volt_ctrl->config.i16_iref_min);
    i16_iref = UP_LMT(i16_iref, p_volt_ctrl->config.i16_iref_max);
    p_volt_ctrl->inter.i16_iref_pu = i16_iref;

    /* 5. 构造电流环输入 */
    curr_input.i16_vin_pu  = p_input->i16_vin_pu;
    curr_input.i16_vo_pu   = p_input->i16_vo_pu;
    curr_input.i16_il_pu   = p_input->i16_il_pu;
    curr_input.i16_iref_pu = i16_iref;

    /* 6. 调用电流环 */
    BuckBoost_Curr_Ctrl_Run(&p_volt_ctrl->inter.curr_ctrl, &curr_input, &curr_output);

    /* 7. 输出 */
    p_output->ui16_duty      = curr_output.ui16_duty;
    p_output->i16_iref_pu    = i16_iref;
    p_output->i16_vpwm_pu    = curr_output.i16_vpwm_pu;
    p_output->ui16_vin_fault = curr_output.ui16_vin_fault;
}
