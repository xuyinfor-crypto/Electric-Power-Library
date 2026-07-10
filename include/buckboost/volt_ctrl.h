/*
 * 模块：BuckBoost 电压环控制
 * 设计目的：输出电压闭环控制，生成电流参考并调度电流环。
 * 设计原理：PI 电压调节输出 + 负载电流前馈 = 电流参考，再调用电流环。
 * 设计要点：含 Iref 限幅；电流环内嵌在 inter.curr_ctrl 中。
 * 输入：i16_vref_pu, i16_vo_pu, i16_iload_pu, i16_vin_pu, i16_il_pu。
 * 输出：ui16_duty, i16_iref_pu, i16_vpwm_pu, ui16_vin_fault。
 * 输出给谁用：编排层读取占空比和调试量。
 */
#ifndef VOLT_CTRL_H_
#define VOLT_CTRL_H_

#include "buckboost_types.h"

void Volt_Ctrl_Init(VOLT_CTRL_T *p_volt_ctrl);
void Volt_Ctrl_Run(
    VOLT_CTRL_T *p_volt_ctrl,
    const VOLT_CTRL_INPUT_T *p_input,
    VOLT_CTRL_OUTPUT_T *p_output
);

#endif /* VOLT_CTRL_H_ */
