/*
 * 模块：BuckBoost 电压环控制
 * 设计目的：输出电压闭环控制，生成电流参考并调度电流环。
 * 设计原理：PI 电压调节输出 + 负载电流前馈 = 电流参考，再调用电流环。
 * 设计要点：含 Iref 限幅；电流环内嵌在 inter.curr_ctrl 中。
 * 输入：p_volt_ctrl->input（vref_pu, vo_pu, iload_pu, vin_pu, il_pu）。
 * 输出：p_volt_ctrl->output（duty, iref_pu, vpwm_pu, vin_fault）。
 * 输出给谁用：编排层读取占空比和调试量。
 */
#ifndef VOLT_CTRL_H_
#define VOLT_CTRL_H_

#include "buckboost_types.h"

void Volt_Ctrl_Init(VOLT_CTRL_T *p_volt_ctrl);
void Volt_Ctrl_Run(VOLT_CTRL_T *p_volt_ctrl);

#endif /* VOLT_CTRL_H_ */
