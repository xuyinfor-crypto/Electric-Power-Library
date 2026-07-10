/*
 * 模块：BuckBoost 电流环控制
 * 设计目的：电感电流闭环控制，生成 PWM 电压指令和占空比。
 * 设计原理：PI 电流调节 + Vo 前馈 + L*dIref/dt 微分前馈，再除以 Vin 得占空比。
 * 设计要点：含 Vin 除零保护和占空比限幅；PI 参考由电压环写入。
 * 输入：i16_vin_pu, i16_vo_pu, i16_il_pu, i16_iref_pu。
 * 输出：ui16_duty, i16_vpwm_pu, ui16_vin_fault。
 * 输出给谁用：电压环读取占空比和故障标志。
 */
#ifndef BUCKBOOST_CURR_CTRL_H_
#define BUCKBOOST_CURR_CTRL_H_

#include "buckboost_types.h"

void BuckBoost_Curr_Ctrl_Init(BUCKBOOST_CURR_CTRL_T *p_curr_ctrl);
void BuckBoost_Curr_Ctrl_Run(
    BUCKBOOST_CURR_CTRL_T *p_curr_ctrl,
    const BUCKBOOST_CURR_CTRL_INPUT_T *p_input,
    BUCKBOOST_CURR_CTRL_OUTPUT_T *p_output
);

#endif /* BUCKBOOST_CURR_CTRL_H_ */
