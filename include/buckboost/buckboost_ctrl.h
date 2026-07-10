/*
 * 模块：BuckBoost 控制器编排层
 * 设计目的：向外部调用方提供统一的 BuckBoost 控制入口。
 * 设计原理：Vin 保护后调度电压环，电压环内嵌电流环。
 * 设计要点：本模块只编排，不承载具体控制算法；状态变化写回 BUCKBOOST_CTRL_T。
 * 输入：i16_vin_pu, i16_vo_pu, i16_iload_pu, i16_il_pu, i16_vref_pu。
 * 输出：ui16_duty, i16_iref_pu, i16_vpwm_pu, ui16_vin_fault。
 * 输出给谁用：应用层读取占空比，交给 PWM 硬件。
 */
#ifndef BUCKBOOST_CTRL_H_
#define BUCKBOOST_CTRL_H_

#include "buckboost_types.h"

void BuckBoost_Ctrl_Init(BUCKBOOST_CTRL_T *p_ctrl);
void BuckBoost_Ctrl_Run(
    BUCKBOOST_CTRL_T *p_ctrl,
    const BUCKBOOST_INPUT_T *p_input,
    BUCKBOOST_OUTPUT_T *p_output
);

#endif /* BUCKBOOST_CTRL_H_ */
