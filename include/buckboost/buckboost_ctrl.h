/*
 * 模块：BuckBoost 控制器编排层
 * 设计目的：向外部调用方提供统一的 BuckBoost 控制入口。
 * 设计原理：Vin 保护后调度电压环，电压环内嵌电流环。
 * 设计要点：本模块只编排，不承载具体控制算法；config 中的物理参数通过 UpdateParam 自动计算 PI。
 * 输入：p_ctrl->input（vin_pu, vo_pu, iload_pu, il_pu, vref_pu）。
 * 输出：p_ctrl->output（duty, iref_pu, vpwm_pu, vin_fault）。
 * 输出给谁用：应用层读取占空比，交给 PWM 硬件。
 */
#ifndef BUCKBOOST_CTRL_H_
#define BUCKBOOST_CTRL_H_

#include "buckboost_types.h"

void BuckBoost_Ctrl_Init(BUCKBOOST_CTRL_T *p_ctrl);
void BuckBoost_Ctrl_UpdateParam(BUCKBOOST_CTRL_T *p_ctrl);
void BuckBoost_Ctrl_Run(BUCKBOOST_CTRL_T *p_ctrl);

#endif /* BUCKBOOST_CTRL_H_ */
