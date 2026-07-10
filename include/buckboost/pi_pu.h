/*
 * 模块：标幺 PI 控制器
 * 设计目的：提供 Q12 定点标幺化的单输入单输出 PI 计算核心。
 * 设计原理：按 ref-fdb 计算误差，生成比例、积分项，并用饱和误差做 back-calculation 抗积分饱和。
 * 设计要点：所有参数和状态保存在 PI_PU_T 中，调用方负责初始化限幅和增益；全程 Q12 定点运算。
 * 输入：PI_PU_T 中的 input（ref/fdb）和 config（kp/ki/kc/out_max/out_min）。
 * 输出：output.i16_out（饱和后输出），inter 中的调试字段。
 * 输出给谁用：电流环、电压环和其他需要单轴闭环的模块。
 */
#ifndef PI_PU_H_
#define PI_PU_H_

#include "buckboost_types.h"

void Pi_Pu_Init(PI_PU_T *p_pi);
void Pi_Pu_Calc(PI_PU_T *p_pi);

#endif /* PI_PU_H_ */
