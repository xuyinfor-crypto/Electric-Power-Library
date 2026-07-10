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

/* PI_PU 输入 */
typedef struct {
    int16_t i16_ref;        /* 参考值（Q12 标幺） */
    int16_t i16_fdb;        /* 反馈值（Q12 标幺） */
} PI_PU_INPUT_T;

/* PI_PU 中间状态 */
typedef struct {
    int16_t i16_e;          /* 误差 = ref - fdb */
    int16_t i16_up;         /* 比例项 = kp * e */
    int16_t i16_ui;         /* 积分项（跨周期保持） */
    int16_t i16_uprsat;     /* 饱和前输出 = up + ui */
    int16_t i16_saterr;     /* 饱和误差 = out - uprsat */
} PI_PU_INTER_T;

/* PI_PU 输出 */
typedef struct {
    int16_t i16_out;        /* 饱和后输出（Q12 标幺） */
} PI_PU_OUTPUT_T;

/* PI_PU 配置 */
typedef struct {
    int16_t i16_kp;         /* 比例增益（Q12） */
    int16_t i16_ki;         /* 积分增益 = Ki*ts（Q12） */
    int16_t i16_kc;         /* 抗饱和增益（Q12） */
    int16_t i16_out_max;    /* 输出上限（Q12） */
    int16_t i16_out_min;    /* 输出下限（Q12） */
} PI_PU_CONFIG_T;

/* PI_PU 对象 */
typedef struct {
    PI_PU_INPUT_T  input;
    PI_PU_INTER_T  inter;
    PI_PU_OUTPUT_T output;
    PI_PU_CONFIG_T config;
} PI_PU_T;

void Pi_Pu_Init(PI_PU_T *p_pi);
void Pi_Pu_Calc(PI_PU_T *p_pi);

#endif /* PI_PU_H_ */
