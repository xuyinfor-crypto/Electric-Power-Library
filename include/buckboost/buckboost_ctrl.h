/*
 * 模块：BuckBoost 控制器编排层
 * 设计目的：向外部调用方提供统一的 BuckBoost 控制入口。
 * 设计原理：Vin 保护后调度电压环，电压环内嵌电流环。
 * 设计要点：config 中的物理参数通过 UpdateParam 自动计算 PI。
 * 输入：p_ctrl->input（vin_pu, vo_pu, iload_pu, il_pu, vref_pu）。
 * 输出：p_ctrl->output（duty, iref_pu, vpwm_pu, vin_fault）。
 * 输出给谁用：应用层读取占空比，交给 PWM 硬件。
 */
#ifndef BUCKBOOST_CTRL_H_
#define BUCKBOOST_CTRL_H_

#include "volt_ctrl.h"

/* 顶层输入 */
typedef struct {
    int16_t i16_vin_pu;     /* 输入电压（Q12 标幺） */
    int16_t i16_vo_pu;      /* 输出电压（Q12 标幺） */
    int16_t i16_iload_pu;   /* 负载电流（Q12 标幺） */
    int16_t i16_il_pu;      /* 电感电流反馈（Q12 标幺） */
    int16_t i16_vref_pu;    /* 输出电压参考（Q12 标幺） */
} BUCKBOOST_INPUT_T;

/* 顶层输出 */
typedef struct {
    uint16_t ui16_duty;         /* 占空比（Q12 无符号） */
    int16_t  i16_iref_pu;       /* 电流参考（Q12） */
    int16_t  i16_vpwm_pu;       /* PWM 电压指令（Q12） */
    uint16_t ui16_vin_fault;    /* Vin 异常标志 */
} BUCKBOOST_OUTPUT_T;

/* 顶层配置：物理参数 + PI 自动计算所需的基值 */
typedef struct {
    float L_H;              /* 电感值 (H) */
    float C_F;              /* 电容值 (F) */
    float ts_s;             /* 采样周期 (s) */
    float vbase;            /* 电压基值 (V) */
    float ibase;            /* 电流基值 (A) */
    float PM_deg;           /* 目标相位裕度 (°) */
    int16_t  i16_kc;                /* 抗饱和增益（Q12） */
    int16_t  i16_vout_max;          /* 电流环 Vpwm 输出上限（Q12） */
    int16_t  i16_vout_min;          /* 电流环 Vpwm 输出下限（Q12） */
    uint16_t ui16_duty_max;         /* 占空比上限（Q12 无符号） */
    uint16_t ui16_duty_min;         /* 占空比下限（Q12 无符号） */
    int16_t  i16_iref_max;          /* 电流参考上限（Q12） */
    int16_t  i16_iref_min;          /* 电流参考下限（Q12） */
    int16_t  i16_pi_out_max;        /* PI 输出上限（Q12） */
    int16_t  i16_pi_out_min;        /* PI 输出下限（Q12） */
} BUCKBOOST_CONFIG_T;

/* 顶层中间状态 */
typedef struct {
    VOLT_CTRL_T volt_ctrl;      /* 内嵌电压环（含电流环） */
} BUCKBOOST_INTER_T;

/* 顶层对象 */
typedef struct {
    BUCKBOOST_INPUT_T  input;
    BUCKBOOST_INTER_T  inter;
    BUCKBOOST_OUTPUT_T output;
    BUCKBOOST_CONFIG_T config;
} BUCKBOOST_CTRL_T;

void BuckBoost_Ctrl_Init(BUCKBOOST_CTRL_T *p_ctrl);
void BuckBoost_Ctrl_UpdateParam(BUCKBOOST_CTRL_T *p_ctrl);
void BuckBoost_Ctrl_Run(BUCKBOOST_CTRL_T *p_ctrl);

#endif /* BUCKBOOST_CTRL_H_ */
