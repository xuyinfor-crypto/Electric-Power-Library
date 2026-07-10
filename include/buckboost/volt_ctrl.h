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

#include "buckboost_curr_ctrl.h"

/* 电压环输入 */
typedef struct {
    int16_t i16_vref_pu;    /* 输出电压参考（Q12 标幺） */
    int16_t i16_vo_pu;      /* 输出电压反馈（Q12 标幺） */
    int16_t i16_iload_pu;   /* 负载电流（Q12 标幺） */
    int16_t i16_vin_pu;     /* 输入电压（Q12 标幺，透传给电流环） */
    int16_t i16_il_pu;      /* 电感电流反馈（Q12 标幺，透传给电流环） */
} VOLT_CTRL_INPUT_T;

/* 电压环中间状态 */
typedef struct {
    PI_PU_T pi;                     /* 内部 PI 控制器 */
    int16_t i16_iref_pu;            /* 电流参考（Q12） */
    BUCKBOOST_CURR_CTRL_T curr_ctrl;/* 内嵌电流环 */
} VOLT_CTRL_INTER_T;

/* 电压环输出 */
typedef struct {
    uint16_t ui16_duty;         /* 占空比（Q12 无符号） */
    int16_t  i16_iref_pu;       /* 电流参考（Q12） */
    int16_t  i16_vpwm_pu;       /* PWM 电压指令（Q12） */
    uint16_t ui16_vin_fault;    /* Vin 异常标志 */
} VOLT_CTRL_OUTPUT_T;

/* 电压环配置 */
typedef struct {
    PI_PU_CONFIG_T pi_cfg;              /* 电压环 PI 参数 */
    int16_t  i16_iref_max;              /* 电流参考上限（Q12） */
    int16_t  i16_iref_min;              /* 电流参考下限（Q12） */
    BUCKBOOST_CURR_CTRL_CONFIG_T curr_cfg;  /* 电流环配置 */
} VOLT_CTRL_CONFIG_T;

/* 电压环对象 */
typedef struct {
    VOLT_CTRL_INPUT_T  input;
    VOLT_CTRL_INTER_T  inter;
    VOLT_CTRL_OUTPUT_T output;
    VOLT_CTRL_CONFIG_T config;
} VOLT_CTRL_T;

void Volt_Ctrl_Init(VOLT_CTRL_T *p_volt_ctrl);
void Volt_Ctrl_Run(VOLT_CTRL_T *p_volt_ctrl);

#endif /* VOLT_CTRL_H_ */
