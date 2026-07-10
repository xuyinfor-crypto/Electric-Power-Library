/*
 * 模块：BuckBoost 电流环控制
 * 设计目的：电感电流闭环控制，生成 PWM 电压指令和占空比。
 * 设计原理：PI 电流调节 + Vo 前馈 + L*dIref/dt 微分前馈，再除以 Vin 得占空比。
 * 设计要点：含 Vin 除零保护和占空比限幅。
 * 输入：p_curr_ctrl->input（vin_pu, vo_pu, il_pu, iref_pu）。
 * 输出：p_curr_ctrl->output（duty, vpwm_pu, vin_fault）。
 * 输出给谁用：电压环读取占空比和故障标志。
 */
#ifndef BUCKBOOST_CURR_CTRL_H_
#define BUCKBOOST_CURR_CTRL_H_

#include "pi_pu.h"

/* 电流环输入 */
typedef struct {
    int16_t i16_vin_pu;     /* 输入电压（Q12 标幺） */
    int16_t i16_vo_pu;      /* 输出电压（Q12 标幺） */
    int16_t i16_il_pu;      /* 电感电流反馈（Q12 标幺） */
    int16_t i16_iref_pu;    /* 电流参考（Q12 标幺，由电压环写入） */
} BUCKBOOST_CURR_CTRL_INPUT_T;

/* 电流环中间状态 */
typedef struct {
    PI_PU_T pi;                 /* 内部 PI 控制器 */
    int16_t i16_iref_prev;      /* 上一周期 iref（Q12） */
    int16_t i16_dIref;          /* 微分项 = iref - iref_prev（Q12） */
    int16_t i16_vpwm_pu;        /* PWM 电压指令（Q12 标幺） */
    uint8_t ui8_first_run;      /* 首周期标志：1=首次运行，跳过 dIref 前馈 */
} BUCKBOOST_CURR_CTRL_INTER_T;

/* 电流环输出 */
typedef struct {
    uint16_t ui16_duty;         /* 占空比（Q12 无符号） */
    int16_t  i16_vpwm_pu;       /* PWM 电压指令（Q12 标幺） */
    uint16_t ui16_vin_fault;    /* Vin 异常标志 */
} BUCKBOOST_CURR_CTRL_OUTPUT_T;

/* 电流环配置 */
typedef struct {
    PI_PU_CONFIG_T pi_cfg;      /* PI 参数 */
    int16_t  i16_l_pu;          /* 标幺电感（Q12） */
    int16_t  i16_vout_max;      /* Vpwm 输出上限（Q12） */
    int16_t  i16_vout_min;      /* Vpwm 输出下限（Q12） */
    uint16_t ui16_duty_max;     /* 占空比上限（Q12 无符号） */
    uint16_t ui16_duty_min;     /* 占空比下限（Q12 无符号） */
} BUCKBOOST_CURR_CTRL_CONFIG_T;

/* 电流环对象 */
typedef struct {
    BUCKBOOST_CURR_CTRL_INPUT_T  input;
    BUCKBOOST_CURR_CTRL_INTER_T  inter;
    BUCKBOOST_CURR_CTRL_OUTPUT_T output;
    BUCKBOOST_CURR_CTRL_CONFIG_T config;
} BUCKBOOST_CURR_CTRL_T;

void BuckBoost_Curr_Ctrl_Init(BUCKBOOST_CURR_CTRL_T *p_curr_ctrl);
void BuckBoost_Curr_Ctrl_Run(BUCKBOOST_CURR_CTRL_T *p_curr_ctrl);

#endif /* BUCKBOOST_CURR_CTRL_H_ */
