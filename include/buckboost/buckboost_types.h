/*
 * 模块：BuckBoost 控制器公共类型
 * 设计目的：集中定义 BuckBoost 控制算法各模块共享的数据结构和 Q12 定点宏。
 * 设计原理：用 Q12 定点格式替代浮点，减少单片机乘除法时间和内存占用。
 * 设计要点：本文件只放类型、宏和状态定义，不放算法实现。
 *          所有类型与平台侧、设备侧和工程侧信息解耦。
 * 输入：外部调用方写入的配置、Q12 标幺采样量、参考值和反馈值。
 * 输出：各模块更新后的中间量、控制量、状态量和故障量。
 * 输出给谁用：所有 BuckBoost 算法模块共享这些类型。
 */
#ifndef BUCKBOOST_TYPES_H_
#define BUCKBOOST_TYPES_H_

#include <stdint.h>

/* ========================================================================
 * Q12 定点基础宏
 * ======================================================================== */

#define Q12_SHIFT   12
#define Q12_SCALE   (1 << Q12_SHIFT)             /* 4096 */
#define Q12_ONE     ((int16_t)Q12_SCALE)         /* 1.0 的 Q12 表示 */

/* 浮点 → Q12（仅配置期使用，运行时不调用） */
#define FLOAT_TO_Q12(x)  ((int16_t)((x) * Q12_SCALE + 0.5f))

/* Q12 乘法：(a * b) >> 12，结果仍为 Q12 */
#define Q12_MUL(a, b)    ((int16_t)(((int32_t)(a) * (int32_t)(b)) >> Q12_SHIFT))

/* 限幅宏 */
#define UP_LMT(x, max)   ((x) > (max) ? (max) : (x))
#define DN_LMT(x, min)   ((x) < (min) ? (min) : (x))

/* 除零保护阈值：5% 额定电压 */
#define VIN_MIN_Q12       FLOAT_TO_Q12(0.05f)

/* Lbase 计算宏（配置期使用，返回 float） */
#define LBASE_PHYS(Vbase, Ts, Ibase)  ((Vbase) * (Ts) / (Ibase))

/* ========================================================================
 * PI 参数自动计算宏（仅配置期使用，含浮点运算）
 * ======================================================================== */

#define PI_KP_KI_COEFF  6.4f

/*
 * Buck 电流环 PI 参数自动计算
 * 公式：fcut = (81.12 - PM) / (270 * Ts)
 *       Kp = 2π * fcut * L         [Ω]
 *       Ki = Kp² / (L * 6.4)       [1/s]
 *       Kp_pu = Kp * Ibase / Vbase [Q12]
 *       Ki_pu = Ki * ts            [Q12]
 */
#define BUCK_CURR_PI_CALC(kp_out, ki_out, L_H, ts_s, PM_deg, ibase, vbase)  do { \
    float _fcut = (81.12f - (PM_deg)) / (270.0f * (ts_s));                       \
    float _kp   = 6.2831853f * _fcut * (L_H);                                     \
    float _ki   = _kp * _kp / ((L_H) * PI_KP_KI_COEFF);                          \
    (kp_out) = FLOAT_TO_Q12(_kp * (ibase) / (vbase));                             \
    (ki_out) = FLOAT_TO_Q12(_ki * (ts_s));                                        \
} while(0)

/*
 * 电压环 PI 参数自动计算
 * 公式同电流环，对象换为 1/(C*s)，标幺系数取 Vbase/Ibase
 */
#define VOLT_PI_CALC(kp_out, ki_out, C_F, ts_s, PM_deg, vbase, ibase)  do { \
    float _fcut = (81.12f - (PM_deg)) / (270.0f * (ts_s));                  \
    float _kp   = 6.2831853f * _fcut * (C_F);                               \
    float _ki   = _kp * _kp / ((C_F) * PI_KP_KI_COEFF);                    \
    (kp_out) = FLOAT_TO_Q12(_kp * (vbase) / (ibase));                      \
    (ki_out) = FLOAT_TO_Q12(_ki * (ts_s));                                 \
} while(0)

/* 手动标幺转换宏 */
#define CURR_KP_TO_Q12(kp_phys, ibase, vbase) \
    FLOAT_TO_Q12((kp_phys) * (ibase) / (vbase))
#define CURR_KI_TO_Q12(ki_phys, ts, ibase, vbase) \
    FLOAT_TO_Q12((ki_phys) * (ts) * (ibase) / (vbase))
#define VOLT_KP_TO_Q12(kp_phys, vbase, ibase) \
    FLOAT_TO_Q12((kp_phys) * (vbase) / (ibase))
#define VOLT_KI_TO_Q12(ki_phys, ts, vbase, ibase) \
    FLOAT_TO_Q12((ki_phys) * (ts) * (vbase) / (ibase))

/* ========================================================================
 * 标幺 PI 控制器类型 (PI_PU_T)
 * ======================================================================== */

typedef struct {
    int16_t i16_ref;        /* 参考值（Q12 标幺） */
    int16_t i16_fdb;        /* 反馈值（Q12 标幺） */
} PI_PU_INPUT_T;

typedef struct {
    int16_t i16_e;          /* 误差 = ref - fdb */
    int16_t i16_up;         /* 比例项 = kp * e */
    int16_t i16_ui;         /* 积分项（跨周期保持） */
    int16_t i16_uprsat;     /* 饱和前输出 = up + ui */
    int16_t i16_saterr;     /* 饱和误差 = out - uprsat */
} PI_PU_INTER_T;

typedef struct {
    int16_t i16_out;        /* 饱和后输出（Q12 标幺） */
} PI_PU_OUTPUT_T;

typedef struct {
    int16_t i16_kp;         /* 比例增益（Q12） */
    int16_t i16_ki;         /* 积分增益 = Ki*ts（Q12） */
    int16_t i16_kc;         /* 抗饱和增益（Q12） */
    int16_t i16_out_max;    /* 输出上限（Q12） */
    int16_t i16_out_min;    /* 输出下限（Q12） */
} PI_PU_CONFIG_T;

typedef struct {
    PI_PU_INPUT_T  input;
    PI_PU_INTER_T  inter;
    PI_PU_OUTPUT_T output;
    PI_PU_CONFIG_T config;
} PI_PU_T;

/* ========================================================================
 * 电流环控制器类型 (BUCKBOOST_CURR_CTRL_T)
 * ======================================================================== */

typedef struct {
    int16_t i16_vin_pu;     /* 输入电压（Q12 标幺） */
    int16_t i16_vo_pu;      /* 输出电压（Q12 标幺） */
    int16_t i16_il_pu;      /* 电感电流反馈（Q12 标幺） */
    int16_t i16_iref_pu;    /* 电流参考（Q12 标幺，由电压环写入） */
} BUCKBOOST_CURR_CTRL_INPUT_T;

typedef struct {
    PI_PU_T pi;                 /* 内部 PI 控制器 */
    int16_t i16_iref_prev;      /* 上一周期 iref（Q12） */
    int16_t i16_dIref;          /* 微分项 = iref - iref_prev（Q12） */
    int16_t i16_vpwm_pu;        /* PWM 电压指令（Q12 标幺） */
} BUCKBOOST_CURR_CTRL_INTER_T;

typedef struct {
    uint16_t ui16_duty;         /* 占空比（Q12 无符号） */
    int16_t  i16_vpwm_pu;       /* PWM 电压指令（Q12 标幺） */
    uint16_t ui16_vin_fault;    /* Vin 异常标志 */
} BUCKBOOST_CURR_CTRL_OUTPUT_T;

typedef struct {
    PI_PU_CONFIG_T pi_cfg;      /* PI 参数 */
    int16_t  i16_l_pu;          /* 标幺电感（Q12） */
    int16_t  i16_vout_max;      /* Vpwm 输出上限（Q12） */
    int16_t  i16_vout_min;      /* Vpwm 输出下限（Q12） */
    uint16_t ui16_duty_max;     /* 占空比上限（Q12 无符号） */
    uint16_t ui16_duty_min;     /* 占空比下限（Q12 无符号） */
} BUCKBOOST_CURR_CTRL_CONFIG_T;

typedef struct {
    BUCKBOOST_CURR_CTRL_INPUT_T  input;
    BUCKBOOST_CURR_CTRL_INTER_T  inter;
    BUCKBOOST_CURR_CTRL_OUTPUT_T output;
    BUCKBOOST_CURR_CTRL_CONFIG_T config;
} BUCKBOOST_CURR_CTRL_T;

/* ========================================================================
 * 电压环控制器类型 (VOLT_CTRL_T)
 * ======================================================================== */

typedef struct {
    int16_t i16_vref_pu;    /* 输出电压参考（Q12 标幺） */
    int16_t i16_vo_pu;      /* 输出电压反馈（Q12 标幺） */
    int16_t i16_iload_pu;   /* 负载电流（Q12 标幺） */
    int16_t i16_vin_pu;     /* 输入电压（Q12 标幺，透传给电流环） */
    int16_t i16_il_pu;      /* 电感电流反馈（Q12 标幺，透传给电流环） */
} VOLT_CTRL_INPUT_T;

typedef struct {
    PI_PU_T pi;                     /* 内部 PI 控制器 */
    int16_t i16_iref_pu;            /* 电流参考（Q12） */
    BUCKBOOST_CURR_CTRL_T curr_ctrl;/* 内嵌电流环 */
} VOLT_CTRL_INTER_T;

typedef struct {
    uint16_t ui16_duty;         /* 占空比（Q12 无符号） */
    int16_t  i16_iref_pu;       /* 电流参考（Q12） */
    int16_t  i16_vpwm_pu;       /* PWM 电压指令（Q12） */
    uint16_t ui16_vin_fault;    /* Vin 异常标志 */
} VOLT_CTRL_OUTPUT_T;

typedef struct {
    PI_PU_CONFIG_T pi_cfg;              /* 电压环 PI 参数 */
    int16_t  i16_iref_max;              /* 电流参考上限（Q12） */
    int16_t  i16_iref_min;              /* 电流参考下限（Q12） */
    BUCKBOOST_CURR_CTRL_CONFIG_T curr_cfg;  /* 电流环配置 */
} VOLT_CTRL_CONFIG_T;

typedef struct {
    VOLT_CTRL_INPUT_T  input;
    VOLT_CTRL_INTER_T  inter;
    VOLT_CTRL_OUTPUT_T output;
    VOLT_CTRL_CONFIG_T config;
} VOLT_CTRL_T;

/* ========================================================================
 * 顶层编排类型 (BUCKBOOST_CTRL_T)
 * ======================================================================== */

typedef struct {
    int16_t i16_vin_pu;     /* 输入电压（Q12 标幺） */
    int16_t i16_vo_pu;      /* 输出电压（Q12 标幺） */
    int16_t i16_iload_pu;   /* 负载电流（Q12 标幺） */
    int16_t i16_il_pu;      /* 电感电流反馈（Q12 标幺） */
    int16_t i16_vref_pu;    /* 输出电压参考（Q12 标幺） */
} BUCKBOOST_INPUT_T;

typedef struct {
    uint16_t ui16_duty;         /* 占空比（Q12 无符号） */
    int16_t  i16_iref_pu;       /* 电流参考（Q12） */
    int16_t  i16_vpwm_pu;       /* PWM 电压指令（Q12） */
    uint16_t ui16_vin_fault;    /* Vin 异常标志 */
} BUCKBOOST_OUTPUT_T;

/*
 * 顶层配置：包含物理参数和 PI 自动计算所需的基值
 * 调用方写入物理参数后，通过 BuckBoost_Ctrl_UpdateParam 自动计算 PI 参数
 */
typedef struct {
    /* 物理参数 */
    float L_H;              /* 电感值 (H) */
    float C_F;              /* 电容值 (F) */
    float ts_s;             /* 采样周期 (s) */
    float vbase;            /* 电压基值 (V) */
    float ibase;            /* 电流基值 (A) */
    float PM_deg;           /* 目标相位裕度 (°) */

    /* 手动配置的非 PI 参数 */
    int16_t  i16_kc;                /* 抗饱和增益（Q12，电流环和电压环共用） */
    int16_t  i16_vout_max;          /* 电流环 Vpwm 输出上限（Q12） */
    int16_t  i16_vout_min;          /* 电流环 Vpwm 输出下限（Q12） */
    uint16_t ui16_duty_max;         /* 占空比上限（Q12 无符号） */
    uint16_t ui16_duty_min;         /* 占空比下限（Q12 无符号） */
    int16_t  i16_iref_max;          /* 电流参考上限（Q12） */
    int16_t  i16_iref_min;          /* 电流参考下限（Q12） */
    int16_t  i16_pi_out_max;        /* PI 输出上限（Q12） */
    int16_t  i16_pi_out_min;        /* PI 输出下限（Q12） */
} BUCKBOOST_CONFIG_T;

typedef struct {
    VOLT_CTRL_T volt_ctrl;      /* 内嵌电压环（含电流环） */
} BUCKBOOST_INTER_T;

typedef struct {
    BUCKBOOST_INPUT_T  input;
    BUCKBOOST_INTER_T  inter;
    BUCKBOOST_OUTPUT_T output;
    BUCKBOOST_CONFIG_T config;
} BUCKBOOST_CTRL_T;

#endif /* BUCKBOOST_TYPES_H_ */
