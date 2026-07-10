/*
 * 模块：BuckBoost 控制器公共宏
 * 设计目的：集中定义 Q12 定点宏和 PI 参数计算宏。
 * 设计原理：用 Q12 定点格式替代浮点，减少单片机乘除法时间和内存占用。
 * 设计要点：本文件只放宏，不放类型定义；各模块类型定义在各自的头文件中。
 * 输入：无。
 * 输出：无。
 * 输出给谁用：所有 BuckBoost 算法模块共享这些宏。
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

/* 浮点 → Q12（仅配置期使用，运行时不调用；正负数双向四舍五入） */
#define FLOAT_TO_Q12(x)  ((int16_t)((x) >= 0 \
    ? ((x) * Q12_SCALE + 0.5f) \
    : ((x) * Q12_SCALE - 0.5f)))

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

#endif /* BUCKBOOST_TYPES_H_ */
