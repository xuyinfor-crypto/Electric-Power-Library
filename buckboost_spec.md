# BuckBoost 控制器规格文档 (Stage 2 Rev.5 - Final)

## 1. 概述

纯 Buck 变换器 **Q12 定点标幺**控制算法，独立文件夹，不修改现有代码。

### 1.1 控制方程（Q12 标幺）

```
电压环：  Iref_pu   = PI_volt_out_pu + ILoad_pu
电流环：  Vpwm_pu   = PI_curr_out_pu + Vo_pu + L_pu * dIref_pu
占空比：  Duty      = Vpwm_pu / Vin_pu
PI 公式： PI_out    = Kp * e + ∫(Ki*ts*e) + kc*saterr
离散微分：dIref_pu  = (Iref_pu[k] - Iref_pu[k-1])
```

### 1.2 Q12 定点格式

- Q12：1 位符号 + 3 位整数 + 12 位小数，LSB = 1/4096 ≈ 0.000244
- 存储类型：int16_t（有符号）、uint16_t（无符号）
- 乘法：`(a * b) >> 12`，使用 int32_t 中间变量防溢出
- **全程无浮点运算**

### 1.3 变量命名规则

| 类型 | 前缀 | 示例 |
|------|------|------|
| int16_t | `i16_` | `i16_ref`, `i16_fdb`, `i16_out` |
| uint16_t | `ui16_` | `ui16_duty`, `ui16_vin_fault` |
| int32_t | `i32_` | `i32_tmp`, `i32_duty_q12` |

### 1.4 标幺基值

| 基值 | 定义 | 说明 |
|------|------|------|
| Vbase | 输入额定电压 | 共用，外部配置 |
| Ibase | 输出额定电流 | 外部配置 |
| Lbase | Vbase * Ts / Ibase | 配置期计算 |
| L_pu  | L / Lbase | 标幺电感，Q12 |

---

## 2. 文件结构

```
src/buckboost/
  pi_pu.c                 ← 标幺 PI 控制器
  buckboost_curr_ctrl.c   ← 电流环
  volt_ctrl.c             ← 电压环
  buckboost_ctrl.c        ← 编排层

include/buckboost/
  buckboost_types.h       ← 所有类型定义
  pi_pu.h
  buckboost_curr_ctrl.h
  volt_ctrl.h
  buckboost_ctrl.h
```

---

## 3. 类型定义 (buckboost_types.h)

### 3.1 Q12 基础宏

```c
#include <stdint.h>

#define Q12_SHIFT   12
#define Q12_SCALE   (1 << Q12_SHIFT)           /* 4096 */
#define Q12_ONE     ((int16_t)Q12_SCALE)       /* 1.0 的 Q12 表示 */

/* 浮点 → Q12（仅配置期使用，运行时不调用） */
#define FLOAT_TO_Q12(x)  ((int16_t)((x) * Q12_SCALE + 0.5f))

/* Q12 乘法：(a * b) >> 12，结果仍为 Q12 */
#define Q12_MUL(a, b)    ((int16_t)(((int32_t)(a) * (int32_t)(b)) >> Q12_SHIFT))

/* 限幅宏 */
#define UP_LMT(x, max)   ((x) > (max) ? (max) : (x))
#define DN_LMT(x, min)   ((x) < (min) ? (min) : (x))

/* 除零保护阈值：5% 额定电压 */
#define VIN_MIN_Q12       FLOAT_TO_Q12(0.05f)
```

### 3.2 PI 参数计算宏

#### 电流环与电压环标幺方式对比

| | 电流环 | 电压环 |
|---|---|---|
| 被控对象 | G(s) = 1/(L*s) 积分型 | G(s) = 1/(C*s) 积分型 |
| PI 输出 | 电压（标幺） | 电流（标幺） |
| PI 误差 | 电流误差（标幺） | 电压误差（标幺） |
| 物理 Kp 单位 | Ω (V/A) | S (A/V) |
| 标幺系数 | **Ibase / Vbase** | **Vbase / Ibase** |

#### 电流环 PI 参数宏

```c
#define PI_KP_KI_COEFF  6.4f

/*
 * Buck 电流环 PI 参数自动计算
 * 公式来源：
 *   fcut    = (81.12 - PM_Set) / (270 * Ts)
 *   Kp_phys = 2π * fcut * L          [单位：Ω]
 *   Ki_phys = Kp² / (L * 6.4)        [单位：1/s]
 *   Kp_pu   = Kp_phys * Ibase / Vbase [Q12 无量纲]
 *   Ki_pu   = Ki_phys * ts            [Q12 无量纲，离散积分系数]
 * 参数：kp_out/ki_out=输出(Q12), L_H=电感(H), ts_s=采样周期(s),
 *       PM_deg=相位裕度(°), ibase=电流基值(A), vbase=电压基值(V)
 */
#define BUCK_CURR_PI_CALC(kp_out, ki_out, L_H, ts_s, PM_deg, ibase, vbase)  do { \
    float _fcut   = (81.12f - (PM_deg)) / (270.0f * (ts_s));                     \
    float _kp     = 6.2831853f * _fcut * (L_H);                                   \
    float _ki     = _kp * _kp / ((L_H) * PI_KP_KI_COEFF);                        \
    (kp_out) = FLOAT_TO_Q12(_kp * (ibase) / (vbase));                             \
    (ki_out) = FLOAT_TO_Q12(_ki * (ts_s));                                        \
} while(0)
```

#### 电压环 PI 参数宏

```c
/*
 * 电压环 PI 参数自动计算
 * 公式来源（同电流环，对象换为 1/(C*s)）：
 *   fcut    = (81.12 - PM_Set) / (270 * Ts)
 *   Kp_phys = 2π * fcut * C          [单位：S]
 *   Ki_phys = Kp² / (C * 6.4)        [单位：1/s]
 *   Kp_pu   = Kp_phys * Vbase / Ibase [Q12 无量纲]
 *   Ki_pu   = Ki_phys * ts            [Q12 无量纲，离散积分系数]
 * 参数：kp_out/ki_out=输出(Q12), C_F=电容(F), ts_s=采样周期(s),
 *       PM_deg=相位裕度(°), vbase=电压基值(V), ibase=电流基值(A)
 */
#define VOLT_PI_CALC(kp_out, ki_out, C_F, ts_s, PM_deg, vbase, ibase)  do { \
    float _fcut   = (81.12f - (PM_deg)) / (270.0f * (ts_s));               \
    float _kp     = 6.2831853f * _fcut * (C_F);                             \
    float _ki     = _kp * _kp / ((C_F) * PI_KP_KI_COEFF);                  \
    (kp_out) = FLOAT_TO_Q12(_kp * (vbase) / (ibase));                      \
    (ki_out) = FLOAT_TO_Q12(_ki * (ts_s));                                 \
} while(0)
```

#### 手动标幺转换宏（已知物理 Kp/Ki 时使用）

```c
/* 电流环：物理 Kp(Ω) → Q12 标幺 */
#define CURR_KP_TO_Q12(kp_phys, ibase, vbase) \
    FLOAT_TO_Q12((kp_phys) * (ibase) / (vbase))

/* 电流环：物理 Ki(1/s) → Q12 标幺（已含 ts） */
#define CURR_KI_TO_Q12(ki_phys, ts, ibase, vbase) \
    FLOAT_TO_Q12((ki_phys) * (ts) * (ibase) / (vbase))

/* 电压环：物理 Kp(S) → Q12 标幺 */
#define VOLT_KP_TO_Q12(kp_phys, vbase, ibase) \
    FLOAT_TO_Q12((kp_phys) * (vbase) / (ibase))

/* 电压环：物理 Ki(1/s) → Q12 标幺（已含 ts） */
#define VOLT_KI_TO_Q12(ki_phys, ts, vbase, ibase) \
    FLOAT_TO_Q12((ki_phys) * (ts) * (vbase) / (ibase))
```

### 3.3 标幺 PI 控制器 (PI_PU_T)

#### input

```c
typedef struct {
    int16_t i16_ref;    /* 参考值（Q12 标幺） */
    int16_t i16_fdb;    /* 反馈值（Q12 标幺） */
} PI_PU_INPUT_T;
```

#### inter

```c
typedef struct {
    int16_t i16_e;      /* 误差 = ref - fdb */
    int16_t i16_up;     /* 比例项 = kp * e */
    int16_t i16_ui;     /* 积分项（状态，跨周期保持） */
    int16_t i16_uprsat; /* 饱和前输出 = up + ui */
    int16_t i16_saterr; /* 饱和误差 = out - uprsat */
} PI_PU_INTER_T;
```

#### output

```c
typedef struct {
    int16_t i16_out;    /* 饱和后输出（Q12 标幺） */
} PI_PU_OUTPUT_T;
```

#### config

```c
typedef struct {
    int16_t i16_kp;     /* 比例增益（Q12） */
    int16_t i16_ki;     /* 积分增益 = Ki*ts（Q12，配置期计算） */
    int16_t i16_kc;     /* 抗饱和增益（Q12） */
    int16_t i16_out_max;/* 输出上限（Q12） */
    int16_t i16_out_min;/* 输出下限（Q12） */
} PI_PU_CONFIG_T;
```

#### 对象

```c
typedef struct {
    PI_PU_INPUT_T  input;
    PI_PU_INTER_T  inter;
    PI_PU_OUTPUT_T output;
    PI_PU_CONFIG_T config;
} PI_PU_T;
```

---

### 3.4 电流环控制器 (BUCKBOOST_CURR_CTRL_T)

#### input

```c
typedef struct {
    int16_t i16_vin_pu;     /* 输入电压（Q12 标幺） */
    int16_t i16_vo_pu;      /* 输出电压（Q12 标幺） */
    int16_t i16_il_pu;      /* 电感电流反馈（Q12 标幺） */
    int16_t i16_iref_pu;    /* 电流参考（Q12 标幺，由电压环写入） */
} BUCKBOOST_CURR_CTRL_INPUT_T;
```

#### inter

```c
typedef struct {
    PI_PU_T pi;                 /* 内部 PI 控制器 */
    int16_t i16_iref_prev;      /* 上一周期 iref（Q12，用于 dIref/dt） */
    int16_t i16_dIref;          /* 微分项 = iref - iref_prev（Q12） */
    int16_t i16_vpwm_pu;        /* PWM 电压指令（Q12 标幺，限幅后） */
} BUCKBOOST_CURR_CTRL_INTER_T;
```

#### output

```c
typedef struct {
    uint16_t ui16_duty;         /* 占空比（Q12 无符号，[0, 4096]→[0, 1]） */
    int16_t  i16_vpwm_pu;       /* PWM 电压指令（Q12 标幺，调试用） */
    uint16_t ui16_vin_fault;    /* Vin 异常标志：0=正常, 1=过低 */
} BUCKBOOST_CURR_CTRL_OUTPUT_T;
```

#### config

```c
typedef struct {
    PI_PU_CONFIG_T pi_cfg;      /* PI 参数 */
    int16_t  i16_l_pu;          /* 标幺电感（Q12） */
    int16_t  i16_vout_max;      /* Vpwm 输出上限（Q12） */
    int16_t  i16_vout_min;      /* Vpwm 输出下限（Q12） */
    uint16_t ui16_duty_max;     /* 占空比上限（Q12 无符号） */
    uint16_t ui16_duty_min;     /* 占空比下限（Q12 无符号） */
} BUCKBOOST_CURR_CTRL_CONFIG_T;
```

#### 对象

```c
typedef struct {
    BUCKBOOST_CURR_CTRL_INPUT_T  input;
    BUCKBOOST_CURR_CTRL_INTER_T  inter;
    BUCKBOOST_CURR_CTRL_OUTPUT_T output;
    BUCKBOOST_CURR_CTRL_CONFIG_T config;
} BUCKBOOST_CURR_CTRL_T;
```

---

### 3.5 电压环控制器 (VOLT_CTRL_T)

#### input

```c
typedef struct {
    int16_t i16_vref_pu;    /* 输出电压参考（Q12 标幺） */
    int16_t i16_vo_pu;      /* 输出电压反馈（Q12 标幺） */
    int16_t i16_iload_pu;   /* 负载电流（Q12 标幺） */
    int16_t i16_vin_pu;     /* 输入电压（Q12 标幺，透传给电流环） */
    int16_t i16_il_pu;      /* 电感电流反馈（Q12 标幺，透传给电流环） */
} VOLT_CTRL_INPUT_T;
```

#### inter

```c
typedef struct {
    PI_PU_T pi;                     /* 内部 PI 控制器 */
    int16_t i16_iref_pu;            /* 电流参考 = pi.out + iload（Q12） */
    BUCKBOOST_CURR_CTRL_T curr_ctrl;/* 内嵌电流环 */
} VOLT_CTRL_INTER_T;
```

#### output

```c
typedef struct {
    uint16_t ui16_duty;         /* 占空比（Q12 无符号） */
    int16_t  i16_iref_pu;       /* 电流参考（Q12，调试用） */
    int16_t  i16_vpwm_pu;       /* PWM 电压指令（Q12，调试用） */
    uint16_t ui16_vin_fault;    /* Vin 异常标志 */
} VOLT_CTRL_OUTPUT_T;
```

#### config

```c
typedef struct {
    PI_PU_CONFIG_T pi_cfg;              /* 电压环 PI 参数 */
    int16_t  i16_iref_max;              /* 电流参考上限（Q12） */
    int16_t  i16_iref_min;              /* 电流参考下限（Q12） */
    BUCKBOOST_CURR_CTRL_CONFIG_T curr_cfg;  /* 电流环配置 */
} VOLT_CTRL_CONFIG_T;
```

#### 对象

```c
typedef struct {
    VOLT_CTRL_INPUT_T  input;
    VOLT_CTRL_INTER_T  inter;
    VOLT_CTRL_OUTPUT_T output;
    VOLT_CTRL_CONFIG_T config;
} VOLT_CTRL_T;
```

---

### 3.6 顶层编排 (BUCKBOOST_CTRL_T)

#### input

```c
typedef struct {
    int16_t i16_vin_pu;     /* 输入电压（Q12 标幺） */
    int16_t i16_vo_pu;      /* 输出电压（Q12 标幺） */
    int16_t i16_iload_pu;   /* 负载电流（Q12 标幺） */
    int16_t i16_il_pu;      /* 电感电流反馈（Q12 标幺） */
    int16_t i16_vref_pu;    /* 输出电压参考（Q12 标幺） */
} BUCKBOOST_INPUT_T;
```

#### inter

```c
typedef struct {
    VOLT_CTRL_T volt_ctrl;  /* 内嵌电压环（含电流环） */
} BUCKBOOST_INTER_T;
```

#### output

```c
typedef struct {
    uint16_t ui16_duty;         /* 占空比（Q12 无符号） */
    int16_t  i16_iref_pu;       /* 电流参考（Q12，调试用） */
    int16_t  i16_vpwm_pu;       /* PWM 电压指令（Q12，调试用） */
    uint16_t ui16_vin_fault;    /* Vin 异常标志 */
} BUCKBOOST_OUTPUT_T;
```

#### config

```c
typedef struct {
    VOLT_CTRL_CONFIG_T volt_cfg;    /* 电压环配置（含电流环配置） */
} BUCKBOOST_CONFIG_T;
```

#### 对象

```c
typedef struct {
    BUCKBOOST_INPUT_T  input;
    BUCKBOOST_INTER_T  inter;
    BUCKBOOST_OUTPUT_T output;
    BUCKBOOST_CONFIG_T config;
} BUCKBOOST_CTRL_T;
```

---

## 4. 函数接口

### 4.1 PI_PU (pi_pu.c / pi_pu.h)

```c
void Pi_Pu_Init(PI_PU_T *p_pi);
void Pi_Pu_Calc(PI_PU_T *p_pi);
```

**Pi_Pu_Calc 流程：**
```
p_pi->inter.i16_e      = p_pi->input.i16_ref - p_pi->input.i16_fdb
p_pi->inter.i16_up     = Q12_MUL(p_pi->config.i16_kp, p_pi->inter.i16_e)
p_pi->inter.i16_ui     = p_pi->inter.i16_ui
                         + Q12_MUL(p_pi->config.i16_ki, p_pi->inter.i16_e)
                         + Q12_MUL(p_pi->config.i16_kc, p_pi->inter.i16_saterr)
p_pi->inter.i16_uprsat = p_pi->inter.i16_up + p_pi->inter.i16_ui
i16_tmp                = UP_LMT(DN_LMT(p_pi->inter.i16_uprsat,
                             p_pi->config.i16_out_min), p_pi->config.i16_out_max)
p_pi->output.i16_out   = i16_tmp
p_pi->inter.i16_saterr = i16_tmp - p_pi->inter.i16_uprsat
```

### 4.2 电流环 (buckboost_curr_ctrl.c / buckboost_curr_ctrl.h)

```c
void BuckBoost_Curr_Ctrl_Init(BUCKBOOST_CURR_CTRL_T *p_curr_ctrl);
void BuckBoost_Curr_Ctrl_Run(
    BUCKBOOST_CURR_CTRL_T *p_curr_ctrl,
    const BUCKBOOST_CURR_CTRL_INPUT_T *p_input,
    BUCKBOOST_CURR_CTRL_OUTPUT_T *p_output
);
```

**BuckBoost_Curr_Ctrl_Run 流程：**
```
1. 写入 PI 参考：p_curr_ctrl->inter.pi.input.i16_ref = p_input->i16_iref_pu
2. 写入 PI 反馈：p_curr_ctrl->inter.pi.input.i16_fdb = p_input->i16_il_pu
3. PI 计算：Pi_Pu_Calc(&p_curr_ctrl->inter.pi)
4. 计算 dIref：
   p_curr_ctrl->inter.i16_dIref = p_input->i16_iref_pu - p_curr_ctrl->inter.i16_iref_prev
5. 保存 iref_prev：
   p_curr_ctrl->inter.i16_iref_prev = p_input->i16_iref_pu
6. 计算 Vpwm：
   i16_vpwm = p_curr_ctrl->inter.pi.output.i16_out
            + p_input->i16_vo_pu
            + Q12_MUL(p_curr_ctrl->config.i16_l_pu, p_curr_ctrl->inter.i16_dIref)
7. 限幅 Vpwm：
   i16_vpwm = UP_LMT(DN_LMT(i16_vpwm,
                  p_curr_ctrl->config.i16_vout_min), p_curr_ctrl->config.i16_vout_max)
8. 保存 vpwm：p_curr_ctrl->inter.i16_vpwm_pu = i16_vpwm
9. 除零保护：
   if (p_input->i16_vin_pu < VIN_MIN_Q12) {
       p_output->ui16_duty = 0;
       p_output->ui16_vin_fault = 1;
       return;
   }
10. 计算占空比（Q12 除法）：
    i32_duty_q12 = ((int32_t)i16_vpwm << Q12_SHIFT) / p_input->i16_vin_pu
    i32_duty_q12 = UP_LMT(DN_LMT(i32_duty_q12,
                       p_curr_ctrl->config.ui16_duty_min), p_curr_ctrl->config.ui16_duty_max)
11. 输出：
    p_output->ui16_duty      = (uint16_t)i32_duty_q12
    p_output->i16_vpwm_pu    = i16_vpwm
    p_output->ui16_vin_fault = 0
```

### 4.3 电压环 (volt_ctrl.c / volt_ctrl.h)

```c
void Volt_Ctrl_Init(VOLT_CTRL_T *p_volt_ctrl);
void Volt_Ctrl_Run(
    VOLT_CTRL_T *p_volt_ctrl,
    const VOLT_CTRL_INPUT_T *p_input,
    VOLT_CTRL_OUTPUT_T *p_output
);
```

**Volt_Ctrl_Run 流程：**
```
1. 写入 PI 参考：p_volt_ctrl->inter.pi.input.i16_ref = p_input->i16_vref_pu
2. 写入 PI 反馈：p_volt_ctrl->inter.pi.input.i16_fdb = p_input->i16_vo_pu
3. PI 计算：Pi_Pu_Calc(&p_volt_ctrl->inter.pi)
4. 电流参考：i16_iref = p_volt_ctrl->inter.pi.output.i16_out + p_input->i16_iload_pu
5. 限幅 iref：
   i16_iref = UP_LMT(DN_LMT(i16_iref,
                  p_volt_ctrl->config.i16_iref_min), p_volt_ctrl->config.i16_iref_max)
6. 保存 iref：p_volt_ctrl->inter.i16_iref_pu = i16_iref
7. 构造电流环输入：
   curr_input.i16_vin_pu  = p_input->i16_vin_pu
   curr_input.i16_vo_pu   = p_input->i16_vo_pu
   curr_input.i16_il_pu   = p_input->i16_il_pu
   curr_input.i16_iref_pu = i16_iref
8. 调用电流环：
   BuckBoost_Curr_Ctrl_Run(&p_volt_ctrl->inter.curr_ctrl, &curr_input, &curr_output)
9. 输出：
   p_output->ui16_duty      = curr_output.ui16_duty
   p_output->i16_iref_pu    = i16_iref
   p_output->i16_vpwm_pu    = curr_output.i16_vpwm_pu
   p_output->ui16_vin_fault = curr_output.ui16_vin_fault
```

### 4.4 编排层 (buckboost_ctrl.c / buckboost_ctrl.h)

```c
void BuckBoost_Ctrl_Init(BUCKBOOST_CTRL_T *p_ctrl);
void BuckBoost_Ctrl_Run(
    BUCKBOOST_CTRL_T *p_ctrl,
    const BUCKBOOST_INPUT_T *p_input,
    BUCKBOOST_OUTPUT_T *p_output
);
```

**BuckBoost_Ctrl_Run 流程：**
```
1. Vin 保护：
   if (p_input->i16_vin_pu < VIN_MIN_Q12) {
       p_output->ui16_duty = 0;
       p_output->ui16_vin_fault = 1;
       return;
   }
2. 构造电压环输入：
   volt_input.i16_vref_pu  = p_input->i16_vref_pu
   volt_input.i16_vo_pu    = p_input->i16_vo_pu
   volt_input.i16_iload_pu = p_input->i16_iload_pu
   volt_input.i16_vin_pu   = p_input->i16_vin_pu
   volt_input.i16_il_pu    = p_input->i16_il_pu
3. 调用电压环：Volt_Ctrl_Run(&p_ctrl->inter.volt_ctrl, &volt_input, &volt_output)
4. 输出：
   p_output->ui16_duty      = volt_output.ui16_duty
   p_output->i16_iref_pu    = volt_output.i16_iref_pu
   p_output->i16_vpwm_pu    = volt_output.i16_vpwm_pu
   p_output->ui16_vin_fault = volt_output.ui16_vin_fault
```

---

## 5. 配置期使用示例

```c
/* 假设系统参数：L=100μH, C=470μF, Ts=100μs, PM=60° */
/* 假设基值：Vbase=48V, Ibase=10A */

BUCKBOOST_CTRL_T ctrl;
BuckBoost_Ctrl_Init(&ctrl);

/* ---------- 电流环 PI 参数（自动计算） ---------- */
BUCK_CURR_PI_CALC(
    ctrl.config.volt_cfg.curr_cfg.pi_cfg.i16_kp,
    ctrl.config.volt_cfg.curr_cfg.pi_cfg.i16_ki,
    100e-6f,    /* L = 100μH */
    100e-6f,    /* ts = 100μs */
    60.0f,      /* PM = 60° */
    10.0f,      /* ibase = 10A */
    48.0f       /* vbase = 48V */
);
ctrl.config.volt_cfg.curr_cfg.pi_cfg.i16_kc      = FLOAT_TO_Q12(0.1f);
ctrl.config.volt_cfg.curr_cfg.pi_cfg.i16_out_max  = Q12_ONE;
ctrl.config.volt_cfg.curr_cfg.pi_cfg.i16_out_min  = -Q12_ONE;

/* ---------- 电压环 PI 参数（自动计算） ---------- */
VOLT_PI_CALC(
    ctrl.config.volt_cfg.pi_cfg.i16_kp,
    ctrl.config.volt_cfg.pi_cfg.i16_ki,
    470e-6f,    /* C = 470μF */
    100e-6f,    /* ts = 100μs */
    60.0f,      /* PM = 60° */
    48.0f,      /* vbase = 48V */
    10.0f       /* ibase = 10A */
);
ctrl.config.volt_cfg.pi_cfg.i16_kc      = FLOAT_TO_Q12(0.1f);
ctrl.config.volt_cfg.pi_cfg.i16_out_max  = Q12_ONE;
ctrl.config.volt_cfg.pi_cfg.i16_out_min  = -Q12_ONE;

/* ---------- 电流环其他参数 ---------- */
ctrl.config.volt_cfg.curr_cfg.i16_l_pu       = FLOAT_TO_Q12(
    100e-6f / LBASE_PHYS(48.0f, 100e-6f, 10.0f)
);
ctrl.config.volt_cfg.curr_cfg.i16_vout_max   = Q12_ONE;
ctrl.config.volt_cfg.curr_cfg.i16_vout_min   = -Q12_ONE;
ctrl.config.volt_cfg.curr_cfg.ui16_duty_max  = Q12_ONE;
ctrl.config.volt_cfg.curr_cfg.ui16_duty_min  = 0;

/* ---------- 电压环限幅 ---------- */
ctrl.config.volt_cfg.i16_iref_max = Q12_ONE;
ctrl.config.volt_cfg.i16_iref_min = -Q12_ONE;
```

---

## 6. 初始化行为

| 变量 | 初始值 |
|------|--------|
| PI_PU_T.inter 全部 | 0 |
| PI_PU_T.output.i16_out | 0 |
| BUCKBOOST_CURR_CTRL_T.inter.i16_iref_prev | 0 |
| BUCKBOOST_CURR_CTRL_T.config.ui16_duty_max | Q12_ONE (4096) |
| BUCKBOOST_CURR_CTRL_T.config.ui16_duty_min | 0 |
| 输出 ui16_duty | 0 |
| 输出 ui16_vin_fault | 0 |

---

## 7. 安全措施

| 风险 | 措施 | 位置 |
|------|------|------|
| Vin=0 除零 | i16_vin_pu < VIN_MIN_Q12 时 duty=0 + fault | BuckBoost_Curr_Ctrl_Run |
| Duty 越界 | UP_LMT/DN_LMT 限幅 [duty_min, duty_max] | BuckBoost_Curr_Ctrl_Run |
| PI 积分饱和 | kc*saterr 抗饱和（back-calculation） | Pi_Pu_Calc |
| Iref 越界 | UP_LMT/DN_LMT 限幅 [iref_min, iref_max] | Volt_Ctrl_Run |
| Vpwm 越界 | UP_LMT/DN_LMT 限幅 [vout_min, vout_max] | BuckBoost_Curr_Ctrl_Run |
| Q12 乘法溢出 | 中间结果用 int32_t | Q12_MUL 宏 |

---

## 8. 少数意见记录

| # | 来源 | 意见 | 决策 |
|---|------|------|------|
| 1 | 架构师 | UPPERCASE_T 与现有 UPPERCASE 不一致 | 按用户选择执行 |
| 2 | 架构师 | PI_PU 与 PID 功能重叠 | 按用户选择新建（语义不同） |
| 3 | 架构师 | UP_LMT/DN_LMT 与现有 sat() 冗余 | 按用户选择用宏 |
| 4 | 架构师 | 子目录需更新构建脚本 | 已知风险，执行时处理 |
| 5 | 安全工程师 | dIref/dt 需要低通滤波 | 初版不加，后续可加 |
| 6 | 算法专家 | 电压环建议分频执行 | 初版同频，后续可加分频 |
