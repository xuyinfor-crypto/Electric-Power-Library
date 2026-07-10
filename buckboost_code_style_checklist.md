# BuckBoost 模块代码风格清单

## 1. 命名规范

### 1.1 类型命名：UPPERCASE_T

```c
/* ✅ 正确 */
typedef struct { ... } PI_PU_T;
typedef struct { ... } BUCKBOOST_CURR_CTRL_T;
typedef struct { ... } VOLT_CTRL_CONFIG_T;

/* ❌ 错误 */
typedef struct { ... } pi_pu_t;           /* 小写 */
typedef struct { ... } BUCKBOOST_CURR_CTRL;  /* 缺 _T */
```

### 1.2 函数命名：PascalCase

```c
/* ✅ 正确 */
void Pi_Pu_Init(PI_PU_T *p_pi);
void BuckBoost_Curr_Ctrl_Run(BUCKBOOST_CURR_CTRL_T *p_curr_ctrl);
void BuckBoost_Ctrl_UpdateParam(BUCKBOOST_CTRL_T *p_ctrl);

/* ❌ 错误 */
void pi_pu_init(PI_PU_T *p_pi);           /* 全小写 */
void buckBoostCurrCtrlRun(...);            /* 驼峰 */
```

### 1.3 指针参数命名：p_ + 模块名

```c
/* ✅ 正确 */
void Pi_Pu_Calc(PI_PU_T *p_pi);
void BuckBoost_Curr_Ctrl_Run(BUCKBOOST_CURR_CTRL_T *p_curr_ctrl);
void Volt_Ctrl_Run(VOLT_CTRL_T *p_volt_ctrl);
void BuckBoost_Ctrl_Run(BUCKBOOST_CTRL_T *p_ctrl);

/* ❌ 错误 */
void Pi_Pu_Calc(PI_PU_T *obj);            /* obj 无意义 */
void BuckBoost_Curr_Ctrl_Run(BUCKBOOST_CURR_CTRL_T *p);  /* p 太短 */
```

### 1.4 局部变量命名：类型前缀

| 类型 | 前缀 | 示例 |
|------|------|------|
| int16_t | `i16_` | `i16_vpwm`, `i16_iref`, `i16_tmp` |
| uint16_t | `ui16_` | `ui16_duty`, `ui16_vin_fault` |
| int32_t | `i32_` | `i32_duty_q12`, `i32_tmp` |
| float | `_` (下划线开头) | `_fcut`, `_kp`, `_ki`（仅配置期） |

```c
/* ✅ 正确 */
int16_t  i16_vpwm;
uint16_t ui16_duty;
int32_t  i32_duty_q12;
float    _fcut;                          /* 配置期临时变量 */

/* ❌ 错误 */
int16_t  vpwm;                           /* 缺类型前缀 */
uint16_t duty;
int32_t  duty_q12;
```

### 1.5 结构体成员命名：类型前缀

```c
/* ✅ 正确 */
typedef struct {
    int16_t  i16_ref;
    int16_t  i16_fdb;
    uint16_t ui16_duty;
    uint16_t ui16_vin_fault;
} EXAMPLE_T;

/* ❌ 错误 */
typedef struct {
    int16_t  ref;                        /* 缺类型前缀 */
    uint16_t duty;
} EXAMPLE_T;
```

---

## 2. 模块结构

### 2.1 文件组织

```
include/buckboost/
  buckboost_types.h       ← 仅公共宏（Q12、限幅、PI 计算宏）
  pi_pu.h                 ← PI_PU_T 类型 + 函数声明
  buckboost_curr_ctrl.h   ← BUCKBOOST_CURR_CTRL_T 类型 + 函数声明
  volt_ctrl.h             ← VOLT_CTRL_T 类型 + 函数声明
  buckboost_ctrl.h        ← BUCKBOOST_CTRL_T 类型 + 函数声明

src/buckboost/
  pi_pu.c                 ← #include "pi_pu.h"
  buckboost_curr_ctrl.c   ← #include "buckboost_curr_ctrl.h"
  volt_ctrl.c             ← #include "volt_ctrl.h"
  buckboost_ctrl.c        ← #include "buckboost_ctrl.h"
```

### 2.2 Include 链

```
buckboost_types.h  ← 不 include 任何模块头文件
    ↑
  pi_pu.h          ← #include "buckboost_types.h"
    ↑
buckboost_curr_ctrl.h  ← #include "pi_pu.h"
    ↑
  volt_ctrl.h      ← #include "buckboost_curr_ctrl.h"
    ↑
buckboost_ctrl.h   ← #include "volt_ctrl.h"
```

**.c 文件只 include 自身 .h**，依赖通过链式传递。

### 2.3 每个模块的类型结构

每个模块的 .h 文件定义 4 个类型（按顺序）：

```c
/* 1. 输入 */
typedef struct { ... } MODULE_INPUT_T;

/* 2. 中间状态 */
typedef struct { ... } MODULE_INTER_T;

/* 3. 输出 */
typedef struct { ... } MODULE_OUTPUT_T;

/* 4. 配置 */
typedef struct { ... } MODULE_CONFIG_T;

/* 5. 对象（聚合以上 4 个） */
typedef struct {
    MODULE_INPUT_T  input;
    MODULE_INTER_T  inter;
    MODULE_OUTPUT_T output;
    MODULE_CONFIG_T config;
} MODULE_T;
```

### 2.4 函数接口

每个模块提供 2-3 个函数：

```c
/* 初始化：清零所有字段 */
void Module_Init(MODULE_T *p_module);

/* 参数更新（可选）：自动计算 PI 参数 */
void Module_UpdateParam(MODULE_T *p_module);

/* 运行：只传对象指针，input/output 是对象成员 */
void Module_Run(MODULE_T *p_module);
```

**Run 函数签名只传对象指针，不传 input/output 参数。**

### 2.5 模块嵌套（"继承"）

低层模块作为高层模块 inter 的成员，形成层级包含关系。

#### 嵌套层级图

```
BUCKBOOST_CTRL_T
  └── inter.volt_ctrl : VOLT_CTRL_T
        ├── inter.pi : PI_PU_T              ← 电压环自己的 PI
        └── inter.curr_ctrl : BUCKBOOST_CURR_CTRL_T
              └── inter.pi : PI_PU_T        ← 电流环自己的 PI
```

#### 嵌套定义示例

```c
/* 最底层：PI 控制器 */
typedef struct {
    PI_PU_INPUT_T  input;
    PI_PU_INTER_T  inter;
    PI_PU_OUTPUT_T output;
    PI_PU_CONFIG_T config;
} PI_PU_T;

/* 中间层：电流环，inter 中嵌入 PI_PU_T */
typedef struct {
    BUCKBOOST_CURR_CTRL_INPUT_T  input;
    BUCKBOOST_CURR_CTRL_INTER_T  inter;   /* 含 PI_PU_T pi */
    BUCKBOOST_CURR_CTRL_OUTPUT_T output;
    BUCKBOOST_CURR_CTRL_CONFIG_T config;
} BUCKBOOST_CURR_CTRL_T;

/* 中间层：电压环，inter 中嵌入 PI_PU_T + BUCKBOOST_CURR_CTRL_T */
typedef struct {
    VOLT_CTRL_INPUT_T  input;
    VOLT_CTRL_INTER_T  inter;              /* 含 PI_PU_T pi + BUCKBOOST_CURR_CTRL_T curr_ctrl */
    VOLT_CTRL_OUTPUT_T output;
    VOLT_CTRL_CONFIG_T config;
} VOLT_CTRL_T;

/* 最高层：编排层，inter 中嵌入 VOLT_CTRL_T */
typedef struct {
    BUCKBOOST_INPUT_T  input;
    BUCKBOOST_INTER_T  inter;              /* 含 VOLT_CTRL_T volt_ctrl */
    BUCKBOOST_OUTPUT_T output;
    BUCKBOOST_CONFIG_T config;
} BUCKBOOST_CTRL_T;
```

#### 嵌套访问路径

```c
/* 访问电流环 PI 的积分项 */
p_ctrl->inter.volt_ctrl.inter.curr_ctrl.inter.pi.inter.i16_ui

/* 访问电流环的占空比输出 */
p_ctrl->inter.volt_ctrl.inter.curr_ctrl.output.ui16_duty

/* 访问电压环的电流参考 */
p_ctrl->inter.volt_ctrl.inter.i16_iref_pu
```

#### Init 调用链：自底向上

```c
/* 高层 Init 调用低层 Init */
void BuckBoost_Ctrl_Init(BUCKBOOST_CTRL_T *p_ctrl)
{
    Volt_Ctrl_Init(&p_ctrl->inter.volt_ctrl);    /* 电压环 Init */
    /* Volt_Ctrl_Init 内部会调用：
     *   Pi_Pu_Init(&p_volt_ctrl->inter.pi);
     *   BuckBoost_Curr_Ctrl_Init(&p_volt_ctrl->inter.curr_ctrl);
     *     └── Pi_Pu_Init(&p_curr_ctrl->inter.pi);
     */
}
```

#### Run 调用链：自顶向下

```c
/* 高层 Run 调用低层 Run */
void BuckBoost_Ctrl_Run(BUCKBOOST_CTRL_T *p_ctrl)
{
    Volt_Ctrl_Run(&p_ctrl->inter.volt_ctrl);
    /* Volt_Ctrl_Run 内部会调用：
     *   Pi_Pu_Calc(&p_volt_ctrl->inter.pi);         ← 电压环 PI
     *   BuckBoost_Curr_Ctrl_Run(&p_volt_ctrl->inter.curr_ctrl);
     *     └── Pi_Pu_Calc(&p_curr_ctrl->inter.pi);   ← 电流环 PI
     */
}
```

#### UpdateParam 配置同步：自顶向下逐层传递

```c
void BuckBoost_Ctrl_UpdateParam(BUCKBOOST_CTRL_T *p_ctrl)
{
    /* 1. 计算 PI 参数（从物理参数 L, C, ts, PM 推导 kp, ki） */
    BUCK_CURR_PI_CALC(i16_curr_kp, i16_curr_ki, ...);
    VOLT_PI_CALC(i16_volt_kp, i16_volt_ki, ...);

    /* 2. 写入电压环 config（含电流环 config） */
    p_ctrl->inter.volt_ctrl.config.curr_cfg.pi_cfg.i16_kp = i16_curr_kp;
    p_ctrl->inter.volt_ctrl.config.curr_cfg.pi_cfg.i16_ki = i16_curr_ki;
    p_ctrl->inter.volt_ctrl.config.pi_cfg.i16_kp = i16_volt_kp;
    p_ctrl->inter.volt_ctrl.config.pi_cfg.i16_ki = i16_volt_ki;

    /* 3. 同步 config 到内嵌模块的 inter */
    p_ctrl->inter.volt_ctrl.inter.curr_ctrl.config =
        p_ctrl->inter.volt_ctrl.config.curr_cfg;
    p_ctrl->inter.volt_ctrl.inter.curr_ctrl.inter.pi.config =
        p_ctrl->inter.volt_ctrl.config.curr_cfg.pi_cfg;
    p_ctrl->inter.volt_ctrl.inter.pi.config =
        p_ctrl->inter.volt_ctrl.config.pi_cfg;
}
```

#### 规则总结

| 规则 | 说明 |
|------|------|
| 嵌套位置 | 低层模块放在高层 inter 中，不放在 input/output |
| Init 顺序 | 高层 Init 调用低层 Init（自底向上清零） |
| Run 顺序 | 高层 Run 调用低层 Run（自顶向下执行） |
| config 同步 | UpdateParam 中自顶向下逐层复制 config |
| Run 中不同步 | config 在 UpdateParam 中已同步，Run 中直接使用 |
| 输入透传 | 高层 Run 将自身 input 透传到低层 input |
| 输出收集 | 高层 Run 从低层 output 收集到自身 output |

---

## 3. 编码规范

### 3.1 头文件注释（8 行标准化块）

```c
/*
 * 模块：[模块名]
 * 设计目的：[一句话说明]
 * 设计原理：[控制策略或算法原理]
 * 设计要点：[关键实现细节]
 * 输入：[input 字段列表或来源]
 * 输出：[output 字段列表或去向]
 * 输出给谁用：[下游模块]
 */
```

### 3.2 Q12 定点运算

```c
/* ✅ 正确：全程 Q12，无浮点 */
i16_up = Q12_MUL(p_pi->config.i16_kp, p_pi->inter.i16_e);
i16_vpwm = i16_out + i16_vo + Q12_MUL(i16_l_pu, i16_dIref);
i32_duty_q12 = ((int32_t)i16_vpwm << Q12_SHIFT) / i16_vin;

/* ❌ 错误：运行时浮点 */
float vpwm = (float)i16_out / 4096.0f * ...;
```

### 3.3 限幅宏

```c
/* ✅ 正确：先限下再限上 */
i16_tmp = DN_LMT(i16_uprsat, p_pi->config.i16_out_min);
i16_tmp = UP_LMT(i16_tmp, p_pi->config.i16_out_max);

/* ❌ 错误：使用 sat() 函数 */
i16_tmp = sat(i16_uprsat, out_max, out_min);
```

### 3.4 空指针检查

```c
/* ✅ 正确：用 0 而非 NULL */
if(p_pi == 0) {
    return;
}

/* ❌ 错误 */
if(p_pi == NULL) { ... }
if(!p_pi) { ... }
```

### 3.5 Init 函数：显式清零

```c
/* ✅ 正确：逐字段赋零 */
void Pi_Pu_Init(PI_PU_T *p_pi)
{
    if(p_pi == 0) { return; }
    p_pi->input.i16_ref = 0;
    p_pi->input.i16_fdb = 0;
    p_pi->inter.i16_e      = 0;
    p_pi->inter.i16_up     = 0;
    p_pi->inter.i16_ui     = 0;
    p_pi->inter.i16_uprsat = 0;
    p_pi->inter.i16_saterr = 0;
    p_pi->output.i16_out = 0;
    p_pi->config.i16_kp      = 0;
    p_pi->config.i16_ki      = 0;
    p_pi->config.i16_kc      = 0;
    p_pi->config.i16_out_max = 0;
    p_pi->config.i16_out_min = 0;
}

/* ❌ 错误 */
memset(p_pi, 0, sizeof(PI_PU_T));        /* 不用 memset */
```

### 3.6 Run 函数：调用方式

```c
/* ✅ 正确：写入 input → 调用 Run → 读取 output */
p_ctrl->input.i16_vin_pu  = ...;
p_ctrl->input.i16_vo_pu   = ...;
p_ctrl->input.i16_il_pu   = ...;
p_ctrl->input.i16_vref_pu = ...;
BuckBoost_Ctrl_Run(p_ctrl);
duty = p_ctrl->output.ui16_duty;

/* ❌ 错误：传 input/output 参数 */
BuckBoost_Ctrl_Run(p_ctrl, &input, &output);
```

### 3.7 内嵌模块的 config 同步

```c
/* ✅ 正确：在 UpdateParam 中同步 config 到内嵌模块 */
p_ctrl->inter.volt_ctrl.config.curr_cfg = ...;
p_ctrl->inter.volt_ctrl.inter.curr_ctrl.config = p_ctrl->inter.volt_ctrl.config.curr_cfg;

/* Run 中不需要再同步，UpdateParam 已完成 */
```

---

## 4. PI 参数计算

### 4.1 自动计算宏（配置期使用）

```c
/* 电流环 */
BUCK_CURR_PI_CALC(kp_out, ki_out, L_H, ts_s, PM_deg, ibase, vbase);

/* 电压环 */
VOLT_PI_CALC(kp_out, ki_out, C_F, ts_s, PM_deg, vbase, ibase);
```

### 4.2 PI 公式

```
e      = ref - fdb
up     = kp * e
ui     = ui + ki * ts * e + kc * saterr    ← back-calculation 抗饱和
uprsat = up + ui
out    = clamp(uprsat, out_min, out_max)
saterr = out - uprsat
```

### 4.3 抗饱和：back-calculation

```c
/* ✅ 正确 */
p_pi->inter.i16_ui = p_pi->inter.i16_ui
                   + Q12_MUL(p_pi->config.i16_ki, p_pi->inter.i16_e)
                   + Q12_MUL(p_pi->config.i16_kc, p_pi->inter.i16_saterr);

/* ❌ 错误：无抗饱和 */
p_pi->inter.i16_ui = p_pi->inter.i16_ui
                   + Q12_MUL(p_pi->config.i16_ki, p_pi->inter.i16_e);
```

---

## 5. 安全措施

| 措施 | 位置 | 实现 |
|------|------|------|
| Vin 除零保护 | BuckBoost_Curr_Ctrl_Run | `if (vin < VIN_MIN_Q12) { duty=0; fault=1; }` |
| Duty 硬限幅 | BuckBoost_Curr_Ctrl_Run | `DN_LMT/UP_LMT [duty_min, duty_max]` |
| Vpwm 限幅 | BuckBoost_Curr_Ctrl_Run | `DN_LMT/UP_LMT [vout_min, vout_max]` |
| Iref 限幅 | Volt_Ctrl_Run | `DN_LMT/UP_LMT [iref_min, iref_max]` |
| PI 抗饱和 | Pi_Pu_Calc | `kc * saterr` back-calculation |
| Q12 乘法防溢出 | Q12_MUL 宏 | 中间结果用 int32_t |

---

## 6. 禁止事项

| 禁止 | 原因 |
|------|------|
| 运行时浮点运算 | 单片机性能和内存 |
| `NULL` | 用 `0` 替代 |
| `memset` 初始化 | 逐字段显式清零 |
| `obj` 作参数名 | 用 `p_模块名` |
| 修改现有库代码 | 完全独立 |
| `sat()` 函数 | 用 `UP_LMT/DN_LMT` 宏 |
| Run 函数传 input/output 参数 | input/output 是对象成员 |
| 集中存放类型定义 | 各模块类型在各自 .h 中 |
