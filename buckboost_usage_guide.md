# BuckBoost 控制器使用指南

## 1. 概述

本模块是纯 Buck 变换器的 Q12 定点标幺控制算法，包含：
- 电压外环（PI）→ 电流参考
- 电流内环（PI + Vo 前馈 + L*dIref/dt 前馈）→ 占空比
- 全程 Q12 定点运算，运行时零浮点

---

## 2. 文件集成

### 2.1 文件清单

```
include/buckboost/
  buckboost_types.h         ← Q12 宏、PI 计算宏
  pi_pu.h                   ← PI 控制器
  buckboost_curr_ctrl.h     ← 电流环
  volt_ctrl.h               ← 电压环
  buckboost_ctrl.h          ← 编排层（用户只需 include 这个）

src/buckboost/
  pi_pu.c
  buckboost_curr_ctrl.c
  volt_ctrl.c
  buckboost_ctrl.c
```

### 2.2 构建系统集成

**CMakeLists.txt：**
```cmake
add_library(control_algo STATIC
    # ... 现有文件 ...
    src/buckboost/pi_pu.c
    src/buckboost/buckboost_curr_ctrl.c
    src/buckboost/volt_ctrl.c
    src/buckboost/buckboost_ctrl.c
)

target_include_directories(control_algo PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    # buckboost_types.h 等已在 include/buckboost/ 下，
    # 代码中 #include "buckboost_ctrl.h" 会通过相对路径找到
)
```

**build_control_algo_lib.bat（GCC 部分追加）：**
```bat
for %%F in ("%LIB_ROOT%src\buckboost\*.c") do (
    gcc.exe -std=c99 -O2 -Wall -Wextra -I"%LIB_ROOT%include" -c "%%~fF" -o "%OUT_DIR%\%%~nF.o"
    if errorlevel 1 exit /b 1
)
```

### 2.3 Include 路径

确保 `include/` 目录在编译器的 include 搜索路径中。代码中使用：
```c
#include "buckboost/buckboost_ctrl.h"  /* 顶层入口 */
```

---

## 3. 使用步骤

### 3.1 声明对象

```c
#include "buckboost/buckboost_ctrl.h"

static BUCKBOOST_CTRL_T g_buckboost;  /* 全局对象，或在 RAM 中分配 */
```

### 3.2 初始化

```c
BuckBoost_Ctrl_Init(&g_buckboost);
```

Init 后所有字段清零，PI 增益为 0（输出恒为 0，安全状态）。

### 3.3 配置物理参数

```c
/* 系统参数 */
g_buckboost.config.L_H    = 100e-6f;   /* 电感 100μH */
g_buckboost.config.C_F    = 470e-6f;   /* 电容 470μF */
g_buckboost.config.ts_s   = 100e-6f;   /* 采样周期 100μs (10kHz) */
g_buckboost.config.vbase  = 48.0f;     /* 输入额定电压 48V */
g_buckboost.config.ibase  = 10.0f;     /* 输出额定电流 10A */
g_buckboost.config.PM_deg = 60.0f;     /* 目标相位裕度 60° */
```

### 3.4 配置非 PI 参数

```c
/* 抗饱和增益（电流环和电压环共用） */
g_buckboost.config.i16_kc = FLOAT_TO_Q12(0.1f);

/* 电流环 Vpwm 限幅 */
g_buckboost.config.i16_vout_max =  Q12_ONE;   /* +1.0 标幺 */
g_buckboost.config.i16_vout_min = -Q12_ONE;   /* -1.0 标幺 */

/* 占空比限幅 */
g_buckboost.config.ui16_duty_max = (uint16_t)Q12_ONE;  /* 100% */
g_buckboost.config.ui16_duty_min = 0;                   /* 0% */

/* 电流参考限幅 */
g_buckboost.config.i16_iref_max =  Q12_ONE;   /* +1.0 标幺 */
g_buckboost.config.i16_iref_min = -Q12_ONE;   /* -1.0 标幺 */

/* PI 输出限幅（电流环和电压环共用） */
g_buckboost.config.i16_pi_out_max =  Q12_ONE;
g_buckboost.config.i16_pi_out_min = -Q12_ONE;
```

### 3.5 自动计算 PI 参数

```c
BuckBoost_Ctrl_UpdateParam(&g_buckboost);
```

此函数根据 L、C、ts、PM 自动计算电流环和电压环的 Kp/Ki（Q12 标幺值），并同步到所有内嵌模块。

**必须在 Run 之前调用。** 可重复调用（参数变更后重新计算）。

### 3.6 运行（每个采样周期调用一次）

```c
/* 1. 写入采样值（标幺 Q12） */
g_buckboost.input.i16_vin_pu   = FLOAT_TO_Q12(vin / vbase);   /* 输入电压 */
g_buckboost.input.i16_vo_pu    = FLOAT_TO_Q12(vo / vbase);    /* 输出电压 */
g_buckboost.input.i16_il_pu    = FLOAT_TO_Q12(il / ibase);    /* 电感电流 */
g_buckboost.input.i16_iload_pu = FLOAT_TO_Q12(iload / ibase); /* 负载电流 */
g_buckboost.input.i16_vref_pu  = FLOAT_TO_Q12(vref / vbase);  /* 输出电压参考 */

/* 2. 执行控制算法 */
BuckBoost_Ctrl_Run(&g_buckboost);

/* 3. 读取输出 */
uint16_t duty = g_buckboost.output.ui16_duty;        /* 占空比 → 写入 PWM 寄存器 */
uint16_t fault = g_buckboost.output.ui16_vin_fault;  /* Vin 故障标志 */
```

### 3.7 完整调用示例

```c
#include "buckboost/buckboost_ctrl.h"

static BUCKBOOST_CTRL_T g_buckboost;

void Control_Init(void)
{
    BuckBoost_Ctrl_Init(&g_buckboost);

    g_buckboost.config.L_H    = 100e-6f;
    g_buckboost.config.C_F    = 470e-6f;
    g_buckboost.config.ts_s   = 100e-6f;
    g_buckboost.config.vbase  = 48.0f;
    g_buckboost.config.ibase  = 10.0f;
    g_buckboost.config.PM_deg = 60.0f;
    g_buckboost.config.i16_kc = FLOAT_TO_Q12(0.1f);

    BuckBoost_Ctrl_UpdateParam(&g_buckboost);
}

/* 在 PWM 定时器 ISR 中调用（每 100μs） */
void PWM_ISR(void)
{
    float vin   = ADC_Read_Vin();
    float vo    = ADC_Read_Vo();
    float il    = ADC_Read_IL();
    float iload = ADC_Read_ILoad();

    g_buckboost.input.i16_vin_pu   = FLOAT_TO_Q12(vin / 48.0f);
    g_buckboost.input.i16_vo_pu    = FLOAT_TO_Q12(vo / 48.0f);
    g_buckboost.input.i16_il_pu    = FLOAT_TO_Q12(il / 10.0f);
    g_buckboost.input.i16_iload_pu = FLOAT_TO_Q12(iload / 10.0f);
    g_buckboost.input.i16_vref_pu  = FLOAT_TO_Q12(24.0f / 48.0f);  /* 目标 24V */

    BuckBoost_Ctrl_Run(&g_buckboost);

    PWM_SetDuty(g_buckboost.output.ui16_duty);

    if(g_buckboost.output.ui16_vin_fault) {
        PWM_Disable();
        Fault_Handler(FAULT_UNDERVOLTAGE);
    }
}
```

---

## 4. 标幺转换说明

### 4.1 输入标幺化

所有输入必须先标幺化再写入 `input`：

| 物理量 | 标幺公式 | Q12 写入 |
|--------|----------|----------|
| Vin (V) | vin_pu = Vin / Vbase | `FLOAT_TO_Q12(vin / vbase)` |
| Vo (V) | vo_pu = Vo / Vbase | `FLOAT_TO_Q12(vo / vbase)` |
| IL (A) | il_pu = IL / Ibase | `FLOAT_TO_Q12(il / ibase)` |
| ILoad (A) | iload_pu = ILoad / Ibase | `FLOAT_TO_Q12(iload / ibase)` |
| Vref (V) | vref_pu = Vref / Vbase | `FLOAT_TO_Q12(vref / vbase)` |

### 4.2 输出反标幺化

| 输出 | 反标幺公式 |
|------|-----------|
| Duty | 直接使用（0~4096 对应 0~100%），写入 PWM 比较寄存器 |
| Iref (A) | Iref = output.i16_iref_pu * Ibase / 4096 |
| Vpwm (V) | Vpwm = output.i16_vpwm_pu * Vbase / 4096 |

### 4.3 Q12 范围约束

**所有 input 值必须在 [-1.0, +1.0] 标幺范围内**，即 Q12 [-4096, +4096]。

如果物理量可能超出额定值的 1 倍（如 Vin = 60V，Vbase = 48V），需要在标幺化前限幅：

```c
float vin_pu_f = vin / vbase;
if(vin_pu_f > 1.0f) vin_pu_f = 1.0f;
if(vin_pu_f < -1.0f) vin_pu_f = -1.0f;
g_buckboost.input.i16_vin_pu = FLOAT_TO_Q12(vin_pu_f);
```

**⚠️ 超出 int16_t Q12 范围（[-8.0, +7.9998]）会导致静默数据损坏，控制器行为完全错误。**

---

## 5. PI 参数计算说明

### 5.1 自动计算公式

`BuckBoost_Ctrl_UpdateParam` 内部调用：

```
电流环：fcut = (81.12 - PM) / (270 * Ts)
        Kp = 2π * fcut * L
        Ki = Kp² / (L * 6.4)
        Kp_pu = Kp * Ibase / Vbase  → Q12
        Ki_pu = Ki * Ts             → Q12

电压环：同上，L 换 C，标幺系数取 Vbase/Ibase
```

### 5.2 手动覆盖 PI 参数

如果需要手动指定 PI 参数（不使用自动计算），直接写入内层 config：

```c
/* 跳过 UpdateParam，直接写入电流环 PI */
g_buckboost.inter.volt_ctrl.config.curr_cfg.pi_cfg.i16_kp = ...;
g_buckboost.inter.volt_ctrl.config.curr_cfg.pi_cfg.i16_ki = ...;
g_buckboost.inter.volt_ctrl.config.curr_cfg.i16_l_pu = FLOAT_TO_Q12(l / lbase);

/* 同步到运行时结构 */
g_buckboost.inter.volt_ctrl.inter.curr_ctrl.config =
    g_buckboost.inter.volt_ctrl.config.curr_cfg;
g_buckboost.inter.volt_ctrl.inter.curr_ctrl.inter.pi.config =
    g_buckboost.inter.volt_ctrl.config.curr_cfg.pi_cfg;
```

### 5.3 kc 参数（抗饱和增益）

- 范围：0.05 ~ 0.2（Q12 约 200 ~ 820）
- 推荐值：0.1（Q12 = 410）
- 过大：积分器振荡（chattering）
- 过小：抗饱和无效，深度 windup

---

## 6. 注意事项

### 6.1 必须调用 UpdateParam

**Init 后、Run 前必须调用 `BuckBoost_Ctrl_UpdateParam`。** 否则所有 PI 增益为 0，控制器无输出。

### 6.2 Vin 标幺值不得为 0

Vin 标幺值低于 5%（Q12 = 204）时，控制器输出 duty = 0 并置 fault 标志。这是除零保护，不是故障。

### 6.3 Q12 精度

- 分辨率：1/4096 ≈ 0.024%
- 动态范围：[-8.0, +7.9998]
- 长期积分可能累积 ±1 LSB 截断误差，对控制精度影响可忽略

### 6.4 UpdateParam 与 Run 的并发安全

如果 `Run` 在 ISR 中调用，`UpdateParam` 在主循环中调用，存在竞态风险：

- `UpdateParam` 写入约 20 个 config 字段
- 如果 ISR 在写入中途触发，Run 会读到新旧混合的 config

**解决方案（任选其一）：**
1. `UpdateParam` 期间禁用对应 ISR
2. 双缓冲：UpdateParam 写入 shadow，Run 入口原子拷贝
3. 仅在系统初始化阶段调用 UpdateParam，运行中不修改

### 6.5 输入值范围

所有 input 必须在 [-1.0, +1.0] 标幺范围内。超出范围会导致 Q12 溢出，控制器行为未定义。建议在 ADC 采样后立即限幅。

### 6.6 首周期行为

电流环首周期跳过 dIref/dt 前馈（iref_prev 初始化为 0 会导致脉冲）。如果系统需要极快的动态响应，可在 Init 后手动设置 `i16_iref_prev` 为预估值。

### 6.7 浮点运算

以下宏/函数包含浮点运算，**仅在配置期调用，禁止在 ISR 中使用**：
- `FLOAT_TO_Q12()`
- `BUCK_CURR_PI_CALC()` / `VOLT_PI_CALC()`
- `BuckBoost_Ctrl_UpdateParam()`
- `CURR_KP_TO_Q12()` / `VOLT_KP_TO_Q12()` 等手动转换宏

### 6.8 嵌套访问路径

```
顶层 → p_ctrl->inter.volt_ctrl.inter.curr_ctrl.inter.pi
```

如需调试中间量：
```c
/* 电压环 PI 输出 */
int16_t volt_pi_out = g_buckboost.inter.volt_ctrl.inter.pi.output.i16_out;

/* 电流环 PI 积分项 */
int16_t curr_ui = g_buckboost.inter.volt_ctrl.inter.curr_ctrl.inter.pi.inter.i16_ui;

/* 电流参考 */
int16_t iref = g_buckboost.inter.volt_ctrl.inter.i16_iref_pu;
```

---

## 7. 调试建议

### 7.1 开环测试

先将电压环 PI 增益设为 0，手动写入固定 iref，验证电流环行为：

```c
g_buckboost.config.volt_cfg.pi_cfg.i16_kp = 0;
g_buckboost.config.volt_cfg.pi_cfg.i16_ki = 0;
/* 手动设置 iref */
g_buckboost.inter.volt_ctrl.inter.curr_ctrl.input.i16_iref_pu = FLOAT_TO_Q12(0.5f);
```

### 7.2 阶跃响应

施加电压参考阶跃（如 0→24V），观察：
- Iref 是否平滑上升（无首周期脉冲）
- Duty 是否在合理范围
- Vo 是否收敛到 Vref

### 7.3 故障排查

| 现象 | 可能原因 |
|------|----------|
| Duty 恒为 0 | 未调用 UpdateParam；Vin < 5%；PI 增益为 0 |
| Duty 恒为最大 | Iref 过大；PI 输出饱和；kc 过小 |
| 输出振荡 | Kp 过大；kc 过大；采样噪声 |
| 首周期电流尖峰 | 首周期 dIref 脉冲（已有保护，检查 ui8_first_run） |
| 输出异常偏大/偏小 | 输入标幺化错误（超出 Q12 范围） |

---

## 8. API 速查

| 函数 | 说明 |
|------|------|
| `BuckBoost_Ctrl_Init(p_ctrl)` | 初始化，清零所有字段 |
| `BuckBoost_Ctrl_UpdateParam(p_ctrl)` | 根据物理参数自动计算 PI，同步到内层模块 |
| `BuckBoost_Ctrl_Run(p_ctrl)` | 执行一次控制算法（每个采样周期调用） |

| 宏 | 说明 |
|------|------|
| `FLOAT_TO_Q12(x)` | 浮点 → Q12（配置期） |
| `Q12_MUL(a, b)` | Q12 乘法（运行时） |
| `BUCK_CURR_PI_CALC(kp, ki, L, ts, PM, ibase, vbase)` | 电流环 PI 自动计算 |
| `VOLT_PI_CALC(kp, ki, C, ts, PM, vbase, ibase)` | 电压环 PI 自动计算 |
| `LBASE_PHYS(Vbase, Ts, Ibase)` | 电感基值计算 |
