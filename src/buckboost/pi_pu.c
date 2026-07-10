/*
 * 模块：标幺 PI 控制器
 * 设计目的：提供 Q12 定点标幺化的单输入单输出 PI 计算核心。
 * 设计原理：按 ref-fdb 计算误差，生成比例、积分项，并用饱和误差做 back-calculation 抗积分饱和。
 * 设计要点：全程 Q12 定点运算，无浮点；积分项 ui = ui + ki*e + kc*saterr。
 * 输入：PI_PU_T 中的 input（ref/fdb）和 config（kp/ki/kc/out_max/out_min）。
 * 输出：output.i16_out（饱和后输出），inter 中的调试字段。
 * 输出给谁用：电流环、电压环和其他需要单轴闭环的模块。
 */
#include "pi_pu.h"

void Pi_Pu_Init(PI_PU_T *p_pi)
{
    if(p_pi == 0) {
        return;
    }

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

void Pi_Pu_Calc(PI_PU_T *p_pi)
{
    int32_t i32_ui;
    int32_t i32_uprsat;
    int32_t i32_out;

    if(p_pi == 0) {
        return;
    }

    /* 误差 */
    p_pi->inter.i16_e = p_pi->input.i16_ref - p_pi->input.i16_fdb;

    /* 比例项 */
    p_pi->inter.i16_up = Q12_MUL(p_pi->config.i16_kp, p_pi->inter.i16_e);

    /* 积分项：ui = ui + ki*e + kc*saterr (back-calculation 抗饱和) */
    /* 用 int32_t 防止三项 int16_t 相加溢出 */
    i32_ui = (int32_t)p_pi->inter.i16_ui
           + (int32_t)Q12_MUL(p_pi->config.i16_ki, p_pi->inter.i16_e)
           + (int32_t)Q12_MUL(p_pi->config.i16_kc, p_pi->inter.i16_saterr);
    i32_ui = DN_LMT(i32_ui, (int32_t)-32768);
    i32_ui = UP_LMT(i32_ui, (int32_t)32767);
    p_pi->inter.i16_ui = (int16_t)i32_ui;

    /* 饱和前输出（int32_t 防溢出） */
    i32_uprsat = (int32_t)p_pi->inter.i16_up + i32_ui;
    p_pi->inter.i16_uprsat = (int16_t)DN_LMT(
        UP_LMT(i32_uprsat, (int32_t)32767), (int32_t)-32768);

    /* 限幅：先限下再限上 */
    i32_out = DN_LMT(i32_uprsat, (int32_t)p_pi->config.i16_out_min);
    i32_out = UP_LMT(i32_out, (int32_t)p_pi->config.i16_out_max);

    /* 饱和后输出 */
    p_pi->output.i16_out = (int16_t)i32_out;

    /* 饱和误差 = 饱和后 - 饱和前（int32_t 防溢出） */
    i32_out = i32_out - i32_uprsat;
    i32_out = DN_LMT(i32_out, (int32_t)-32768);
    i32_out = UP_LMT(i32_out, (int32_t)32767);
    p_pi->inter.i16_saterr = (int16_t)i32_out;
}
