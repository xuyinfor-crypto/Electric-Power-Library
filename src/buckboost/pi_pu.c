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
    int16_t i16_tmp;

    if(p_pi == 0) {
        return;
    }

    /* 误差 */
    p_pi->inter.i16_e = p_pi->input.i16_ref - p_pi->input.i16_fdb;

    /* 比例项 */
    p_pi->inter.i16_up = Q12_MUL(p_pi->config.i16_kp, p_pi->inter.i16_e);

    /* 积分项：ui = ui + ki*e + kc*saterr (back-calculation 抗饱和) */
    p_pi->inter.i16_ui = p_pi->inter.i16_ui
                       + Q12_MUL(p_pi->config.i16_ki, p_pi->inter.i16_e)
                       + Q12_MUL(p_pi->config.i16_kc, p_pi->inter.i16_saterr);

    /* 饱和前输出 */
    p_pi->inter.i16_uprsat = p_pi->inter.i16_up + p_pi->inter.i16_ui;

    /* 限幅：先限下再限上 */
    i16_tmp = DN_LMT(p_pi->inter.i16_uprsat, p_pi->config.i16_out_min);
    i16_tmp = UP_LMT(i16_tmp, p_pi->config.i16_out_max);

    /* 饱和后输出 */
    p_pi->output.i16_out = i16_tmp;

    /* 饱和误差 = 饱和后 - 饱和前 */
    p_pi->inter.i16_saterr = i16_tmp - p_pi->inter.i16_uprsat;
}
