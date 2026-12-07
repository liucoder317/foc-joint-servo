#ifndef FOC_PI_H
#define FOC_PI_H

#include "foc_transform.h"
#include <stdbool.h>

typedef struct
{
    float kp;       /* 比例增益（Proportional Gain），决定瞬时响应力度，单位 V/A */
    float ki;       /* 积分增益（Integral Gain），决定消除静差速度，单位 V/(A·s) */
    float integral; /* 积分累计值（存钱罐，历史误差累加），单位 V */

} FocPi_t;

typedef struct
{
    FocDQ_t v_requested; /* 限幅前的期望输出电压（PI 算出来想要的电压），单位 V */
    FocDQ_t v_effective; /* 电压圆限幅后的实际生效电压（真正发给电机的电压），单位 V */
    bool saturated;      /* 本拍是否触发了电压圆限幅（true = 输出顶到上限饱和了） */
    bool valid;          /* 输入是否合法（false 时输出全 0 且不修改积分） */
} FocPiDqOut_t;

void FOC_Pi_Init(FocPi_t *pi, float kp, float ki);
void FOC_Pi_Reset(FocPi_t *pi);

/**
 * @brief 执行一拍 d/q 双轴电流环 PI 计算 + 电压圆等比限幅 + 条件积分抗饱和
 * @param pi_d         d 轴 PI 控制器状态
 * @param pi_q         q 轴 PI 控制器状态
 * @param i_reference  目标电流指令（reference），单位 A
 * @param i_measured   ADC 实测电流反馈（measured），单位 A
 * @param dt_s         单拍控制周期（delta time），单位 s（20 kHz 下为 50e-6 s）
 * @param v_limit      电压圆半径上限（voltage limit），单位 V
 */
FocPiDqOut_t FOC_Pi_StepDQ(FocPi_t *pi_d, FocPi_t *pi_q,
                           FocDQ_t i_reference, FocDQ_t i_measured,
                           float dt_s, float v_limit);
#endif /* FOC_PI_H */
