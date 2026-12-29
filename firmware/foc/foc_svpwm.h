#ifndef FOC_SVPWM_H
#define FOC_SVPWM_H
#include "foc_transform.h"

/* SVPWM 占空比结构体 范围0.0f ~ 1.0f */
typedef struct
{
    float du; /* U 相占空比 (0~1) */
    float dv; /* V 相占空比 (0~1) */
    float dw; /* W 相占空比 (0~1) */
} FocDuty_t;

/**
 * @brief  按 Min-Max 中点平移法计算三相 SVPWM 占空比（与七段式 6 扇区完全等价，20 kHz 快环调用）
 * @param  v_ab    两相静止坐标系 (alpha-beta) 目标电压，单位：V
 * @param  vbus_v  母线电压，单位：V（< 1 V 或非有限值时返回 0.5 零矢量）
 * @return 三相归一化占空比（范围 [0.0, 1.0]；输入异常时返回 {0.5, 0.5, 0.5}）
 */
FocDuty_t FOC_Svpwm(FocAlphaBeta_t v_ab, float vbus_v);

/**
 * @brief 计算占空比上限 d_max 对应的 SVPWM 线性电压圆半径上限
 * @param vbus_v 母线电压，单位 V（< 1 V 或非有限值时返回 0）
 * @param d_max  允许的最大占空比，范围 (0.5, 1.0]（越界或非有限值时返回 0）
 * @return 最大合成电压幅值，单位 V（可直接作为 PI 电压圆限幅上限）
 */
float FOC_Svpwm_MaxVoltage(float vbus_v, float d_max);

/**
 * @brief 三相逐相死区电压前馈占空比补偿（带过零线性斜坡防抖）
 * @param duty        SVPWM 输出的基础占空比（0~1）
 * @param ia          U 相实测电流 (A)
 * @param ib          V 相实测电流 (A)
 * @param ic          W 相实测电流 (A)
 * @param v_leg_comp  单相桥臂死区等效补偿电压 (V)，通常 = 0.75 * V_dead_d；<= 0 时不补偿
 * @param i_thresh_a  过零线性斜坡电流阈值 (A)，建议高于空载电流噪声（如 0.08 A）；0 时退化为符号函数
 * @param vbus_v      本拍瞬时母线电压 (V)，异常或 < 1 V 时原样返回
 * @return 叠加死区前馈并限幅到 [0, 1] 后的三相占空比
 */
FocDuty_t FOC_Svpwm_ApplyDeadtimeComp(FocDuty_t duty,
                                      float ia,
                                      float ib,
                                      float ic,
                                      float v_leg_comp,
                                      float i_thresh_a,
                                      float vbus_v);

#endif /* FOC_SVPWM_H */
