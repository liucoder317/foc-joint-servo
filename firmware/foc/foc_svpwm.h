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
 * Min-Max 中点平移，SVPWM (与七段式 6 扇区完全等价)
 *
 * @brief 计算三相 SVPWM 占空比
 * @param v_ab 两相静止坐标系 (alpha-beta) 电压，单位 V
 * @param vbus_v 母线电压，单位 V，异常或非有限值时返回 0.5 零矢量
 */
FocDuty_t FOC_Svpwm(FocAlphaBeta_t v_ab, float vbus_v);

#endif /* FOC_SVPWM_H */
