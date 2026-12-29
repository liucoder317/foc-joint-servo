#ifndef SERVO_OPENLOOP_H
#define SERVO_OPENLOOP_H

#include "foc_svpwm.h"

typedef struct
{
    float theta_e;       /* 当前电角度 [0, 2*pi) (rad) */
    float omega_e_rad_s; /* 电角速度 (rad/s)，正值正转、负值反转 */
    float vq_v;          /* q 轴开环电压幅值 [0, vq_max_v] (V) */
    float vq_max_v;      /* 开环电压上限 (V) */
} ServoOpenLoop_t;

/**
 * @brief  清零并初始化 VF 开环控制状态（上电或复位开环模式时调用）
 * @param  ctx            开环状态结构体指针（NULL 时忽略）
 * @param  vq_v           初始 q 轴电压幅值，单位：V（限幅至 [0, vq_max_v]）
 * @param  omega_e_rad_s  初始电角速度，单位：rad/s（正值正转、负值反转，非有限按 0 处理）
 * @param  vq_max_v       允许的最大电压上限，单位：V（非法或负值按 0 禁止出力）
 */
void Servo_OpenLoop_Init(ServoOpenLoop_t *ctx, float vq_v, float omega_e_rad_s, float vq_max_v);

/**
 * @brief  运行中安全更新开环电压与电角速度（支持调试期在线调参和换向）
 * @param  ctx            开环状态结构体指针（NULL 时忽略）
 * @param  vq_v           期望 q 轴电压幅值，单位：V（限幅至 [0, ctx->vq_max_v]）
 * @param  omega_e_rad_s  期望电角速度，单位：rad/s（非有限按 0 停止推进）
 */
void Servo_OpenLoop_SetTarget(ServoOpenLoop_t *ctx, float vq_v, float omega_e_rad_s);

/**
 * @brief  单步推进 VF 开环电角度并计算三相 SVPWM 占空比（20 kHz 快环调用）
 * @param  ctx     开环状态结构体指针
 * @param  dt_s    控制周期，单位：s（20 kHz 下为 50e-6 s，须 >= 0）
 * @param  vbus_v  当前母线电压，单位：V
 * @return 三相归一化占空比（范围 [0, 1]；入参非法时返回 0.5 零矢量）
 */
FocDuty_t Servo_OpenLoop_Step(ServoOpenLoop_t *ctx, float dt_s, float vbus_v);

#endif /* SERVO_OPENLOOP_H */
