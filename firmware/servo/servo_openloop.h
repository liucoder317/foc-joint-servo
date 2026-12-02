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

void Servo_OpenLoop_Init(ServoOpenLoop_t *ctx, float vq_v, float omega_e_rad_s, float vq_max_v);
void Servo_OpenLoop_SetTarget(ServoOpenLoop_t *ctx, float vq_v, float omega_e_rad_s);
FocDuty_t Servo_OpenLoop_Step(ServoOpenLoop_t *ctx, float dt_s, float vbus_v);

#endif /* SERVO_OPENLOOP_H */
