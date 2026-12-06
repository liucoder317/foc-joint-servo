#ifndef FOC_PI_H
#define FOC_PI_H

#include "foc_transform.h"
#include <stdbool.h>

typedef struct
{
    float kp;
    float ki;
    float integ; // 存钱罐，单位 V

} FocPi_t;

typedef struct
{
    FocDQ_t v_req;  // 限幅前的期望电压，单位V（后面录波用）
    FocDQ_t v_eff; // 电压圆限幅后的实际生效电压，单位V
    bool saturated; // 本拍是否触发了电压圆限幅
    bool valid;     // 输入是否合法 false 时输出全0 且不改积分
} FocPiDqOut_t;

void FOC_Pi_Init(FocPi_t *pi, float kp, float ki);
void FOC_Pi_Reset(FocPi_t *pi);
FocPiDqOut_t FOC_Pi_StepDQ(FocPi_t *pi_d, FocPi_t *pi_q,
                           FocDQ_t i_ref, FocDQ_t i_meas, 
                           float dt_s, float v_lim);
#endif /* FOC_PI_H */
