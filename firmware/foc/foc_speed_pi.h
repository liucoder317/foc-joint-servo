#ifndef FOC_SPEED_PI_H
#define FOC_SPEED_PI_H

#include <stdbool.h>

typedef struct
{
    float kp;       /* 速度环比例增益（Proportional Gain），单位 A/(rad/s) */
    float ki;       /* 速度环积分增益（Integral Gain），单位 A/rad */
    float integral; /* 积分累计值（历史误差累加），单位 A */
} FocSpeedPi_t;

typedef struct
{
    float iq_requested; /* 限幅前的期望 q 轴目标电流，单位 A */
    float iq_effective; /* 对称限幅后的实际生效 q 轴电流，单位 A */
    bool saturated;     /* 本拍是否触发上下限幅饱和（true = 顶到 ±iq_limit） */
    bool valid;         /* 输入与状态是否合法（false 时输出全 0 且不修改积分） */
} FocSpeedPiOut_t;

/**
 * @brief  初始化速度环 PI 控制器并清零积分（上电或重设参数时调用）
 * @param  pi  速度环 PI 控制器状态指针
 * @param  kp  比例增益，单位 A/(rad/s)
 * @param  ki  积分增益，单位 A/rad
 */
void FOC_SpeedPi_Init(FocSpeedPi_t *pi, float kp, float ki);

/**
 * @brief  清零速度环积分项（故障复位或模式切换时调用，保留 kp/ki）
 * @param  pi  速度环 PI 控制器状态指针
 */
void FOC_SpeedPi_Reset(FocSpeedPi_t *pi);

/**
 * @brief  执行一拍速度环 PI 计算 + 标量对称限幅 + 条件积分抗饱和（1 kHz 慢环调用）
 * @param  pi               速度环 PI 控制器状态指针
 * @param  speed_reference  目标机械角速度，单位 rad/s
 * @param  speed_measured   编码器实测滤波后机械角速度，单位 rad/s
 * @param  dt_s             单拍控制周期，单位 s（1 kHz 下为 1e-3 s）
 * @param  iq_limit         q 轴目标电流绝对值上限，单位 A（须 > 0）
 * @return 包含限幅前/后电流指令、饱和标志与合法性标志的结果结构体
 */
FocSpeedPiOut_t FOC_SpeedPi_Step(FocSpeedPi_t *pi,
                                 float speed_reference,
                                 float speed_measured,
                                 float dt_s,
                                 float iq_limit);

#endif /* FOC_SPEED_PI_H */
