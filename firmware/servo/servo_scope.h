#ifndef SERVO_SCOPE_H
#define SERVO_SCOPE_H

#include <stdint.h>
#include <stdbool.h>

// 录波帧 flags 位定义
#define SERVO_SCOPE_FLAG_TIMING_VALID (1U << 0) // 触发-> 写CCR耗时测量有效
#define SERVO_SCOPE_FLAG_MOE_ENABLED (1U << 1)  // 当前帧处于 MOE = 1 开波态
#define SERVO_SCOPE_FLAG_FAULT_ANY (1U << 2)    // 当前存在任意故障锁存
#define SERVO_SCOPE_FLAG_PI_SAT (1U << 3)       // 本拍电流环触发电压圆限幅（抗饱和激活）

typedef enum
{
    SCOPE_IDLE = 0,
    SCOPE_ARMED,
    SCOPE_RECORDING,
    SCOPE_FULL,
    SCOPE_EXPORTING
} ServoScopeState_t;

// 单帧固定 32 字节（256 帧 = 8 KB SRAM），4 字节自然对齐无填充洞
typedef struct
{
    uint32_t seq;          // 20 kHz ISR 帧序号（adc_irq_cnt）
    float id_ref;          // d 轴目标电流（A）；非电流环模式下写 0
    float id_meas;         // d 轴实测电流（A，theta_e=0 时即 ia）
    float iq_meas;         // q 轴实测电流（A，theta_e=0 时即 ibeta）
    float vd_req;          // 限幅前 d 轴期望电压（V）
    float vd_eff;          // 限幅后 d 轴实际生效电压（V）
    float vbus;            // 本帧瞬时母线电压（V）
    uint16_t timing_ticks; // TRGO2 -> 写CCR耗时（TIM1 170 MHz 拍数）
    uint16_t flags;        // SERVO_SCOPE_FLAG_* 状态位

} ServoScopeFrame_t;

void Servo_Scope_Init(void);
bool Servo_Scope_Arm(void);
void Servo_Scope_CaptureFromIsr(const ServoScopeFrame_t *frame);
bool Servo_Scope_StartExport(void);
bool Servo_Scope_PollExport(bool *out_finished);
ServoScopeState_t Servo_Scope_GetState(void);
void Servo_Scope_GetSnapshot(ServoScopeState_t *out_state, uint32_t *out_count);
#endif /* SERVO_SCOPE_H */
