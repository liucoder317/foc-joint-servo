#ifndef SERVO_SCOPE_H
#define SERVO_SCOPE_H

#include <stdint.h>
#include <stdbool.h>

// 录波帧 flags 位定义
#define SERVO_SCOPE_FLAG_TIMING_VALID (1U << 0) // 触发-> 写CCR耗时测量有效
#define SERVO_SCOPE_FLAG_MOE_ENABLED (1U << 1)  // 当前帧处于 MOE = 1 开波态
#define SERVO_SCOPE_FLAG_FAULT_ANY (1U << 2)    // 当前存在任意故障锁存

typedef enum
{
    SCOPE_IDLE = 0,
    SCOPE_ARMED,
    SCOPE_RECORDING,
    SCOPE_FULL,
    SCOPE_EXPORTING
} ServoScopeState_t;

// 单帧固定32字节（256 帧 = 8 kb SRAM），4字节自然对齐无填充洞
typedef struct
{
    uint32_t seq;          // 20khz ISR 帧序号（adc_iaq_cnt）
    float ia;              // U 相电流（A）
    float ib;              // V 相电流（A）
    float ic;              // W 相电流（A）
    float vbus;            // 本帧瞬时母线电压（V）
    float theta_e;         // 电角度（rad）
    float du;              // U 相占空比（0.0f ~ 1.0f）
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
