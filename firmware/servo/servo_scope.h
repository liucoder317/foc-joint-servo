#ifndef SERVO_SCOPE_H
#define SERVO_SCOPE_H

#include <stdint.h>
#include <stdbool.h>

// 录波帧 flags 位定义（降采样窗内：MOE_ENABLED 取窗末有效样点，TIMING_VALID 取窗内存在有效测时，其余事件位做窗内 OR）
#define SERVO_SCOPE_FLAG_TIMING_VALID (1U << 0) // 触发-> 写CCR耗时测量有效（降采样表示窗内存在有效测时）
#define SERVO_SCOPE_FLAG_MOE_ENABLED (1U << 1)  // 端点有效帧处于 MOE = 1 开波态
#define SERVO_SCOPE_FLAG_FAULT_ANY (1U << 2)    // 当前存在任意故障锁存
#define SERVO_SCOPE_FLAG_PI_SAT (1U << 3)       // 本拍电流环触发电压圆限幅（抗饱和激活）
#define SERVO_SCOPE_FLAG_SPEED_MODE (1U << 4)   // M4.3 速度模式录波语义映射
#define SERVO_SCOPE_FLAG_REGEN_CLAMP (1U << 5)  // 本窗内触发再生限流压紧
#define SERVO_SCOPE_FLAG_GAP (1U << 6)          // 本窗内发生 ADC 配对漏采或无效样点
#define SERVO_SCOPE_FLAG_STEP_APPLIED (1U << 7) // 本窗内速度阶跃已被 1 kHz 慢环消费生效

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
    uint32_t seq;          // 20 kHz ISR 帧序号（速度模式记真实 ISR 拍号）
    float id_ref;          // d 轴目标电流（A）；速度模式下为 speed_ramp_rpm
    float id_meas;         // d 轴实测电流（A）；速度模式下为 enc_speed_rpm
    float iq_meas;         // q 轴实测电流（A）
    float vd_req;          // 限幅前期望电压（V）；速度模式下为写 CCR 前定格的 speed_iq_req (A)
    float vd_eff;          // 限幅后生效电压（V）；速度模式下为写 CCR 前定格的 iq_ref_applied (A)
    float vbus;            // 本帧瞬时母线电压（V）；降采样模式下为 (上一帧, 本帧] 窗内有效最大母线电压
    uint16_t timing_ticks; // TRGO2 -> 写CCR耗时（TIM1 170 MHz 拍数；降采样取窗内最大有效值）
    uint16_t flags;        // SERVO_SCOPE_FLAG_* 状态位

} ServoScopeFrame_t;

void Servo_Scope_Init(void);
bool Servo_Scope_Arm(void);
bool Servo_Scope_ArmWithDecim(uint16_t decim, bool speed_mode);
uint16_t Servo_Scope_GetDecim(void);
bool Servo_Scope_IsSpeedMode(void);
void Servo_Scope_CaptureFromIsr(const ServoScopeFrame_t *frame);
void Servo_Scope_CaptureSampleFromIsr(const ServoScopeFrame_t *sample, bool sample_valid);
bool Servo_Scope_StartExport(void);
bool Servo_Scope_PollExport(bool *out_finished);
ServoScopeState_t Servo_Scope_GetState(void);
void Servo_Scope_GetSnapshot(ServoScopeState_t *out_state, uint32_t *out_count);
#endif /* SERVO_SCOPE_H */
