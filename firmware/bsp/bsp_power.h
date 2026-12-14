#ifndef BSP_POWER_H
#define BSP_POWER_H

#include <stdbool.h>
#include <stdint.h>

typedef enum
{
    BSP_HW_OCP_OK = 0,
    BSP_HW_OCP_INIT_ERR,
    BSP_HW_OCP_TRIPPED
} BspHwOcpStatus_t;

/* 模拟前端：开 3 路 OPAMP -> 双 ADC 校准 -> 启 ADC1(无中断)+ADC2(开中断) -> 启 TIM1(MOE=0, TRGO2=OC4REF) */
bool BSP_Power_InitAnalog(void);

/* 硬件过流：算 DAC3 码 -> 稳态后开 COMP1 -> 稳定后清毛刺 BIF 并校验静态/挂起事件 -> 开 Break 中断 */
BspHwOcpStatus_t BSP_Power_EnableHwOcp(float w_offset_lsb, float ocp_a, uint16_t *out_dac_code);
void BSP_Power_DisableBreakIT(void);

typedef enum
{
    BSP_MOE_OK = 0,
    BSP_MOE_TRIPPED,
    BSP_MOE_TIMEOUT
} BspEnableMoeStatus_t;

typedef enum
{
    BSP_WAIT_UEV_OK = 0,
    BSP_WAIT_UEV_BREAK,
    BSP_WAIT_UEV_TIMEOUT
} BspWaitUevStatus_t;

/* 功率级 PWM 控制（SetDuty 接收 0.0f~1.0f；Prepare 在 MOE=0 下使能 6 路通道；
 * RequestMoe 须在极短 PRIMASK 原子区内调用（零循环，复核 BIF/COMP 后单次置 MOE）；
 * WaitMoeReady 在常规 BASEPRI 临界区调用（放行优先级 0 Break，有限次同步回读 MOE） */
void BSP_Power_SetDuty(float du, float dv, float dw);
void BSP_Power_PreparePwm(void);
BspEnableMoeStatus_t BSP_Power_RequestMoe(void);
BspEnableMoeStatus_t BSP_Power_WaitMoeReady(void);
void BSP_Power_EmergencyDisablePwm(void);

/* 一次读出 4 路注入采样（先核验并清除 ADC1 JEOS）：i_raw[0..2]=U/V/W，vbus_raw=母线 */
bool BSP_Power_ReadInjectedRaw(uint16_t i_raw[3], uint16_t *vbus_raw);

/* 指示灯、调试脚、时间与分级临界区封装（让 servo 层零 HAL/CMSIS 依赖） */
void BSP_Power_SetFaultLed(bool on);
void BSP_Power_ToggleHeartbeatLed(void);
void BSP_Power_SetDebugPin(bool high);
uint32_t BSP_Power_GetTickMs(void);
/* 常规 BASEPRI 临界区：屏蔽优先级 >= BOARD_IRQ_PRIO_FAST 的中断，永不屏蔽优先级 0 的 TIM1 Break */
uint32_t BSP_Power_EnterCritical(void);
void BSP_Power_ExitCritical(uint32_t saved_basepri);
/* 极短 PRIMASK 故障原子区：仅用于与优先级 0 TIM1 Break 共享的故障锁存与状态终检提交（禁止含循环或延时） */
uint32_t BSP_Power_EnterFaultCritical(void);
void BSP_Power_ExitFaultCritical(uint32_t saved_primask);

/* 首拍安全等待（只清 UIF 不动 BIF ）、MOE/硬件Break挂起查询、触发->写CCR 耗时测量、内存屏障与主栈高水位 */
BspWaitUevStatus_t BSP_Power_WaitUpdateEvent(uint32_t timeout_ms);
bool BSP_Power_IsMoeEnabled(void);
bool BSP_Power_IsHwBreakPending(void);
bool BSP_Power_ReadTimingFromTrigger(uint32_t *out_ticks);
void BSP_Power_MemoryBarrier(void);
uint32_t BSP_Power_GetStackSizeBytes(void);
uint32_t BSP_Power_GetStackUsedPeakBytes(void);
#endif /* BSP_POWER_H */
