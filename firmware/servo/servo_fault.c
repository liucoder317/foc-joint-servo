#include "servo_fault.h"
#include "board_cfg.h"
#include "bsp_power.h"

#include <math.h>

/* 故障状态会被 20 kHz ADC 中断 / TIM1 Break 中断写入、主循环读取，必须加 volatile */
static volatile uint32_t s_fault_mask = SERVO_FAULT_NONE;
static volatile uint32_t s_fault_generation; /* 每次锁存事件的序号 */
static volatile uint32_t s_first_fault = SERVO_FAULT_NONE;

/* 消抖计数器各自只在单一上下文修改（软过流在 ISR，过欠压在 1 ms 慢环），无需 volatile */
static uint8_t s_ocp_sw_cnt = 0U;
static uint8_t s_ovp_cnt = 0U;
static uint8_t s_uvp_cnt = 0U;

/* 在已持有全中断临界区的前提下清空故障掩码、首因、消抖计数并熄灭故障灯 */
static void clear_fault_locked(void)
{
    s_fault_mask = SERVO_FAULT_NONE;
    s_first_fault = SERVO_FAULT_NONE;
    s_ocp_sw_cnt = 0U;
    s_ovp_cnt = 0U;
    s_uvp_cnt = 0U;
    BSP_Power_SetFaultLed(false);
}

void Servo_Fault_Init(void)
{
    uint32_t primask = BSP_Power_EnterFaultCritical();
    s_fault_generation = 0U;
    clear_fault_locked();
    BSP_Power_ExitFaultCritical(primask);
}

uint32_t Servo_Fault_GetGeneration(void)
{
    return s_fault_generation;
}

bool Servo_Fault_TryClearLocked(uint32_t expected_mask, uint32_t expected_generation)
{
    const uint32_t mask = s_fault_mask;
    if ((mask == SERVO_FAULT_NONE) || ((mask & SERVO_FAULT_HARD_MASK) != 0U) ||
        ((mask & ~SERVO_FAULT_RESETTABLE_MASK) != 0U) ||
        (mask != expected_mask) || (s_fault_generation != expected_generation) ||
        BSP_Power_IsMoeEnabled() || BSP_Power_IsHwBreakPending())
    {
        return false;
    }
    clear_fault_locked();
    return true;
}

void Servo_Fault_Latch(uint32_t fault_bit)
{
    if (fault_bit == SERVO_FAULT_NONE)
    {
        return;
    }

    /* 优先级 0 的 TIM1 Break 也会调用本函数，须用极短全中断原子区防止读-改-写丢故障位 */
    uint32_t primask = BSP_Power_EnterFaultCritical();
    BSP_Power_EmergencyDisablePwm();
    if (s_first_fault == SERVO_FAULT_NONE)
    {
        s_first_fault = fault_bit;
    }
    s_fault_generation++;
    s_fault_mask |= fault_bit;
    BSP_Power_SetFaultLed(true);
    BSP_Power_ExitFaultCritical(primask);
}

bool Servo_Fault_HasAny(void)
{
    return (s_fault_mask != SERVO_FAULT_NONE);
}

uint32_t Servo_Fault_GetMask(void)
{
    return s_fault_mask;
}

uint32_t Servo_Fault_GetFirst(void)
{
    return s_first_fault;
}

// （20 kHz ISR 调用）
void Servo_Fault_CheckSwOcp(const float i_abc[3])
{
    /* 用区间取反判定，NaN 等非有限值也会落入越限分支（故障安全） */
    bool over = !((i_abc[0] >= -BOARD_OCP_SW_A) && (i_abc[0] <= BOARD_OCP_SW_A)) ||
                !((i_abc[1] >= -BOARD_OCP_SW_A) && (i_abc[1] <= BOARD_OCP_SW_A)) ||
                !((i_abc[2] >= -BOARD_OCP_SW_A) && (i_abc[2] <= BOARD_OCP_SW_A));

    if (over)
    {
        if (s_ocp_sw_cnt < BOARD_OCP_SW_CNT)
        {
            s_ocp_sw_cnt++;
        }
        if (s_ocp_sw_cnt >= BOARD_OCP_SW_CNT)
        {
            Servo_Fault_Latch(SERVO_FAULT_OCP_SW);
        }
    }
    else
    {
        s_ocp_sw_cnt = 0U;
    }
}

// （1 ms 慢环调用）
void Servo_Fault_CheckVbus(float vbus_v)
{
    if (!isfinite(vbus_v))
    {
        Servo_Fault_Latch(SERVO_FAULT_ADC_ERR);
        return;
    }

    if (vbus_v > BOARD_VBUS_OVP_V)
    {
        if (s_ovp_cnt < BOARD_VBUS_FAULT_CNT)
        {
            s_ovp_cnt++;
        }
        if (s_ovp_cnt >= BOARD_VBUS_FAULT_CNT)
        {
            Servo_Fault_Latch(SERVO_FAULT_OVP);
        }
    }
    else
    {
        s_ovp_cnt = 0U;
    }

    if (vbus_v < BOARD_VBUS_UVP_V)
    {
        if (s_uvp_cnt < BOARD_VBUS_FAULT_CNT)
        {
            s_uvp_cnt++;
        }
        if (s_uvp_cnt >= BOARD_VBUS_FAULT_CNT)
        {
            Servo_Fault_Latch(SERVO_FAULT_UVP);
        }
    }
    else
    {
        s_uvp_cnt = 0U;
    }
}
