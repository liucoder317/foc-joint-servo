#include "bsp_power.h"
#include "board_cfg.h"
#include "main.h"
#include "adc.h"
#include "comp.h"
#include "dac.h"
#include "opamp.h"
#include "tim.h"

#include <math.h>
#include <stdint.h>

/* 由启动文件 startup_stm32g431xx.s 导出的主栈起止边界符号（位于 SRAM1 底部 UNINIT 段） */
extern uint32_t g_main_stack_base[];
extern uint32_t g_main_stack_top[];

/* 模拟前端：开 3 路 OPAMP -> 双 ADC 校准 -> 启 ADC1(无中断)+ADC2(开中断) -> 启 TIM1(MOE=0, TRGO2=OC4REF) */
bool BSP_Power_InitAnalog(void)
{
    if (HAL_OPAMP_Start(&hopamp1) != HAL_OK ||
        HAL_OPAMP_Start(&hopamp2) != HAL_OK ||
        HAL_OPAMP_Start(&hopamp3) != HAL_OK)
    {
        return false;
    }

    if (HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED) != HAL_OK ||
        HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED) != HAL_OK)
    {
        return false;
    }

    __HAL_ADC_CLEAR_FLAG(&hadc1, ADC_FLAG_JEOS);
    if (HAL_ADCEx_InjectedStart(&hadc1) != HAL_OK ||
        HAL_ADCEx_InjectedStart_IT(&hadc2) != HAL_OK)
    {
        return false;
    }

    /* 保持 MOE=0，仅启动 TIM1 计数器与 CH4 比较，由内部 OC4REF -> TRGO2 持续触发 20 kHz ADC 采样 */
    TIM1->BDTR &= ~TIM_BDTR_MOE;
    TIM_CCxChannelCmd(htim1.Instance, TIM_CHANNEL_4, TIM_CCx_ENABLE);
    if (HAL_TIM_Base_Start(&htim1) != HAL_OK)
    {
        return false;
    }

    /* 将空闲排针 PA15(H16) 配成故障/封波镜像测点（低有效，与 PC6 同电平，不影响 SWD） */
    __HAL_RCC_GPIOA_CLK_ENABLE();
    GPIO_PinState fault_tp_level =
        ((LED3_GPIO_Port->ODR & LED3_Pin) != 0U) ? GPIO_PIN_SET : GPIO_PIN_RESET;
    HAL_GPIO_WritePin(GPIOA, GPIO_PIN_15, fault_tp_level);
    GPIO_InitTypeDef fault_tp = {0};
    fault_tp.Pin = GPIO_PIN_15;
    fault_tp.Mode = GPIO_MODE_OUTPUT_PP;
    fault_tp.Pull = GPIO_NOPULL;
    fault_tp.Speed = GPIO_SPEED_FREQ_HIGH;
    HAL_GPIO_Init(GPIOA, &fault_tp);

    return true;
}

/* 硬件过流：算 DAC3 码 -> 稳态后开 COMP1 -> 稳定后清毛刺 BIF 并校验静态/挂起事件 -> 开 Break 中断 */
BspHwOcpStatus_t BSP_Power_EnableHwOcp(float w_offset_lsb, float ocp_a, uint16_t *out_dac_code)
{
    if (!isfinite(w_offset_lsb) || !isfinite(ocp_a) || (ocp_a <= 0.0f))
    {
        return BSP_HW_OCP_INIT_ERR;
    }

    /* 以实测 W 相零偏为基准计算 ocp_a 对应的 12 位 DAC3 码 */
    float dac_f = w_offset_lsb + (ocp_a / BOARD_I_PER_LSB) + 0.5f;
    if (!isfinite(dac_f))
    {
        return BSP_HW_OCP_INIT_ERR;
    }

    uint16_t dac_code;
    if (dac_f <= 0.0f)
    {
        dac_code = 0U;
    }
    else if (dac_f >= 4095.0f)
    {
        dac_code = 4095U;
    }
    else
    {
        dac_code = (uint16_t)dac_f;
    }

    if (out_dac_code != 0)
    {
        *out_dac_code = dac_code;
    }

    if (HAL_DAC_Start(&hdac3, DAC_CHANNEL_1) != HAL_OK ||
        HAL_DAC_SetValue(&hdac3, DAC_CHANNEL_1, DAC_ALIGN_12B_R, dac_code) != HAL_OK)
    {
        return BSP_HW_OCP_INIT_ERR;
    }
    /* 等 DAC3 稳定后再开 COMP1 */
    HAL_Delay(1U);

    if (HAL_COMP_Start(&hcomp1) != HAL_OK)
    {
        return BSP_HW_OCP_INIT_ERR;
    }
    /* 等 COMP1 启动稳定，屏蔽使能瞬间毛刺 */
    HAL_Delay(1U);

    /* 临界区内清一次启动毛刺 BIF，经 DSB 与回读确保清标志落盘后再核验静态电平与 BIF；此后不再清除 BIF */
    uint32_t basepri = BSP_Power_EnterCritical();
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_BREAK);
    __DSB();
    (void)TIM1->SR;
    if ((HAL_COMP_GetOutputLevel(&hcomp1) == COMP_OUTPUT_LEVEL_HIGH) ||
        (__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) != RESET))
    {
        BSP_Power_ExitCritical(basepri);
        return BSP_HW_OCP_TRIPPED;
    }

    __HAL_TIM_ENABLE_IT(&htim1, TIM_IT_BREAK);
    BSP_Power_ExitCritical(basepri);
    return BSP_HW_OCP_OK;
}

void BSP_Power_DisableBreakIT(void)
{
    __HAL_TIM_DISABLE_IT(&htim1, TIM_IT_BREAK);
}

/* 将 [0.0, 1.0] 归一化占空比四舍五入折算为 TIM1 CCR 比较值 [0, BOARD_PWM_ARR] */
static uint32_t duty_to_ccr(float duty)
{
    if (!isfinite(duty) || (duty <= 0.0f))
    {
        return 0U;
    }
    if (duty >= 1.0f)
    {
        return BOARD_PWM_ARR;
    }
    return (uint32_t)(duty * (float)BOARD_PWM_ARR + 0.5f);
}

/* 功率级 PWM 控制（直接写 TIM1->CCR1..3 寄存器，避免快环 HAL 宏/函数开销） */
void BSP_Power_SetDuty(float du, float dv, float dw)
{
    TIM1->CCR1 = duty_to_ccr(du);
    TIM1->CCR2 = duty_to_ccr(dv);
    TIM1->CCR3 = duty_to_ccr(dw);
}

void BSP_Power_PreparePwm(void)
{
    TIM1->CCER |= (TIM_CCER_CC1E | TIM_CCER_CC1NE |
                   TIM_CCER_CC2E | TIM_CCER_CC2NE |
                   TIM_CCER_CC3E | TIM_CCER_CC3NE);
    __DSB();
    (void)TIM1->CCER;
}

BspEnableMoeStatus_t BSP_Power_RequestMoe(void)
{
    if ((__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) != RESET) ||
        (HAL_COMP_GetOutputLevel(&hcomp1) == COMP_OUTPUT_LEVEL_HIGH))
    {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        __DSB();
        return BSP_MOE_TRIPPED;
    }

    TIM1->BDTR |= TIM_BDTR_MOE;
    __DSB();
    /* 退出 PRIMASK 前即时复检 BIF/COMP：若极短异步 Break 恰好落在此窗口，不等进中断即当场拉低 MOE */
    if ((__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) != RESET) ||
        (HAL_COMP_GetOutputLevel(&hcomp1) == COMP_OUTPUT_LEVEL_HIGH))
    {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        __DSB();
        return BSP_MOE_TRIPPED;
    }
    return BSP_MOE_OK;
}

BspEnableMoeStatus_t BSP_Power_WaitMoeReady(void)
{
    /* 170 MHz 下 APB2 写缓冲与 TIM1 BDTR 同步域存在若干拍延迟，有限次同步回读且联合复核 BIF/COMP */
    for (uint32_t retry = 0U; retry < 16U; retry++)
    {
        if ((__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) != RESET) ||
            (HAL_COMP_GetOutputLevel(&hcomp1) == COMP_OUTPUT_LEVEL_HIGH))
        {
            TIM1->BDTR &= ~TIM_BDTR_MOE;
            __DSB();
            return BSP_MOE_TRIPPED;
        }
        if ((TIM1->BDTR & TIM_BDTR_MOE) != 0U)
        {
            if ((__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) == RESET) &&
                (HAL_COMP_GetOutputLevel(&hcomp1) == COMP_OUTPUT_LEVEL_LOW))
            {
                return BSP_MOE_OK;
            }
            TIM1->BDTR &= ~TIM_BDTR_MOE;
            __DSB();
            return BSP_MOE_TRIPPED;
        }
        __NOP();
    }

    TIM1->BDTR &= ~TIM_BDTR_MOE;
    __DSB();
    return BSP_MOE_TIMEOUT;
}

void BSP_Power_EmergencyDisablePwm(void)
{
    if ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0U)
    {
        TIM1->BDTR &= ~TIM_BDTR_MOE;
        __DSB();
    }
}

/* 一次读出 4 路注入采样（直接寄存器操作清 ADC1 JEOS 并读 JDR1/JDR2）：i_raw[0..2]=U/V/W，vbus_raw=母线 */
bool BSP_Power_ReadInjectedRaw(uint16_t i_raw[3], uint16_t *vbus_raw)
{
    if ((ADC1->ISR & ADC_ISR_JEOS) == 0U)
    {
        return false;
    }
    ADC1->ISR = ADC_ISR_JEOS;

    i_raw[0] = (uint16_t)ADC1->JDR1;
    i_raw[1] = (uint16_t)ADC2->JDR1;
    i_raw[2] = (uint16_t)ADC1->JDR2;
    if (vbus_raw != 0)
    {
        *vbus_raw = (uint16_t)ADC2->JDR2;
    }
    return true;
}

/* 指示灯、调试脚、时间与临界区封装（让 servo 层零 HAL 依赖） */
void BSP_Power_SetFaultLed(bool on)
{
    /* PC6 与 PA15(H16 排针镜像) 均低有效，首次故障的下降沿用作封波测点。 */
    LED3_GPIO_Port->BSRR = on ? ((uint32_t)LED3_Pin << 16U) : (uint32_t)LED3_Pin;
    GPIOA->BSRR = on ? ((uint32_t)GPIO_PIN_15 << 16U) : (uint32_t)GPIO_PIN_15;
}

void BSP_Power_ToggleHeartbeatLed(void)
{
    HAL_GPIO_TogglePin(LED1_GPIO_Port, LED1_Pin);
}

void BSP_Power_SetDebugPin(bool high)
{
    /* 单周期 BSRR 原子置位/复位，避免快环测时脚引入 HAL_GPIO_WritePin 函数调用开销 */
    DBG_ADC_GPIO_Port->BSRR = high ? (uint32_t)DBG_ADC_Pin : ((uint32_t)DBG_ADC_Pin << 16U);
}

uint32_t BSP_Power_GetTickMs(void)
{
    return HAL_GetTick();
}

uint32_t BSP_Power_EnterCritical(void)
{
    uint32_t saved_basepri = __get_BASEPRI();
    const uint32_t mask = (BOARD_IRQ_PRIO_FAST << (8U - __NVIC_PRIO_BITS)) & 0xFFU;
    /* BASEPRI_MAX 仅在门槛更严格时收紧，绝不放宽嵌套临界区，且永远放行优先级 0 的 TIM1 Break */
    __set_BASEPRI_MAX(mask);
    __DSB();
    __ISB();
    return saved_basepri;
}

void BSP_Power_ExitCritical(uint32_t saved_basepri)
{
    __DSB();
    __set_BASEPRI(saved_basepri);
    __ISB();
}

uint32_t BSP_Power_EnterFaultCritical(void)
{
    uint32_t saved_primask = __get_PRIMASK();
    __disable_irq();
    __DSB();
    __ISB();
    return saved_primask;
}

void BSP_Power_ExitFaultCritical(uint32_t saved_primask)
{
    __DSB();
    if (saved_primask == 0U)
    {
        __enable_irq();
    }
    __ISB();
}

BspWaitUevStatus_t BSP_Power_WaitUpdateEvent(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    /* 只清 UIF，不清 BIF，等待约 25 us 后的下一次硬件 UEV 加载影子 CCR */
    __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);
    __DSB();
    (void)TIM1->SR;

    while (__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_UPDATE) == RESET)
    {
        if (__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) != RESET)
        {
            return BSP_WAIT_UEV_BREAK;
        }
        /* 调用方传入 2U 以覆盖最多 1 ms 的 SysTick 相位抖动，保证至少等满 1 ms */
        if ((HAL_GetTick() - t0) >= timeout_ms)
        {
            if (__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) != RESET)
            {
                return BSP_WAIT_UEV_BREAK;
            }
            return BSP_WAIT_UEV_TIMEOUT;
        }
    }

    if (__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) != RESET)
    {
        return BSP_WAIT_UEV_BREAK;
    }
    return BSP_WAIT_UEV_OK;
}

bool BSP_Power_IsMoeEnabled(void)
{
    return ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0U &&
            (TIM1->BDTR & TIM_BDTR_MOE) != 0U);
}

bool BSP_Power_IsHwBreakPending(void)
{
    const bool bif = ((RCC->APB2ENR & RCC_APB2ENR_TIM1EN) != 0U) &&
                     (__HAL_TIM_GET_FLAG(&htim1, TIM_FLAG_BREAK) != RESET);
    const bool comp_hi = (HAL_COMP_GetOutputLevel(&hcomp1) == COMP_OUTPUT_LEVEL_HIGH);
    return bif || comp_hi;
}

bool BSP_Power_ReadTimingFromTrigger(uint32_t *out_ticks)
{
    /* DIR -> CNT -> DIR 双检，防止读取瞬间恰好跨过波谷翻转 */
    uint32_t dir1 = (TIM1->CR1 & TIM_CR1_DIR);
    uint32_t cnt = TIM1->CNT;
    uint32_t dir2 = (TIM1->CR1 & TIM_CR1_DIR);

    if ((dir1 == 0U) || (dir2 == 0U) || (cnt > BOARD_PWM_ARR))
    {
        /* 已跨过谷值回到上升段或正处翻转边界，判超时/无效 */
        return false;
    }
    if (out_ticks != 0)
    {
        /* CCR4 = ARR - 1 触发点在上升段波峰前 1 拍，下降段读到 cnt 时已过 ARR + 1 - cnt 拍 */
        *out_ticks = (BOARD_PWM_ARR + 1U - cnt);
    }

    return true;
}
void BSP_Power_MemoryBarrier(void)
{
    __DMB();
}

uint32_t BSP_Power_GetStackSizeBytes(void)
{
    uintptr_t base = (uintptr_t)g_main_stack_base;
    uintptr_t top = (uintptr_t)g_main_stack_top;
    return (top > base) ? (uint32_t)(top - base) : 0U;
}

uint32_t BSP_Power_GetStackUsedPeakBytes(void)
{
    uintptr_t base = (uintptr_t)g_main_stack_base;
    uintptr_t top = (uintptr_t)g_main_stack_top;
    if (top <= base)
    {
        return 0U;
    }

    uint32_t total_bytes = (uint32_t)(top - base);
    uint32_t total_words = total_bytes / (uint32_t)sizeof(uint32_t);
    const volatile uint32_t *words = (const volatile uint32_t *)base;

    /* 从栈底（低地址）向上扫描未踩踏的 0xA5A5A5A5 染色字，得出真实历史栈高水位 */
    uint32_t free_words = 0U;
    while (free_words < total_words)
    {
        if (words[free_words] != BOARD_STACK_PAINT_PATTERN)
        {
            break;
        }
        free_words++;
    }

    uint32_t free_bytes = free_words * (uint32_t)sizeof(uint32_t);
    return (total_bytes > free_bytes) ? (total_bytes - free_bytes) : 0U;
}
