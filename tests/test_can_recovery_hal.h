#ifndef TEST_CAN_RECOVERY_HAL_H
#define TEST_CAN_RECOVERY_HAL_H

#include <stdbool.h>
#include <stdint.h>

/* 只模拟 BSP 用到的寄存器及 HAL 边界。取消是否在屏障前完成由用例注入。 */
typedef struct
{
    uint32_t IR, PSR, RXF0S, CCCR, TXBAR, TXBRP, TXBTO, TXBCF, TXFQS, TXBCR;
} TestCanRegisters_t;
static TestCanRegisters_t registers;
static bool irq_enabled, cancel_completes, init_fails, stale_on_start;
static unsigned resets, submissions;
static uint32_t last_mask, last_id;
static uint8_t last_data;
#define FDCAN1 (&registers)
#define FDCAN_TXFQS_TFQPI_Pos 16U
#define FDCAN_TXFQS_TFQPI (3U << 16U)
#define FDCAN_TXFQS_TFQF (1U << 21U)
#define FDCAN_TXBAR_AR 7U
#define FDCAN_TXBRP_TRP 7U
#define FDCAN_TXBCR_CR 7U
#define FDCAN_TXBTO_TO 7U
#define FDCAN_TXBCF_CF 7U
#define FDCAN_CCCR_INIT 1U
#define FDCAN_PSR_BO (1U << 7U)
#define FDCAN_IR_RF0N 1U
#define FDCAN_IR_RF0L 8U
#define FDCAN_IR_BO (1U << 25U)
#define FDCAN_RXF0S_F0FL 15U
#define TICK_INT_PRIORITY 15U
#define __NVIC_PRIO_BITS 4U
#define __get_BASEPRI() 0U
#define __set_BASEPRI_MAX(x) ((void)(x))
#define __set_BASEPRI(x) ((void)(x))
#define __ISB() ((void)0)
#define __DMB() ((void)0)
static void __DSB(void)
{
    if (cancel_completes && (registers.CCCR & FDCAN_CCCR_INIT))
    {
        registers.TXBCF |= registers.TXBCR;
        registers.TXBAR &= ~registers.TXBCR;
        registers.TXBRP &= ~registers.TXBCR;
    }
}
static void test_start(void)
{
    if (registers.TXBRP || registers.TXBAR) { stale_on_start = true; }
    registers.CCCR = 0U;
    registers.PSR = 0U;
}
#define CLEAR_BIT(reg, bit) test_start()
#define HAL_NVIC_DisableIRQ(irq) (irq_enabled = false)
#define HAL_NVIC_EnableIRQ(irq) (irq_enabled = true)
#define HAL_NVIC_ClearPendingIRQ(irq) ((void)0)
#define HAL_NVIC_SetPriority(irq, prio, sub) ((void)0)
#define __HAL_RCC_FDCAN_FORCE_RESET() (++resets, registers = (TestCanRegisters_t){.CCCR = FDCAN_CCCR_INIT})
#define __HAL_RCC_FDCAN_RELEASE_RESET() ((void)0)
#define __HAL_RCC_FDCAN_CLK_DISABLE() ((void)0)
#define __HAL_RCC_FDCAN_CLK_ENABLE() ((void)0)
#define __HAL_RCC_GPIOA_CLK_ENABLE() ((void)0)
#define __HAL_RCC_FDCAN_CONFIG(src) ((void)0)
#define RCC_FDCANCLKSOURCE_PCLK1 1U
#define __HAL_RCC_GET_FDCAN_SOURCE() RCC_FDCANCLKSOURCE_PCLK1
#define HAL_RCC_GetPCLK1Freq() 170000000U
#define GPIO_PIN_11 (1U << 11U)
#define GPIO_PIN_12 (1U << 12U)
#define GPIO_MODE_AF_PP 0U
#define GPIO_NOPULL 0U
#define GPIO_SPEED_FREQ_HIGH 0U
#define GPIO_AF9_FDCAN1 9U
typedef struct { uint32_t Pin, Mode, Pull, Speed, Alternate; } GPIO_InitTypeDef;
#define HAL_GPIO_Init(port, gpio) ((void)(gpio))
#define HAL_GPIO_DeInit(port, pin) ((void)(pin))

typedef struct
{
    TestCanRegisters_t *Instance;
    struct
    {
        uint32_t ClockDivider, FrameFormat, Mode, AutoRetransmission, TransmitPause, ProtocolException;
        uint32_t NominalPrescaler, NominalSyncJumpWidth, NominalTimeSeg1, NominalTimeSeg2;
        uint32_t StdFiltersNbr, ExtFiltersNbr, TxFifoQueueMode;
    } Init;
} FDCAN_HandleTypeDef;
typedef struct { uint32_t IdType, FilterType, FilterConfig, FilterIndex, FilterID1, FilterID2; } FDCAN_FilterTypeDef;
typedef struct { uint32_t Identifier, IdType, RxFrameType, FDFormat, DataLength; } FDCAN_RxHeaderTypeDef;
typedef struct
{
    uint32_t Identifier, IdType, TxFrameType, DataLength, ErrorStateIndicator, BitRateSwitch, FDFormat, TxEventFifoControl;
} FDCAN_TxHeaderTypeDef;
#define HAL_OK 0U
#define ENABLE 1U
#define DISABLE 0U
#define FDCAN_CLOCK_DIV1 0U
#define FDCAN_FRAME_CLASSIC 0U
#define FDCAN_MODE_NORMAL 0U
#define FDCAN_TX_QUEUE_OPERATION 1U
#define FDCAN_STANDARD_ID 0U
#define FDCAN_FILTER_MASK 0U
#define FDCAN_FILTER_TO_RXFIFO0 1U
#define FDCAN_DATA_FRAME 0U
#define FDCAN_CLASSIC_CAN 0U
#define FDCAN_DLC_BYTES_2 2U
#define FDCAN_DLC_BYTES_8 8U
#define FDCAN_ESI_ACTIVE 0U
#define FDCAN_BRS_OFF 0U
#define FDCAN_NO_TX_EVENTS 0U
#define HAL_FDCAN_Init(handle) ((unsigned)init_fails)
#define HAL_FDCAN_ConfigFilter(handle, filter) ((void)(filter), HAL_OK)
#define HAL_FDCAN_ConfigGlobalFilter(...) HAL_OK
#define HAL_FDCAN_ConfigRxFifoOverwrite(...) HAL_OK
#define HAL_FDCAN_ConfigInterruptLines(...) HAL_OK
#define HAL_FDCAN_ActivateNotification(...) HAL_OK
#define HAL_FDCAN_Start(handle) (test_start(), HAL_OK)
#define HAL_FDCAN_GetRxFifoFillLevel(...) 0U
#define HAL_FDCAN_GetRxMessage(...) 1U
#define HAL_FDCAN_GetLatestTxFifoQRequestBuffer(handle) last_mask
static unsigned HAL_FDCAN_AddMessageToTxFifoQ(FDCAN_HandleTypeDef *handle, const FDCAN_TxHeaderTypeDef *header,
                                               const uint8_t *data)
{
    const uint32_t index = (handle->Instance->TXFQS & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
    last_mask = 1U << index;
    registers.TXBAR |= last_mask;
    registers.TXBTO &= ~last_mask;
    registers.TXBCF &= ~last_mask;
    last_id = header->Identifier;
    last_data = data[0];
    submissions++;
    return HAL_OK;
}

#endif
