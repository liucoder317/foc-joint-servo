#include "bsp_can.h"
#include "bsp_can_tx.h"

#include "board_cfg.h"
#ifndef HOST_TEST
#include "stm32g4xx_hal.h"
#include "stm32g4xx_hal_fdcan.h"
#endif

#include <stddef.h>
#include <string.h>

#define BSP_CAN_STD_MASK (0x7FFU)  /* 标准标识符全部 11 位参与比较 */
#define BSP_CAN_FIFO_DEPTH (3U)    /* G431 硬件 FIFO0 深度，帧 */
#define BSP_CAN_IRQ_FLAGS (FDCAN_IR_RF0N | FDCAN_IR_RF0L | FDCAN_IR_BO)
#define BSP_CAN_ESTOP (1U)         /* 广播急停锁存 */
#define BSP_CAN_DISABLE (2U)       /* 广播安全封波 */
#define BSP_CAN_NODE_MAX (0x7FU)   /* 协议允许的最大源节点号 */

_Static_assert((BOARD_IRQ_PRIO_BREAK < BOARD_IRQ_PRIO_FAST) && (BOARD_IRQ_PRIO_FAST < BOARD_IRQ_PRIO_CAN) &&
               (BOARD_IRQ_PRIO_CAN < TICK_INT_PRIORITY), "CAN interrupt priority");
_Static_assert((BSP_CAN_RX_CAPACITY & (BSP_CAN_RX_CAPACITY - 1U)) == 0U, "RX capacity must divide 2^32");

static const uint16_t s_rx_ids[] = {0x000U, 0x301U, 0x401U, 0x700U};
static FDCAN_HandleTypeDef s_fdcan;
static BspCanTx_t s_tx; /* 发送与恢复均由主循环独占，中断不写发送队列 */
static bool s_ready; /* 主循环初始化成功后才允许访问外设 */
static bool s_reconfigure; /* 恢复重配失败仍视为离线，下次退避后重试 */
/* 同一时刻至多一帧紧急故障在途。周期反馈也可能先观察到它的发送完成位。 */
static struct
{
    uint32_t mask;
    bool sent;
    BspCan_Frame_t frame;
} s_emcy;

/* 中断独写入队计数，主循环独写出队计数。无符号差值在回绕时仍为占用帧数。 */
static volatile BspCan_Frame_t s_rx[BSP_CAN_RX_CAPACITY];
static volatile uint32_t s_head;
static volatile uint32_t s_tail;
static volatile uint32_t s_rx_order_seq; /* 全部入站帧共享的顺序戳 */
static volatile uint32_t s_rx_drops;     /* 普通队列满累计丢帧数 */
static volatile BspCan_Events_t s_events;
static volatile bool s_estop_active;     /* 外部安全请求电平，独立于待消费事件 */

/* 按 500 kbps 经典 CAN 参数初始化 FDCAN1、精确标准帧滤波器、FIFO0 阻塞模式与中断并启动 */
static bool configure_controller(void)
{
    /* 170 MHz / 17 / (1 + 16 + 3) = 500 kbit/s，采样点 17/20。 */
    s_fdcan = (FDCAN_HandleTypeDef){
        .Instance = FDCAN1,
        .Init = {
            .ClockDivider = FDCAN_CLOCK_DIV1,
            .FrameFormat = FDCAN_FRAME_CLASSIC,
            .Mode = FDCAN_MODE_NORMAL,
            .AutoRetransmission = ENABLE,
            .TransmitPause = DISABLE,
            .ProtocolException = DISABLE,
            .NominalPrescaler = 17U,
            .NominalSyncJumpWidth = 1U,
            .NominalTimeSeg1 = 16U,
            .NominalTimeSeg2 = 3U,
            .StdFiltersNbr = sizeof(s_rx_ids) / sizeof(s_rx_ids[0]),
            .ExtFiltersNbr = 0U,
            .TxFifoQueueMode = FDCAN_TX_QUEUE_OPERATION
        }
    };
    if ((__HAL_RCC_GET_FDCAN_SOURCE() != RCC_FDCANCLKSOURCE_PCLK1) ||
        (HAL_RCC_GetPCLK1Freq() != 170000000U) || (HAL_FDCAN_Init(&s_fdcan) != HAL_OK))
    {
        return false;
    }

    FDCAN_FilterTypeDef filter = {
        .IdType = FDCAN_STANDARD_ID,
        .FilterType = FDCAN_FILTER_MASK,
        .FilterConfig = FDCAN_FILTER_TO_RXFIFO0,
        .FilterID2 = BSP_CAN_STD_MASK
    };
    for (uint32_t i = 0U; i < s_fdcan.Init.StdFiltersNbr; i++)
    {
        filter.FilterIndex = i;
        filter.FilterID1 = s_rx_ids[i];
        if (HAL_FDCAN_ConfigFilter(&s_fdcan, &filter) != HAL_OK)
        {
            return false;
        }
    }
    /* 匹配 ID 的远程帧仍会通过滤波，取帧后必须再检查 RTR。 */
    return (HAL_FDCAN_ConfigGlobalFilter(&s_fdcan, FDCAN_REJECT, FDCAN_REJECT,
                                         FDCAN_FILTER_REMOTE, FDCAN_FILTER_REMOTE) == HAL_OK) &&
           (HAL_FDCAN_ConfigRxFifoOverwrite(&s_fdcan, FDCAN_RX_FIFO0, FDCAN_RX_FIFO_BLOCKING) == HAL_OK) &&
           (HAL_FDCAN_ConfigInterruptLines(&s_fdcan, FDCAN_IT_GROUP_RX_FIFO0 | FDCAN_IT_GROUP_PROTOCOL_ERROR,
                                           FDCAN_INTERRUPT_LINE0) == HAL_OK) &&
           (HAL_FDCAN_ActivateNotification(&s_fdcan, FDCAN_IT_RX_FIFO0_NEW_MESSAGE |
                                            FDCAN_IT_RX_FIFO0_MESSAGE_LOST | FDCAN_IT_BUS_OFF, 0U) == HAL_OK) &&
           (HAL_FDCAN_Start(&s_fdcan) == HAL_OK);
}

bool BSP_Can_Init(void)
{
    HAL_NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
    s_ready = false;
    s_reconfigure = false;
    s_emcy.mask = 0U;
    s_emcy.sent = false;
    s_head = 0U;
    s_tail = 0U;
    s_rx_order_seq = 0U;
    s_rx_drops = 0U;
    s_events = (BspCan_Events_t){0};
    s_estop_active = false;
    BspCanTx_Init(&s_tx);

    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_FDCAN_CONFIG(RCC_FDCANCLKSOURCE_PCLK1);
    __HAL_RCC_FDCAN_CLK_ENABLE();
    __HAL_RCC_FDCAN_FORCE_RESET();
    __HAL_RCC_FDCAN_RELEASE_RESET();
    HAL_NVIC_ClearPendingIRQ(FDCAN1_IT0_IRQn);
    GPIO_InitTypeDef gpio = {
        .Pin = GPIO_PIN_11 | GPIO_PIN_12, /* PA11 接收，PA12 发送 */
        .Mode = GPIO_MODE_AF_PP,
        .Pull = GPIO_NOPULL,
        .Speed = GPIO_SPEED_FREQ_HIGH,
        .Alternate = GPIO_AF9_FDCAN1
    };
    HAL_GPIO_Init(GPIOA, &gpio);
    if (!configure_controller())
    {
        __HAL_RCC_FDCAN_FORCE_RESET();
        __HAL_RCC_FDCAN_RELEASE_RESET();
        __HAL_RCC_FDCAN_CLK_DISABLE();
        HAL_GPIO_DeInit(GPIOA, gpio.Pin);
        HAL_NVIC_ClearPendingIRQ(FDCAN1_IT0_IRQn);
        return false;
    }
    s_ready = true;
    HAL_NVIC_SetPriority(FDCAN1_IT0_IRQn, BOARD_IRQ_PRIO_CAN, 0U);
    HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    return true;
}

/**
 * @brief  在 FDCAN1 接收中断中校验标准数据帧并分流至安全事件槽或普通环形接收队列
 * @param  header  HAL 读取到的接收帧头只读指针
 * @param  data    接收载荷字节数组指针
 */
static void receive_frame(const FDCAN_RxHeaderTypeDef *header, const uint8_t *data)
{
    const uint32_t order = ++s_rx_order_seq;
    if ((header->IdType != FDCAN_STANDARD_ID) || (header->RxFrameType != FDCAN_DATA_FRAME) ||
        (header->FDFormat != FDCAN_CLASSIC_CAN) || (header->DataLength > FDCAN_DLC_BYTES_8))
    {
        return;
    }
    if (header->Identifier == 0U)
    {
        if ((header->DataLength == FDCAN_DLC_BYTES_2) && (data[1] <= BSP_CAN_NODE_MAX) &&
            ((data[0] == BSP_CAN_ESTOP) || (data[0] == BSP_CAN_DISABLE)))
        {
            /* 两类分别保留最新源和顺序戳，封波请求不能覆盖尚未消费的急停。 */
            s_estop_active = (data[0] == BSP_CAN_ESTOP);
            volatile BspCan_SafetyEvent_t *slot = s_estop_active ? &s_events.estop : &s_events.safe_disable;
            slot->src_node = data[1];
            slot->rx_order_seq = order;
            slot->pending = true;
        }
        return;
    }

    const uint32_t head = s_head;
    if ((head - s_tail) >= BSP_CAN_RX_CAPACITY)
    {
        s_rx_drops++;
        return;
    }
    __DMB(); /* 观察到消费者释放后才能复用槽 */
    volatile BspCan_Frame_t *slot = &s_rx[head % BSP_CAN_RX_CAPACITY];
    slot->id = (uint16_t)header->Identifier;
    slot->dlc = (uint8_t)header->DataLength;
    slot->rx_order_seq = order;
    for (uint32_t i = 0U; i < sizeof(slot->data); i++)
    {
        slot->data[i] = (i < header->DataLength) ? data[i] : 0U;
    }
    __DMB();
    s_head = head + 1U;
}

void FDCAN1_IT0_IRQHandler(void)
{
    /* 只清本次快照置位的写一清零位，新到帧会再次挂起中断。 */
    const uint32_t flags = FDCAN1->IR & BSP_CAN_IRQ_FLAGS;
    if ((flags & FDCAN_IR_RF0L) != 0U)
    {
        /* 先发布再清硬件位，ADC/Break 即使在交接中抢占也能观测到丢帧。 */
        s_events.rf0l = true;
    }
    FDCAN1->IR = flags;
    /* BO 在进入和退出离线态时均会置位，恢复沿不能重新报故障。 */
    if (((flags & FDCAN_IR_BO) != 0U) && ((FDCAN1->PSR & FDCAN_PSR_BO) != 0U))
    {
        s_events.bus_off = true;
    }
    for (uint32_t i = 0U; i < BSP_CAN_FIFO_DEPTH; i++)
    {
        if (HAL_FDCAN_GetRxFifoFillLevel(&s_fdcan, FDCAN_RX_FIFO0) == 0U)
        {
            break;
        }
        /* HAL 按原始 DLC 先复制再返回，异常 DLC 最大可写 64 字节。缓冲区仅本中断使用。 */
        static FDCAN_RxHeaderTypeDef header;
        static uint8_t data[64];
        if (HAL_FDCAN_GetRxMessage(&s_fdcan, FDCAN_RX_FIFO0, &header, data) != HAL_OK)
        {
            s_events.rf0l = true;
            break;
        }
        receive_frame(&header, data);
    }
    __DSB();
}

BspCan_Events_t BSP_Can_TakeEvents(void)
{
    /* 只屏蔽 CAN 及低优先级中断，保留原有更严格的屏蔽门槛。 */
    const uint32_t saved = __get_BASEPRI();
    __set_BASEPRI_MAX(BOARD_IRQ_PRIO_CAN << (8U - __NVIC_PRIO_BITS));
    __DSB();
    __ISB();
    const BspCan_Events_t events = s_events;
    s_events = (BspCan_Events_t){0};
    __DMB();
    __set_BASEPRI(saved);
    return events;
}

bool BSP_Can_IsEstopActive(void)
{
    return s_estop_active;
}

bool BSP_Can_IsBusOff(void)
{
    return s_reconfigure || (s_ready && ((FDCAN1->PSR & FDCAN_PSR_BO) != 0U));
}

bool BSP_Can_RxLossPendingLocked(void)
{
    return s_events.rf0l || (s_ready && ((FDCAN1->IR & FDCAN_IR_RF0L) != 0U));
}

bool BSP_Can_HasPendingSafety(void)
{
    /* 提交临界区可能已经屏蔽 CAN，尚未分类的硬件帧也暂缓开波和复位。 */
    return !s_ready || s_events.estop.pending || s_events.safe_disable.pending || s_events.rf0l ||
           s_events.bus_off || BSP_Can_IsEstopActive() || BSP_Can_IsBusOff() ||
           ((FDCAN1->IR & BSP_CAN_IRQ_FLAGS) != 0U) || ((FDCAN1->RXF0S & FDCAN_RXF0S_F0FL) != 0U);
}

/* 读取硬件发送状态寄存器同步本地 3 槽位镜像，并更新在途 EMCY 帧发送完成标志 */
static void sync_tx(void)
{
    /* 先读新增请求，再读已挂起请求，避免漏掉两者间的交接。 */
    const uint32_t txbar = FDCAN1->TXBAR & FDCAN_TXBAR_AR;
    const uint32_t txbrp = FDCAN1->TXBRP & FDCAN_TXBRP_TRP;
    const uint32_t txbto = FDCAN1->TXBTO & FDCAN_TXBTO_TO;
    const uint32_t txbcf = FDCAN1->TXBCF & FDCAN_TXBCF_CF;
    BspCanTx_SyncSlots(&s_tx, txbrp, txbar, txbto, txbcf);
    if (((txbar | txbrp) & s_emcy.mask) == 0U && ((txbto | txbcf) & s_emcy.mask) != 0U)
    {
        s_emcy.sent = (txbto & s_emcy.mask) != 0U;
        s_emcy.mask = 0U;
    }
}

/* 取消当前所有已登记占用的发送槽并校验硬件挂起位已清零且取消标志置位，全部清净返回 true */
static bool cancel_pending_tx(void)
{
    sync_tx();
    uint32_t mask = 0U;
    for (uint32_t i = 0U; i < CAN_TX_SLOTS; i++)
    {
        /* 包括软件已提交、硬件尚未报告状态的扫描窗口。 */
        if (s_tx.slots[i].busy) { mask |= 1U << i; }
    }
    if (mask != 0U)
    {
        FDCAN1->TXBCR = mask;
        __DSB();
    }
    const uint32_t adding = FDCAN1->TXBAR & FDCAN_TXBAR_AR;
    const uint32_t pending = FDCAN1->TXBRP & FDCAN_TXBRP_TRP;
    return ((adding | pending) == 0U) && ((FDCAN1->TXBCF & mask) == mask);
}

void BSP_Can_RequestRecovery(void)
{
    if (!s_reconfigure && (!BSP_Can_IsBusOff() || ((FDCAN1->CCCR & FDCAN_CCCR_INIT) == 0U)))
    {
        return;
    }
    const bool clean = !s_reconfigure && cancel_pending_tx();
    BspCanTx_Init(&s_tx);
    s_emcy.mask = 0U; /* 未确认的故障位仍由上层保留，周期反馈必须重新生成。 */
    if (clean)
    {
        CLEAR_BIT(FDCAN1->CCCR, FDCAN_CCCR_INIT);
        return;
    }

    /* INIT 内取消无法当拍确认时，不带旧请求退出。只屏蔽本外设，不动接收顺序和安全锁存。 */
    HAL_NVIC_DisableIRQ(FDCAN1_IT0_IRQn);
    s_ready = false;
    __HAL_RCC_FDCAN_FORCE_RESET();
    __HAL_RCC_FDCAN_RELEASE_RESET();
    HAL_NVIC_ClearPendingIRQ(FDCAN1_IT0_IRQn);
    s_reconfigure = !configure_controller();
    if (!s_reconfigure)
    {
        s_ready = true;
        HAL_NVIC_EnableIRQ(FDCAN1_IT0_IRQn);
    }
}

uint32_t BSP_Can_GetRxOrder(void)
{
    return s_rx_order_seq;
}

bool BSP_Can_TryPopRx(BspCan_Frame_t *out)
{
    const uint32_t tail = s_tail;
    if ((out == NULL) || (tail == s_head))
    {
        return false;
    }
    __DMB();
    *out = s_rx[tail % BSP_CAN_RX_CAPACITY];
    __DMB(); /* 完成复制后再向中断释放槽 */
    s_tail = tail + 1U;
    return true;
}

bool BSP_Can_TrySend(const BspCan_Frame_t *frame)
{
    if (!s_ready || (frame == NULL) || (frame->id > BSP_CAN_STD_MASK) || (frame->dlc > 8U) ||
        BSP_Can_IsBusOff())
    {
        return false;
    }

    sync_tx();
    const bool emergency = frame->id == CAN_TX_EMCY_ID;
    if (emergency && s_emcy.sent && (s_emcy.frame.dlc == frame->dlc) &&
        (memcmp(s_emcy.frame.data, frame->data, frame->dlc) == 0))
    {
        s_emcy.sent = false;
        return true;
    }
    const uint32_t fqs = FDCAN1->TXFQS;
    const uint32_t put_index = (fqs & FDCAN_TXFQS_TFQPI) >> FDCAN_TXFQS_TFQPI_Pos;
    if (!BspCanTx_CanEnqueue(&s_tx, frame->id, (fqs & FDCAN_TXFQS_TFQF) != 0U, put_index))
    {
        return false;
    }
    const FDCAN_TxHeaderTypeDef header = {
        .Identifier = frame->id,
        .IdType = FDCAN_STANDARD_ID,
        .TxFrameType = FDCAN_DATA_FRAME,
        .DataLength = frame->dlc,
        .ErrorStateIndicator = FDCAN_ESI_ACTIVE,
        .BitRateSwitch = FDCAN_BRS_OFF,
        .FDFormat = FDCAN_CLASSIC_CAN,
        .TxEventFifoControl = FDCAN_NO_TX_EVENTS
    };
    if (HAL_FDCAN_AddMessageToTxFifoQ(&s_fdcan, &header, frame->data) != HAL_OK)
    {
        return false;
    }
    const uint32_t mask = HAL_FDCAN_GetLatestTxFifoQRequestBuffer(&s_fdcan);
    if (!BspCanTx_RecordSubmit(&s_tx, mask, frame->id))
    {
        FDCAN1->TXBCR = mask & FDCAN_TXBCR_CR;
        return false;
    }
    if (emergency)
    {
        /* 故障上报以同一载荷的发送完成为准，单纯入队不能清掉上层待发位。 */
        s_emcy.frame = *frame;
        s_emcy.mask = mask;
        s_emcy.sent = false;
        return false;
    }
    return true;
}
