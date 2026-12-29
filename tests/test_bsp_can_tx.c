#include "bsp_can_tx.h"
#include "motion_can_proto.h"
#include "test_mini.h"
#include "test_can_recovery_hal.h"
#include "bsp_can.c"

#define FEEDBACK MOTION_CAN_ID_TPDO1_FOC
#define EMERGENCY MOTION_CAN_ID_EMCY_FOC
#define OTHER_ID (0x321U)

_Static_assert(CAN_TX_SLOTS == 3U, "G431 queue depth");
_Static_assert(CAN_TX_EMCY_ID == EMERGENCY, "reserved CAN ID must match the protocol");
_Static_assert(FEEDBACK == 0x181U && EMERGENCY == 0x081U, "FOC identifiers");

static void test_submit_uses_actual_one_hot_mask(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    BspCanTx_RecordSubmit(&tx, 4U, FEEDBACK);
    BspCanTx_RecordSubmit(&tx, 1U, 0U);
    BspCanTx_RecordSubmit(&tx, 2U, EMERGENCY);
    BspCanTx_RecordSubmit(&tx, 0U, OTHER_ID);
    BspCanTx_RecordSubmit(&tx, 3U, OTHER_ID);
    BspCanTx_RecordSubmit(&tx, 8U, OTHER_ID);
    ASSERT_TRUE(tx.slots[0].busy && tx.slots[0].id == 0U);
    ASSERT_TRUE(tx.slots[1].busy && tx.slots[1].id == EMERGENCY);
    ASSERT_TRUE(tx.slots[2].busy && tx.slots[2].id == FEEDBACK);
}

static void test_init_and_bus_off_reset(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    BspCanTx_RecordSubmit(&tx, 1U, FEEDBACK);
    BspCanTx_RecordSubmit(&tx, 2U, EMERGENCY);
    BspCanTx_RecordSubmit(&tx, 4U, OTHER_ID);
    BspCanTx_Init(&tx);
    for (uint32_t i = 0U; i < CAN_TX_SLOTS; i++)
    {
        ASSERT_TRUE(!tx.slots[i].busy && tx.slots[i].id == 0U);
    }
}

static void test_zero_tffl_does_not_block_or_reserve(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    BspCanTx_SyncSlots(&tx, 0U, 0U, 0U, 0U);
    /* TXFQS 全零时写指针指向槽 0，未提交可再次尝试。 */
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, FEEDBACK, false, 0U));
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, FEEDBACK, false, 0U));
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, EMERGENCY, false, 0U));
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, 0U, false, 0U));
}

static void test_hardware_full_overrides_empty_table(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, EMERGENCY, true, 0U));
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, FEEDBACK, true, 0U));
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, OTHER_ID, true, 0U));
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, EMERGENCY, false, CAN_TX_SLOTS));
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, FEEDBACK, false, UINT32_MAX));
}

static void test_three_busy_even_if_tfqf_clear(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    BspCanTx_RecordSubmit(&tx, 1U, 0x310U);
    BspCanTx_RecordSubmit(&tx, 2U, 0x311U);
    BspCanTx_RecordSubmit(&tx, 4U, 0x312U);
    BspCanTx_SyncSlots(&tx, 7U, 0U, 0U, 0U);
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, EMERGENCY, false, 0U));
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, FEEDBACK, false, 1U));
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, OTHER_ID, false, 2U));
}

static void test_pending_hardware_slots_count_after_reset(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    BspCanTx_SyncSlots(&tx, 7U, 0U, 0U, 0U);
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, EMERGENCY, false, 2U));
    BspCanTx_SyncSlots(&tx, 0U, 0U, 7U, 0U);
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, EMERGENCY, false, 2U));
}

static void test_feedback_cannot_overtake_high_slot(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    BspCanTx_RecordSubmit(&tx, 4U, FEEDBACK);
    BspCanTx_SyncSlots(&tx, 4U, 0U, 0U, 0U);
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, FEEDBACK, false, 0U));
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, EMERGENCY, false, 0U));
    BspCanTx_SyncSlots(&tx, 0U, 0U, 4U, 0U);
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, FEEDBACK, false, 0U));
}

static void test_last_slot_reserved_for_emergency(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    BspCanTx_RecordSubmit(&tx, 1U, 0x310U);
    BspCanTx_RecordSubmit(&tx, 4U, 0x311U);
    BspCanTx_SyncSlots(&tx, 5U, 0U, 0U, 0U);
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, FEEDBACK, false, 1U));
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, OTHER_ID, false, 1U));
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, EMERGENCY, false, 1U));
}

static void test_emergency_waits_for_first_fault_completion(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    BspCanTx_RecordSubmit(&tx, 2U, EMERGENCY);
    BspCanTx_SyncSlots(&tx, 2U, 0U, 0U, 0U);
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, EMERGENCY, false, 0U));
    BspCanTx_SyncSlots(&tx, 0U, 0U, 0U, 0U);
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, EMERGENCY, false, 0U));
    BspCanTx_SyncSlots(&tx, 0U, 0U, 2U, 0U);
    ASSERT_TRUE(!tx.slots[1].busy);
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, EMERGENCY, false, 1U));
}

static void test_other_id_and_two_free_slots(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    BspCanTx_RecordSubmit(&tx, 1U, OTHER_ID);
    BspCanTx_SyncSlots(&tx, 1U, 0U, 0U, 0U);
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, OTHER_ID, false, 1U));
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, 0x7FFU, false, 1U));
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, FEEDBACK, false, 2U));
}

static void test_scan_delay_preserves_owner(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    BspCanTx_RecordSubmit(&tx, 4U, FEEDBACK);
    BspCanTx_SyncSlots(&tx, 0U, 0U, 0U, 0U);
    ASSERT_TRUE(tx.slots[2].busy && tx.slots[2].id == FEEDBACK);
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, FEEDBACK, false, 0U));
    ASSERT_TRUE(!tx.slots[0].busy && !tx.slots[1].busy);
}

static void test_completion_and_cancel_release_only_matching_slot(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    BspCanTx_RecordSubmit(&tx, 1U, EMERGENCY);
    BspCanTx_RecordSubmit(&tx, 2U, FEEDBACK);
    BspCanTx_SyncSlots(&tx, 2U, 0U, 1U, 1U);
    ASSERT_TRUE(!tx.slots[0].busy);
    ASSERT_TRUE(tx.slots[1].busy && tx.slots[1].id == FEEDBACK);
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, EMERGENCY, false, 0U));
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, FEEDBACK, false, 0U));
}

static void test_cancel_alone_and_reuse(void)
{
    BspCanTx_t tx;
    BspCanTx_Init(&tx);
    BspCanTx_RecordSubmit(&tx, 4U, OTHER_ID);
    BspCanTx_SyncSlots(&tx, 0U, 0U, 0U, 4U);
    ASSERT_TRUE(!tx.slots[2].busy);
    BspCanTx_RecordSubmit(&tx, 4U, FEEDBACK);
    BspCanTx_SyncSlots(&tx, 4U, 0U, 0U, 0U);
    ASSERT_TRUE(!BspCanTx_CanEnqueue(&tx, FEEDBACK, false, 0U));
    ASSERT_TRUE(BspCanTx_CanEnqueue(&tx, OTHER_ID, false, 0U));
}

static const BspCan_Frame_t old_feedback = {.id = FEEDBACK, .dlc = 8U, .data = {MOTION_CAN_STATE_OP_ENABLED}};
static const BspCan_Frame_t fault_feedback = {.id = FEEDBACK, .dlc = 8U,
    .data = {MOTION_CAN_STATE_FAULT_LATCHED, MOTION_CAN_FAULT_CAN_BUS_OFF}};
static const BspCan_Frame_t emergency = {.id = EMERGENCY, .dlc = 4U,
    .data = {MOTION_CAN_FAULT_OCP_SW, MOTION_CAN_SEV_FATAL_LATCH, 2U}};

static bool start_can(void)
{
    init_fails = false;
    cancel_completes = false;
    stale_on_start = false;
    submissions = 0U;
    resets = 0U;
    return BSP_Can_Init();
}

static void test_rx_loss_boundary(void)
{
    ASSERT_TRUE(start_can());
    registers.IR = FDCAN_IR_RF0N | FDCAN_IR_BO;
    ASSERT_TRUE(!BSP_Can_RxLossPendingLocked());
    registers.IR |= FDCAN_IR_RF0L;
    ASSERT_TRUE(BSP_Can_RxLossPendingLocked() && (registers.IR & FDCAN_IR_RF0L));
    FDCAN1_IT0_IRQHandler();
    registers.IR = 0U; /* 寄存器替身不模拟写一清零 */
    ASSERT_TRUE(BSP_Can_RxLossPendingLocked());
    ASSERT_TRUE(BSP_Can_TakeEvents().rf0l && !BSP_Can_RxLossPendingLocked());
}

static void test_scan_delay_blocks_other_id(void)
{
    ASSERT_TRUE(start_can());
    ASSERT_TRUE(!BSP_Can_TrySend(&emergency) && submissions == 1U);
    registers.TXBAR = 0U;
    ASSERT_TRUE(!BSP_Can_TrySend(&old_feedback) && submissions == 1U);
    ASSERT_TRUE(!BspCanTx_RecordSubmit(&s_tx, 1U, FEEDBACK));
    ASSERT_TRUE(s_tx.slots[0].busy && s_tx.slots[0].id == EMERGENCY);
    registers.TXBAR = 1U;
    registers.TXBTO = 1U;
    registers.TXBCF = 1U;
    ASSERT_TRUE(!BSP_Can_TrySend(&old_feedback));
    ASSERT_TRUE(!BSP_Can_TrySend(&emergency));
    registers.TXFQS = 3U << FDCAN_TXFQS_TFQPI_Pos;
    ASSERT_TRUE(!BSP_Can_TrySend(&old_feedback) && submissions == 1U);
    registers.TXFQS = 1U << FDCAN_TXFQS_TFQPI_Pos;
    ASSERT_TRUE(BSP_Can_TrySend(&old_feedback) && submissions == 2U);
    ASSERT_TRUE(s_tx.slots[0].id == EMERGENCY && s_tx.slots[1].id == FEEDBACK);
}

static void test_bus_off_cancels_or_resets(void)
{
    for (unsigned i = 0U; i < 3U; i++)
    {
        ASSERT_TRUE(start_can());
        ASSERT_TRUE(BSP_Can_TrySend(&old_feedback));
        registers.TXBAR = 0U;
        registers.TXBRP = 1U;
        registers.TXFQS = 1U << FDCAN_TXFQS_TFQPI_Pos;
        ASSERT_TRUE(!BSP_Can_TrySend(&emergency) && submissions == 2U);
        if (i == 2U) { registers.TXBAR = 0U; } /* 已登记，尚未看到挂起位 */
        registers.PSR = FDCAN_PSR_BO;
        registers.CCCR = FDCAN_CCCR_INIT;
        s_rx_order_seq = 1234U;
        s_estop_active = true;
        s_events.estop = (BspCan_SafetyEvent_t){.pending = true, .src_node = 7U, .rx_order_seq = 1234U};
        s_events.rf0l = true;
        cancel_completes = (i == 0U);
        BSP_Can_RequestRecovery();
        ASSERT_TRUE(!stale_on_start && !BSP_Can_IsBusOff() && irq_enabled);
        ASSERT_TRUE(resets == (cancel_completes ? 1U : 2U));
        if (cancel_completes) { ASSERT_TRUE(registers.TXBCR == 3U); }
        ASSERT_TRUE(!registers.TXBRP && !registers.TXBAR && submissions == 2U);
        ASSERT_TRUE(!s_tx.slots[0].busy && !s_tx.slots[1].busy && !s_tx.slots[2].busy);
        ASSERT_TRUE(BSP_Can_GetRxOrder() == 1234U && BSP_Can_IsEstopActive());
        const BspCan_Events_t events = BSP_Can_TakeEvents();
        ASSERT_TRUE(events.rf0l && events.estop.pending && events.estop.src_node == 7U && events.estop.rx_order_seq == 1234U);

        /* 上层待发位仍在，只有同一故障真正发出后才返回成功。 */
        registers.TXFQS = 0U;
        ASSERT_TRUE(!BSP_Can_TrySend(&emergency) && last_id == EMERGENCY && submissions == 3U);
        registers.TXBAR = 0U;
        registers.TXBTO = 1U;
        ASSERT_TRUE(BSP_Can_TrySend(&fault_feedback) && last_id == FEEDBACK && last_data == MOTION_CAN_STATE_FAULT_LATCHED);
        ASSERT_TRUE(BSP_Can_TrySend(&emergency) && submissions == 4U);
    }
}

static void test_bus_off_retry_after_config_failure(void)
{
    ASSERT_TRUE(start_can());
    ASSERT_TRUE(BSP_Can_TrySend(&old_feedback));
    registers.PSR = FDCAN_PSR_BO;
    registers.CCCR = FDCAN_CCCR_INIT;
    init_fails = true;
    BSP_Can_RequestRecovery();
    ASSERT_TRUE(!irq_enabled && BSP_Can_IsBusOff() && BSP_Can_HasPendingSafety());
    ASSERT_TRUE(!BSP_Can_TrySend(&old_feedback));
    init_fails = false;
    BSP_Can_RequestRecovery();
    ASSERT_TRUE(!BSP_Can_IsBusOff() && irq_enabled && !stale_on_start && resets == 3U);
    ASSERT_TRUE(BSP_Can_TrySend(&fault_feedback) && last_data == MOTION_CAN_STATE_FAULT_LATCHED);
}

static void test_emergency_confirm_payload(void)
{
    ASSERT_TRUE(start_can());
    ASSERT_TRUE(!BSP_Can_TrySend(&emergency));
    registers.TXBAR = 0U;
    registers.TXBCF = 1U;
    ASSERT_TRUE(!BSP_Can_TrySend(&emergency) && submissions == 2U);
    registers.TXBAR = 0U;
    registers.TXBTO = 1U;
    BspCan_Frame_t other = emergency;
    other.data[2]++;
    ASSERT_TRUE(!BSP_Can_TrySend(&other) && submissions == 3U);
    registers.TXBAR = 0U;
    registers.TXBTO = 1U;
    ASSERT_TRUE(BSP_Can_TrySend(&other) && submissions == 3U);
}

int main(void)
{
    RUN_TEST(test_scan_delay_blocks_other_id);
    RUN_TEST(test_rx_loss_boundary);
    RUN_TEST(test_bus_off_cancels_or_resets);
    RUN_TEST(test_bus_off_retry_after_config_failure);
    RUN_TEST(test_emergency_confirm_payload);
    RUN_TEST(test_submit_uses_actual_one_hot_mask);
    RUN_TEST(test_init_and_bus_off_reset);
    RUN_TEST(test_zero_tffl_does_not_block_or_reserve);
    RUN_TEST(test_hardware_full_overrides_empty_table);
    RUN_TEST(test_three_busy_even_if_tfqf_clear);
    RUN_TEST(test_pending_hardware_slots_count_after_reset);
    RUN_TEST(test_feedback_cannot_overtake_high_slot);
    RUN_TEST(test_last_slot_reserved_for_emergency);
    RUN_TEST(test_emergency_waits_for_first_fault_completion);
    RUN_TEST(test_other_id_and_two_free_slots);
    RUN_TEST(test_scan_delay_preserves_owner);
    RUN_TEST(test_completion_and_cancel_release_only_matching_slot);
    RUN_TEST(test_cancel_alone_and_reuse);
    TEST_SUMMARY();
}
