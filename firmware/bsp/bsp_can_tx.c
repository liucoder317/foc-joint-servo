#include "bsp_can_tx.h"

void BspCanTx_Init(BspCanTx_t *tx)
{
    *tx = (BspCanTx_t){0};
}

bool BspCanTx_RecordSubmit(BspCanTx_t *tx, uint32_t slot_mask, uint16_t id)
{
    for (uint32_t i = 0U; i < CAN_TX_SLOTS; i++)
    {
        if ((slot_mask == (1U << i)) && !tx->slots[i].busy)
        {
            tx->slots[i] = (BspCanTx_Slot_t){.id = id, .busy = true};
            return true;
        }
    }
    return false;
}

void BspCanTx_SyncSlots(BspCanTx_t *tx, uint32_t txbrp, uint32_t txbar, uint32_t txbto, uint32_t txbcf)
{
    for (uint32_t i = 0U; i < CAN_TX_SLOTS; i++)
    {
        const uint32_t mask = 1U << i;
        if (((txbrp | txbar) & mask) != 0U)
        {
            /* 硬件仍有请求挂起，保住占用状态且不覆盖已登记的 CAN ID */
            tx->slots[i].busy = true;
        }
        else if (((txbto | txbcf) & mask) != 0U)
        {
            /* 硬件不再挂起，且明确汇报发送完成或取消完成（兼容同置位）：释放槽位 */
            tx->slots[i] = (BspCanTx_Slot_t){0};
        }
        /* 四位全 0 属于 Tx 扫描延迟窗口，保持原状不误释放 */
    }
}

bool BspCanTx_CanEnqueue(const BspCanTx_t *tx, uint16_t id, bool queue_full, uint32_t put_index)
{
    /* 其他槽空闲也不能覆盖尚未推进写指针的当前槽。 */
    if (queue_full || (put_index >= CAN_TX_SLOTS) || tx->slots[put_index].busy)
    {
        return false;
    }

    uint32_t busy_cnt = 0U;
    for (uint32_t i = 0U; i < CAN_TX_SLOTS; i++)
    {
        if (tx->slots[i].busy)
        {
            /* 同 ID 禁止并发在途，防止 TX Queue 小槽号优先导致帧顺序颠倒 */
            if (tx->slots[i].id == id)
            {
                return false;
            }
            busy_cnt++;
        }
    }

    /* 为从站故障帧（0x081）始终预留最后 1 个空槽，其他帧至少需 2 个空槽 */
    const uint32_t free_cnt = CAN_TX_SLOTS - busy_cnt;
    const uint32_t min_free = (id == CAN_TX_EMCY_ID) ? 1U : 2U;
    return free_cnt >= min_free;
}
