#ifndef BSP_CAN_TX_H
#define BSP_CAN_TX_H

#include <stdbool.h>
#include <stdint.h>

#define CAN_TX_SLOTS (3U)
#define CAN_TX_EMCY_ID (0x081U) /* 允许使用最后一个槽的从站故障帧 */

typedef struct
{
    uint16_t id; /* 标准帧标识符，0 也是合法 ID */
    bool busy;
} BspCanTx_Slot_t;

typedef struct
{
    BspCanTx_Slot_t slots[CAN_TX_SLOTS]; /* 下标与硬件发送缓冲区编号一致 */
} BspCanTx_t;

/* 由主循环独占，初始化和恢复时重建发送槽镜像。 */
void BspCanTx_Init(BspCanTx_t *tx);
/* 请求挂起或等待扫描时均保留占用。仅低 3 位有效。 */
void BspCanTx_SyncSlots(BspCanTx_t *tx, uint32_t txbrp, uint32_t txbar, uint32_t txbto, uint32_t txbcf);
/* 队满标志和写指针取自同一次硬件快照。 */
bool BspCanTx_CanEnqueue(const BspCanTx_t *tx, uint16_t id, bool queue_full, uint32_t put_index);
/* 仅在提交成功后登记实际单槽掩码。掩码非法或槽仍被占用时拒绝登记。 */
bool BspCanTx_RecordSubmit(BspCanTx_t *tx, uint32_t slot_mask, uint16_t id);

#endif /* BSP_CAN_TX_H */
