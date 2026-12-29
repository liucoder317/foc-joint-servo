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

/**
 * @brief  清零软件侧硬件发送槽镜像（仅主循环在初始化或 Bus-Off 恢复时调用）
 * @param  tx  发送槽管理结构体指针（须非 NULL）
 */
void BspCanTx_Init(BspCanTx_t *tx);

/**
 * @brief  根据 FDCAN 发送状态寄存器快照同步 3 个硬件发送槽的占用与释放状态
 * @note   仅低 3 位有效；挂起或新增请求置位时保持占用，仅明确报告发送完成或取消完成时释放，
 *         四位全 0 的扫描延迟窗口保持原状不误释放。
 * @param  tx     发送槽管理结构体指针
 * @param  txbrp  硬件 TXBRP 发送请求挂起位掩码
 * @param  txbar  硬件 TXBAR 新增发送请求位掩码
 * @param  txbto  硬件 TXBTO 发送完成位掩码
 * @param  txbcf  硬件 TXBCF 取消完成位掩码
 */
void BspCanTx_SyncSlots(BspCanTx_t *tx, uint32_t txbrp, uint32_t txbar, uint32_t txbto, uint32_t txbcf);

/**
 * @brief  判断当前是否允许将指定 CAN ID 压入硬件发送队列（防同 ID 乱序并为 EMCY 预留末槽）
 * @note   queue_full 与 put_index 须取自同一次 TXFQS 硬件快照；EMCY(0x081) 需至少 1 空槽，其余帧至少 2 空槽。
 * @param  tx          发送槽管理结构体只读指针
 * @param  id          待发送标准帧 CAN ID（0..0x7FF）
 * @param  queue_full  硬件发送队列满标志（TXFQS.TFQF）
 * @param  put_index   硬件下一个写入槽编号（0..CAN_TX_SLOTS-1）
 * @return true 表示满足无同 ID 并发与预留槽门禁允许入队；false 表示拒绝入队
 */
bool BspCanTx_CanEnqueue(const BspCanTx_t *tx, uint16_t id, bool queue_full, uint32_t put_index);

/**
 * @brief  在硬件发送提交成功后登记实际占用的单槽位掩码与对应 CAN ID
 * @param  tx         发送槽管理结构体指针
 * @param  slot_mask  硬件返回的单比特槽位掩码（仅接受 1<<0 / 1<<1 / 1<<2）
 * @param  id         已提交的标准帧 CAN ID
 * @return true 表示登记成功；false 表示掩码非合法单槽或该槽已被占用
 */
bool BspCanTx_RecordSubmit(BspCanTx_t *tx, uint32_t slot_mask, uint16_t id);

#endif /* BSP_CAN_TX_H */
