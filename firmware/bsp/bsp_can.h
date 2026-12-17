#ifndef BSP_CAN_H
#define BSP_CAN_H

#include <stdbool.h>
#include <stdint.h>

#define BSP_CAN_RX_CAPACITY (16U) /* 普通接收队列容量，帧 */

/* 仅限经典 CAN 11 位标准数据帧。所有接收帧共享顺序戳，允许自然回绕。 */
typedef struct
{
    uint16_t id;           /* 标准帧标识符 */
    uint8_t dlc;           /* 有效载荷字节数，0..8 */
    uint8_t data[8];       /* 按总线顺序存放的原始字节 */
    uint32_t rx_order_seq; /* 接收顺序戳，发送时忽略 */
} BspCan_Frame_t;

typedef struct
{
    bool pending;          /* 本类事件尚未消费 */
    uint8_t src_node;      /* 触发源节点号 */
    uint32_t rx_order_seq; /* 本类最新安全帧的接收顺序戳 */
} BspCan_SafetyEvent_t;

typedef struct
{
    BspCan_SafetyEvent_t estop;        /* 广播急停，优先于安全封波 */
    BspCan_SafetyEvent_t safe_disable; /* 广播安全封波 */
    bool rf0l;                         /* 接收 FIFO0 硬件丢帧 */
    bool bus_off;                      /* 曾进入总线离线态，瞬态也锁存 */
} BspCan_Events_t;

/* 上电封波期间启动控制器。失败时保持收发和中断关闭，由调用者锁存初始化故障。 */
bool BSP_Can_Init(void);
/* 独立于普通队列，原子取走并清除已返回的事件。只接纳合法的两字节安全帧。 */
BspCan_Events_t BSP_Can_TakeEvents(void);
/* 无副作用，供开波和复位提交前终检，包含尚未消费的安全事件和当前离线、急停条件。 */
bool BSP_Can_HasPendingSafety(void);
bool BSP_Can_IsEstopActive(void); /* 外部急停条件仍在，读取事件不代表解除 */
bool BSP_Can_IsBusOff(void);      /* 当前离线电平 */
void BSP_Can_RequestRecovery(void); /* 仅请求一次恢复，禁止等待链路上线 */
uint32_t BSP_Can_GetRxOrder(void); /* 截至调用时已分配的最新顺序戳 */
bool BSP_Can_TryPopRx(BspCan_Frame_t *out); /* 仅出队普通帧，空队列立即返回 false */
bool BSP_Can_TrySend(const BspCan_Frame_t *frame); /* 成功时已复制，忙或离线立即返回 false */

#endif /* BSP_CAN_H */
