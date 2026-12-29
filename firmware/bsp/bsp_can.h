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

/**
 * @brief  在上电封波态初始化 FDCAN1（500 kbps 经典 CAN、精准滤波与中断）并启动收发
 * @note   初始化失败时自动复位并关闭外设时钟、引脚与中断，由调用方锁存初始化故障。
 * @return true 表示 FDCAN1 启动成功并已使能接收中断；false 表示时钟源或配置失败
 */
bool BSP_Can_Init(void);

/**
 * @brief  屏蔽 CAN 中断并原子取走且清除已锁存的安全/错误事件（急停、安全封波、FIFO0 丢帧、Bus-Off）
 * @note   独立于普通接收队列，仅接纳合法的两字节广播安全帧；不屏蔽高优先级快环与 Break 中断。
 * @return 截至调用时刻锁存的全部安全事件快照
 */
BspCan_Events_t BSP_Can_TakeEvents(void);

/**
 * @brief  在退出接收监视的提交边界检查 FIFO0 丢帧，不消费事件或清硬件标志
 * @note   调用者必须屏蔽 CAN 中断，避免 ISR 正在清标志与发布事件之间。
 * @return true 表示已锁存丢帧或硬件 RF0L 仍待处理
 */
bool BSP_Can_RxLossPendingLocked(void);

/**
 * @brief  无副作用查询当前是否存在未消费安全事件、离线/急停电平或硬件待处理接收/中断标志
 * @note   供开波与故障复位原子提交前终检使用，屏蔽 CAN 中断期间硬件新到帧同样会拦截提交。
 * @return true 表示存在待处理安全风险或外设未就绪；false 表示通信安全面干净
 */
bool BSP_Can_HasPendingSafety(void);

/**
 * @brief  查询外部广播急停请求电平是否仍处于激活态（取走事件不代表急停解除）
 * @return true 表示外部急停仍在持续；false 表示未激活或已被安全封波解除
 */
bool BSP_Can_IsEstopActive(void);

/**
 * @brief  查询 FDCAN1 当前是否处于 Bus-Off 离线态或等待恢复重配态
 * @return true 表示当前离线；false 表示链路在线
 */
bool BSP_Can_IsBusOff(void);

/**
 * @brief  在 Bus-Off 离线后请求一次非阻塞链路恢复（取消挂起发送并清除 INIT 或软复位重配）
 * @note   严禁在函数内阻塞等待总线恢复在线；由上层按退避周期重复调用。
 */
void BSP_Can_RequestRecovery(void);

/**
 * @brief  读取截至调用时刻已分配的最新入站帧全局接收顺序戳（允许 32 位自然回绕）
 * @return 最新接收顺序戳，单位：帧序
 */
uint32_t BSP_Can_GetRxOrder(void);

/**
 * @brief  从无锁单生产者/单消费者环形队列弹出一条普通 CAN 数据帧（不含广播安全帧）
 * @param  out  输出接收帧结构体指针（空指针或队列空时不修改）
 * @return true 表示成功弹出一条数据帧；false 表示队列为空或指针非法
 */
bool BSP_Can_TryPopRx(BspCan_Frame_t *out);

/**
 * @brief  非阻塞提交一条 11 位标准经典 CAN 数据帧至硬件发送队列（仅主循环调用）
 * @note   成功时数据已拷贝进硬件邮箱；对 EMCY 故障帧（0x081），仅当同载荷硬件发送完成后返回 true，
 *         首次入队时返回 false 以令上层保留待发位直至确认发出。
 * @param  frame  待发送数据帧只读指针（须满足 id <= 0x7FF 且 dlc <= 8）
 * @return true 表示发送已提交（普通帧）或已确认发出（EMCY 帧）；false 表示忙、离线、参数非法或 EMCY 在途
 */
bool BSP_Can_TrySend(const BspCan_Frame_t *frame);

#endif /* BSP_CAN_H */
