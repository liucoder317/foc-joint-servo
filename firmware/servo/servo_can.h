#ifndef SERVO_CAN_H
#define SERVO_CAN_H

#include "motion_can_proto.h"
#include <stdint.h>

/* 通信适配层独占的本机故障位，按内部故障上报并保留丢帧原因。 */
#define SERVO_FAULT_CAN_RF0L (1UL << 13)

/**
 * @brief  初始化 CAN 通信适配层状态并记录反馈发送起始时基（仅主循环上电调用）
 * @param  now_ms  当前系统毫秒时基，单位：ms
 */
void Servo_Can_Init(uint32_t now_ms);

/**
 * @brief  轮询并优先消费 CAN 安全事件（急停、安全禁能、FIFO0 丢帧与 Bus-Off 恢复）
 * @note   仅主循环调用；在普通帧出队仲裁前调用，确保安全事件优先作废积压控制帧。
 */
void Servo_Can_PollSafety(void);

/**
 * @brief  轮询 CAN 接收队列、异步上报 EMCY 故障并按 200 Hz 周期发送伺服反馈帧
 * @note   仅主循环调用；内部每轮最多处理一队列长度，避免持续入站饿死主循环慢环。
 * @param  now_ms  当前系统毫秒时基，单位：ms
 */
void Servo_Can_Poll(uint32_t now_ms);

/**
 * @brief  将本机伺服状态与标定/故障标志映射为共享 CAN 协议状态枚举
 * @return 当前协议状态（INIT / IDLE / HOMING / OP_ENABLED / QUICK_STOP / FAULT_LATCHED）
 */
MotionCan_State_t Servo_Can_GetState(void);

#endif /* SERVO_CAN_H */
