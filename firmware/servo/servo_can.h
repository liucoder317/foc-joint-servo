#ifndef SERVO_CAN_H
#define SERVO_CAN_H

#include "motion_can_proto.h"
#include <stdint.h>

/* 通信适配层独占的本机故障位，按内部故障上报并保留丢帧原因。 */
#define SERVO_FAULT_CAN_RF0L (1UL << 13)

/* 只在主循环调用。now_ms 为毫秒时基，接收仲裁前先处理安全事件。 */
void Servo_Can_Init(uint32_t now_ms);
void Servo_Can_PollSafety(void);
void Servo_Can_Poll(uint32_t now_ms);
MotionCan_State_t Servo_Can_GetState(void);

#endif /* SERVO_CAN_H */
