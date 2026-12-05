#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>
#include <stdbool.h>

/*仅在主循环封波/安全态阻塞发送文本，严禁在20khz中断内调用*/
bool BSP_Uart_WriteBlocking(const uint8_t *data, uint32_t len, uint32_t timeout_ms);

#endif /* BSP_UART_H */
