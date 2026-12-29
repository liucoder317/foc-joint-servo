#ifndef BSP_UART_H
#define BSP_UART_H

#include <stdint.h>
#include <stdbool.h>

/**
 * @brief  通过 USART3 阻塞发送指定长度字节流（仅允许在主循环安全封波态导出 CSV，严禁在 20 kHz ISR 调用）
 * @param  data        待发送数据缓冲区只读指针（NULL 返回 false）
 * @param  len         待发送字节数，单位：B（范围 1..65535）
 * @param  timeout_ms  阻塞发送超时上限，单位：ms
 * @return true 表示发送完成；false 表示参数非法或 HAL 发送超时/错误
 */
bool BSP_Uart_WriteBlocking(const uint8_t *data, uint32_t len, uint32_t timeout_ms);

#endif /* BSP_UART_H */
