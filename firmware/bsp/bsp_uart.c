#include "bsp_uart.h"
#include "usart.h"

#include <stddef.h>

bool BSP_Uart_WriteBlocking(const uint8_t *data, uint32_t len, uint32_t timeout_ms)
{
    if ((data == NULL) || (len == 0U) || (len > 0xFFFFU))
    {
        return false;
    }
    return (HAL_UART_Transmit(&huart3, (uint8_t *)(uintptr_t)data, (uint16_t)len, timeout_ms) == HAL_OK);
}
