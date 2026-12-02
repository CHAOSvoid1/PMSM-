/**
 * @file drv_usart.cpp
 * @brief 封装 HAL USART 操作。
 */

#include "drv_usart.h"

bool Class_USART::Receive_Byte(uint8_t &byte) const
{
    return HAL_UART_Receive(handle, &byte, 1U, 0U) == HAL_OK;
}

bool Class_USART::Tx_Idle() const
{
    return HAL_UART_GetTxState(handle) == HAL_UART_TX_STATE_IDLE;
}

bool Class_USART::Transmit_DMA(const char *data, uint32_t size) const
{
    return HAL_UART_Transmit_DMA(handle, data, size) == HAL_OK;
}
