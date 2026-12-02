/**
 * @file drv_usart.h
 * @brief USART 单字节轮询和 DMA 发送接口。
 */

#ifndef DRV_USART_H
#define DRV_USART_H

#include "mx_usart1.h"

class Class_USART
{
public:
    explicit Class_USART(hal_uart_handle_t *handle) : handle(handle) {}

    bool Receive_Byte(uint8_t &byte) const;
    bool Tx_Idle() const;
    bool Transmit_DMA(const char *data, uint32_t size) const;

private:
    hal_uart_handle_t *handle;
};

#endif
