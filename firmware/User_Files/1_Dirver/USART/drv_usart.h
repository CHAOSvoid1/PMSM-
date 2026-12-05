/**
 * @file drv_usart.h
 * @brief USART 驱动接口：单字节轮询接收、发送状态查询与 DMA 发送。
 * @details 仅保存 HAL 句柄，不绑定固定串口号，便于复用。
 */

#ifndef DRV_USART_H
#define DRV_USART_H

#include "mx_usart1.h"

/**
 * @brief USART 轻量化封装，用于上位机调试链路。
 */
class Class_USART
{
public:
    /** @brief 绑定 HAL UART 句柄（由 CubeMX 配置生成）。 */
    explicit Class_USART(hal_uart_handle_t *handle) : handle(handle) {}

    /** @brief 非阻塞接收一个字节；无数据时返回 false。 */
    bool Receive_Byte(uint8_t &byte) const;

    /** @brief 查询发送是否空闲，避免 DMA 发送冲突。 */
    bool Tx_Idle() const;

    /** @brief 启动 DMA 发送；返回 true 仅表示请求已提交。 */
    bool Transmit_DMA(const char *data, uint32_t size) const;

private:
    hal_uart_handle_t *handle;  ///< 绑定的 HAL UART 句柄
};

#endif
