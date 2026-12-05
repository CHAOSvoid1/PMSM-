/**
 * @file drv_usart.cpp
 * @brief USART 驱动实现：非阻塞轮询接收、发送状态查询和 DMA 发送。
 * @details 封装 HAL 库函数，供电机类的上位机调试链路使用。
 */

#include "drv_usart.h"

/**
 * @brief 轮询接收一个字节（超时为 0，不阻塞）。
 * @param[out] byte 接收到的字节
 * @return true 收到一个字节；false 当前无数据
 */
bool Class_USART::Receive_Byte(uint8_t &byte) const
{
    return HAL_UART_Receive(handle, &byte, 1U, 0U) == HAL_OK;
}

/**
 * @brief 查询发送器是否空闲。
 * @return true 可启动新的 DMA 发送；false 上一次发送尚未完成
 */
bool Class_USART::Tx_Idle() const
{
    return HAL_UART_GetTxState(handle) == HAL_UART_TX_STATE_IDLE;
}

/**
 * @brief 通过 DMA 异步发送一段数据。
 * @param data 数据首地址
 * @param size 字节数
 * @return true DMA 请求已提交；false 发送器忙或参数错误
 */
bool Class_USART::Transmit_DMA(const char *data, uint32_t size) const
{
    return HAL_UART_Transmit_DMA(handle, data, size) == HAL_OK;
}
