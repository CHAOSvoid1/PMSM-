/**
 * @file drv_can.cpp
 * @brief FDCAN 配置、收发和 HAL 中断回调实现。
 * @details 位时序按 HAL 寄存器结构直接填写；接收用软件环形队列解耦中断与主循环。
 */

#include "drv_can.h"

#include "mx_fdcan2.h"

Class_CAN CAN;  ///< 全局 CAN 驱动实例

/**
 * @brief 根据端口取得对应的 HAL 句柄。
 * @param port 端口号
 * @return HAL 句柄；端口非法时返回 NULL
 */
hal_fdcan_handle_t *Class_CAN::Get_Handle(bsp_canfd_port_t port)
{
    if (port == BSP_CANFD_PORT_1)
    {
        return mx_fdcan1_gethandle();
    }
    if (port == BSP_CANFD_PORT_2)
    {
        return mx_fdcan2_gethandle();
    }
    return NULL;
}

/**
 * @brief 将载荷字节数转换为 DLC 编码。
 * @param length 字节数：0~8，或 CAN FD 的 12/16/20/24/32/48/64
 * @param[out] dlc 输出的 DLC 编码
 * @return true 转换成功；false 长度非法
 */
bool Class_CAN::Length_To_DLC(uint32_t length, hal_fdcan_data_length_code_t *dlc)
{
    if (length <= 8U)
    {
        *dlc = (hal_fdcan_data_length_code_t)length;
        return true;
    }

    switch (length)
    {
        case 12U:
            *dlc = HAL_FDCAN_DATA_LEN_FDCAN_12_BYTE;
            break;
        case 16U:
            *dlc = HAL_FDCAN_DATA_LEN_FDCAN_16_BYTE;
            break;
        case 20U:
            *dlc = HAL_FDCAN_DATA_LEN_FDCAN_20_BYTE;
            break;
        case 24U:
            *dlc = HAL_FDCAN_DATA_LEN_FDCAN_24_BYTE;
            break;
        case 32U:
            *dlc = HAL_FDCAN_DATA_LEN_FDCAN_32_BYTE;
            break;
        case 48U:
            *dlc = HAL_FDCAN_DATA_LEN_FDCAN_48_BYTE;
            break;
        case 64U:
            *dlc = HAL_FDCAN_DATA_LEN_FDCAN_64_BYTE;
            break;
        default:
            return false;
    }
    return true;
}

/**
 * @brief 将 DLC 编码还原为实际字节数。
 * @param dlc DLC 编码
 * @return 对应的数据字节数
 */
uint32_t Class_CAN::DLC_To_Length(hal_fdcan_data_length_code_t dlc)
{
    static const uint8_t lengths[16] =
    {
        0U, 1U, 2U, 3U, 4U, 5U, 6U, 7U, 8U, 12U, 16U, 20U, 24U, 32U, 48U, 64U
    };

    return lengths[(uint32_t)dlc & 0x0FU];
}

/**
 * @brief 从硬件 RX FIFO0 读取一条消息并解析帧头。
 * @param handle HAL 句柄
 * @param[out] message 解析结果（ID、长度、FD 标志、BRS、载荷）
 * @return true 读取成功；false FIFO 为空
 */
bool Class_CAN::Read_Hardware_FIFO(hal_fdcan_handle_t *handle, bsp_canfd_message_t *message)
{
    hal_fdcan_rx_header_t rx_header;

    if (HAL_FDCAN_GetReceivedMessage(handle, HAL_FDCAN_RX_FIFO_0, &rx_header, message->data) != HAL_OK)
    {
        return false;
    }

    message->identifier = rx_header.b.identifier;
    message->length = DLC_To_Length(rx_header.b.data_length);
    message->fd_frame = rx_header.b.frame_format == HAL_FDCAN_HEADER_FRAME_FORMAT_FD_CAN;
    message->bit_rate_switch = rx_header.b.bit_rate_switch == HAL_FDCAN_BIT_RATE_SWITCH_ON;
    return true;
}

/* 收到消息时，中断会把消息从芯片接收区搬到程序缓存；缓存满了就记一次丢失，要及时 receive 取走。 */
void Class_CAN::Queue_From_ISR(bsp_canfd_port_t port, hal_fdcan_handle_t *handle)
{
    Struct_RX_Queue *queue = &rx_queues[(uint32_t)port];
    bsp_canfd_message_t message;
    uint32_t fill_level;
    uint32_t next_index;

    HAL_FDCAN_GetRxFifoFillLevel(handle, HAL_FDCAN_RX_FIFO_0, &fill_level);
    while (fill_level > 0U)
    {
        if (!Read_Hardware_FIFO(handle, &message))
        {
            break;
        }

        next_index = (queue->write_index + 1U) % RX_QUEUE_CAPACITY;
        if (next_index == queue->read_index)
        {
            queue->dropped_count++;
        }
        else
        {
            queue->messages[queue->write_index] = message;
            queue->write_index = next_index;
        }

        HAL_FDCAN_GetRxFifoFillLevel(handle, HAL_FDCAN_RX_FIFO_0, &fill_level);
    }
}

/**
 * @brief 配置端口的位时序、帧格式与工作模式，并清空接收队列。
 * @param port 端口号
 * @param preset 速率预设
 * @param mode 正常或内部回环
 * @return true 配置成功；false 端口忙或参数非法
 * @note 经典 1M 关闭 Tx 延迟补偿；FD 预设开启补偿并设置相应偏移。
 */
bool Class_CAN::Configure(bsp_canfd_port_t port, bsp_canfd_preset_t preset, bsp_canfd_mode_t mode)
{
    hal_fdcan_handle_t *handle = Get_Handle(port);
    hal_fdcan_nominal_bit_timing_t nominal_timing;
    hal_fdcan_data_bit_timing_t data_timing;
    hal_fdcan_tx_delay_comp_config_t tx_delay;
    hal_fdcan_mode_t hal_mode;

    if ((handle == NULL) || (HAL_FDCAN_GetState(handle) != HAL_FDCAN_STATE_IDLE) ||
        (preset > BSP_CANFD_PRESET_FD_8Mbps) || (mode > BSP_CANFD_MODE_INTERNAL_LOOPBACK))
    {
        return false;
    }

    nominal_timing.nominal_prescaler = 1U;
    nominal_timing.nominal_time_seg1 = 139U;
    nominal_timing.nominal_time_seg2 = 20U;
    nominal_timing.nominal_jump_width = 20U;

    if (preset == BSP_CANFD_PRESET_FD_8Mbps)
    {
        data_timing.data_prescaler = 1U;
        data_timing.data_time_seg1 = 15U;
        data_timing.data_time_seg2 = 4U;
        data_timing.data_jump_width = 4U;
        tx_delay.tx_delay_comp_offset = 16U;
    }
    else
    {
        data_timing.data_prescaler = 1U;
        data_timing.data_time_seg1 = 27U;
        data_timing.data_time_seg2 = 4U;
        data_timing.data_jump_width = 4U;
        tx_delay.tx_delay_comp_offset = 28U;
    }
    tx_delay.tx_delay_comp_win_length = 0U;

    hal_mode = (mode == BSP_CANFD_MODE_INTERNAL_LOOPBACK) ?
               HAL_FDCAN_MODE_INTERNAL_LOOPBACK : HAL_FDCAN_MODE_NORMAL;

    if ((HAL_FDCAN_SetNominalBitTiming(handle, &nominal_timing) != HAL_OK) ||
        (HAL_FDCAN_SetDataBitTiming(handle, &data_timing) != HAL_OK) ||
        (HAL_FDCAN_SetMode(handle, hal_mode) != HAL_OK))
    {
        return false;
    }

    if (preset == BSP_CANFD_PRESET_CLASSIC_1Mbps)
    {
        if ((HAL_FDCAN_SetFrameFormat(handle, HAL_FDCAN_FRAME_FORMAT_CLASSIC_CAN) != HAL_OK) ||
            (HAL_FDCAN_DisableTxDelayCompensation(handle) != HAL_OK))
        {
            return false;
        }
    }
    else if ((HAL_FDCAN_SetFrameFormat(handle, HAL_FDCAN_FRAME_FORMAT_FD_BRS) != HAL_OK) ||
             (HAL_FDCAN_SetConfigTxDelayCompensation(handle, &tx_delay) != HAL_OK) ||
             (HAL_FDCAN_EnableTxDelayCompensation(handle) != HAL_OK))
    {
        return false;
    }

    rx_queues[(uint32_t)port].write_index = 0U;
    rx_queues[(uint32_t)port].read_index = 0U;
    rx_queues[(uint32_t)port].dropped_count = 0U;
    configured_preset[(uint32_t)port] = preset;
    port_configured[(uint32_t)port] = true;
    return true;
}

/**
 * @brief 启动指定端口的 CAN 通信。
 * @return true 启动成功；false 端口未配置或句柄无效
 */
bool Class_CAN::Start(bsp_canfd_port_t port)
{
    hal_fdcan_handle_t *handle = Get_Handle(port);

    return (handle != NULL) && port_configured[(uint32_t)port] &&
           (HAL_FDCAN_Start(handle) == HAL_OK);
}

/**
 * @brief 停止指定端口；已处于空闲状态时视为成功。
 */
bool Class_CAN::Stop(bsp_canfd_port_t port)
{
    hal_fdcan_handle_t *handle = Get_Handle(port);

    if (handle == NULL)
    {
        return false;
    }
    if (HAL_FDCAN_GetState(handle) == HAL_FDCAN_STATE_IDLE)
    {
        return true;
    }
    return HAL_FDCAN_Stop(handle) == HAL_OK;
}

/**
 * @brief 通过 FIFO 队列发送一帧消息。
 * @param port 端口号
 * @param message 待发送消息；标准 ID 需 ≤0x7FF，长度需符合当前预设
 * @return true 芯片已接受发送请求；false 参数非法或发送失败
 * @note 返回 true 不代表对端已收到。
 */
bool Class_CAN::Transmit(bsp_canfd_port_t port, const bsp_canfd_message_t *message)
{
    hal_fdcan_handle_t *handle = Get_Handle(port);
    hal_fdcan_tx_header_t tx_header;
    hal_fdcan_data_length_code_t data_length;

    if ((handle == NULL) || (message == NULL) || (message->identifier > 0x7FFU) ||
        !port_configured[(uint32_t)port] ||
        ((configured_preset[(uint32_t)port] == BSP_CANFD_PRESET_CLASSIC_1Mbps) &&
         (message->length > 8U)) ||
        !Length_To_DLC(message->length, &data_length))
    {
        return false;
    }

    tx_header.d64 = 0U;
    tx_header.b.identifier = message->identifier;
    tx_header.b.identifier_type = HAL_FDCAN_ID_STANDARD;
    tx_header.b.frame_type = HAL_FDCAN_FRAME_DATA;
    tx_header.b.error_state_indicator = HAL_FDCAN_ERROR_STATE_IND_ACTIVE;
    tx_header.b.data_length = data_length;
    tx_header.b.bit_rate_switch = message->bit_rate_switch ?
                                  HAL_FDCAN_BIT_RATE_SWITCH_ON : HAL_FDCAN_BIT_RATE_SWITCH_OFF;
    tx_header.b.frame_format = message->fd_frame ?
                               HAL_FDCAN_HEADER_FRAME_FORMAT_FD_CAN : HAL_FDCAN_HEADER_FRAME_FORMAT_CAN;
    tx_header.b.event_fifo_control = HAL_FDCAN_TX_EVENTS_FIFO_DISCARD;

    return HAL_FDCAN_ReqTransmitMsgFromFIFOQ(handle, &tx_header, message->data) == HAL_OK;
}

/* 每次取出一条已收到的消息；没有消息或参数无效时返回 false，主循环可稍后再读。 */
bool Class_CAN::Receive(bsp_canfd_port_t port, bsp_canfd_message_t *message)
{
    Struct_RX_Queue *queue;

    if ((port >= PORT_COUNT) || (message == NULL))
    {
        return false;
    }

    queue = &rx_queues[(uint32_t)port];
    if (queue->read_index == queue->write_index)
    {
        return false;
    }

    *message = queue->messages[queue->read_index];
    queue->read_index = (queue->read_index + 1U) % RX_QUEUE_CAPACITY;
    return true;
}

/**
 * @brief 查询接收队列中待读取的消息条数。
 */
uint32_t Class_CAN::Rx_Pending(bsp_canfd_port_t port)
{
    Struct_RX_Queue *queue;

    if (port >= PORT_COUNT)
    {
        return 0U;
    }

    queue = &rx_queues[(uint32_t)port];
    return (queue->write_index + RX_QUEUE_CAPACITY - queue->read_index) %
           RX_QUEUE_CAPACITY;
}

/**
 * @brief 读取芯片错误计数与软件丢包计数。
 * @param[out] counters 统计结果
 * @return true 读取成功；false 句柄或参数无效
 */
bool Class_CAN::Get_Error_Counters(bsp_canfd_port_t port, bsp_canfd_error_counters_t *counters)
{
    hal_fdcan_handle_t *handle = Get_Handle(port);
    hal_fdcan_error_counters_t hal_counters;

    if ((handle == NULL) || (counters == NULL) ||
        (HAL_FDCAN_GetErrorCounters(handle, &hal_counters) != HAL_OK))
    {
        return false;
    }

    counters->tx_error_count = hal_counters.tx_error_cnt;
    counters->rx_error_count = hal_counters.rx_error_cnt;
    counters->rx_dropped_count = rx_queues[(uint32_t)port].dropped_count;
    return true;
}

/**
 * @brief HAL 接收中断回调：根据句柄判断端口并把 FIFO 消息搬入软件队列。
 */
void Class_CAN::Rx_FIFO0_Callback(hal_fdcan_handle_t *handle, uint32_t interrupts)
{
    if ((interrupts & HAL_FDCAN_IT_RX_FIFO_0_NEW_MSG) == 0U)
    {
        return;
    }

    if (handle == mx_fdcan1_gethandle())
    {
        Queue_From_ISR(BSP_CANFD_PORT_1, handle);
    }
    else if (handle == mx_fdcan2_gethandle())
    {
        Queue_From_ISR(BSP_CANFD_PORT_2, handle);
    }
}

/** @brief HAL 库 C 语言回调入口，转发给全局驱动实例。 */
extern "C" void HAL_FDCAN_RxFifo0Callback(hal_fdcan_handle_t *handle, uint32_t interrupts)
{
    CAN.Rx_FIFO0_Callback(handle, interrupts);
}
