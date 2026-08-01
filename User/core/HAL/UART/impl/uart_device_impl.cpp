#include "uart_device_impl.hpp"

namespace HAL::UART
{

// UartDevice实现
namespace
{
    void clear_uart_rx_flags(UART_HandleTypeDef *handle)
    {
        if (handle == nullptr)
        {
            return;
        }

        __HAL_UART_CLEAR_OREFLAG(handle);
        __HAL_UART_CLEAR_FEFLAG(handle);
        __HAL_UART_CLEAR_NEFLAG(handle);
        __HAL_UART_CLEAR_IDLEFLAG(handle);
        handle->ErrorCode = HAL_UART_ERROR_NONE;
    }
}

UartDevice::UartDevice(UART_HandleTypeDef *handle)
    : handle_(handle), is_receiving_(false), is_dma_tx_ongoing_(false), is_dma_rx_ongoing_(false),
      is_idle_enabled_(false)
{
}

void UartDevice::init()
{
    // UART在HAL_UART_Init中已经完成了初始化
    // 如果需要其他初始化操作，可以在这里添加
}

void UartDevice::start()
{
    // 启用UART中断
    __HAL_UART_ENABLE_IT(handle_, UART_IT_RXNE);
}

bool UartDevice::transmit(const Data &data)
{
    if (data.buffer == nullptr || data.size == 0)
    {
        return false;
    }

    HAL_StatusTypeDef status = HAL_UART_Transmit_IT(handle_, data.buffer, data.size);
    return (status == HAL_OK);
}

bool UartDevice::receive(Data &data)
{
    if (data.buffer == nullptr || data.size == 0)
    {
        return false;
    }

    HAL_StatusTypeDef status = HAL_UART_Receive_IT(handle_, data.buffer, data.size);

    if (status == HAL_OK)
    {
        return true;
    }
    return false;
}

bool UartDevice::transmit_byte(uint8_t byte)
{
    HAL_StatusTypeDef status = HAL_UART_Transmit(handle_, &byte, 1, 100);
    return (status == HAL_OK);
}

bool UartDevice::receive_byte(uint8_t &byte)
{
    HAL_StatusTypeDef status = HAL_UART_Receive(handle_, &byte, 1, 100);
    return (status == HAL_OK);
}

bool UartDevice::transmit_dma(const Data &data)
{
    if (data.buffer == nullptr || data.size == 0)
    {
        return false;
    }

    HAL_StatusTypeDef status = HAL_UART_Transmit_DMA(handle_, data.buffer, data.size);
    if (status == HAL_OK)
    {
        return true;
    }
    return false;
}

bool UartDevice::receive_dma(Data &data)
{
    if (data.buffer == nullptr || data.size == 0)
    {
        return false;
    }

    HAL_StatusTypeDef status = HAL_UART_Receive_DMA(handle_, data.buffer, data.size);
    if (status == HAL_OK)
    {
        return true;
    }
    return false;
}

bool UartDevice::receive_dma_idle(Data &data)
{
    if (data.buffer == nullptr || data.size == 0)
    {
        return false;
    }

    clear_uart_rx_flags(handle_);
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_DMA(handle_, data.buffer, data.size);
    if (status == HAL_OK)
    {
        if (handle_->hdmarx != nullptr)
        {
            __HAL_DMA_DISABLE_IT(handle_->hdmarx, DMA_IT_HT);
        }
        return true;
    }
    return false;
}

bool UartDevice::restart_receive_dma_idle(Data &data)
{
    if (data.buffer == nullptr || data.size == 0)
    {
        return false;
    }

    HAL_UART_AbortReceive(handle_);
    clear_uart_rx_flags(handle_);
    return receive_dma_idle(data);
}

void UartDevice::register_rx_callback(RemoteDataCallback callback)
{
    if (callback)
    {
        rx_callbacks_.push_back(callback);
    }
}

void UartDevice::trigger_rx_callbacks(const Data &data)
{
    for (auto &callback : rx_callbacks_)
    {
        if (callback)
        {
            callback(data);
        }
    }
}

void UartDevice::clear_ore_error(Data &data)
{
    if (data.buffer == nullptr || data.size == 0)
    {
        return;
    }

    HAL_UART_DMAStop(handle_);
    handle_->RxState = HAL_UART_STATE_READY;
    handle_->ReceptionType = HAL_UART_RECEPTION_STANDARD;
    clear_uart_rx_flags(handle_);
    receive_dma_idle(data);
}

UART_HandleTypeDef *UartDevice::get_handle() const
{
    return handle_;
}

} // namespace HAL::UART

