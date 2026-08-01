#include "MotorTask.hpp"
#include "CommunicationTask.hpp"
#include "SerialTask.hpp"
#include "../User/core/BSP/Vision/XAxisVision.hpp"
#include "UartTune.hpp"

extern "C" void HAL_CAN_RxFifo0MsgPendingCallback(CAN_HandleTypeDef *hcan)
{
    HAL::CAN::Frame rx_frame;
    auto &can1 = HAL::CAN::get_can_bus_instance().get_device(HAL::CAN::CanDeviceId::HAL_Can1);

    if(hcan == can1.get_handle())
    {
        can1.receive(rx_frame);
    }
}

extern "C"
{
    void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
    {
        if(huart->Instance == USART1)
        {
            HAL::UART::Data uart1_rx_buffer{DT7Rx_buffer, sizeof(DT7Rx_buffer)};
            auto &uart1 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart1);

            if(huart == uart1.get_handle())
            {
                uart1.receive_dma_idle(uart1_rx_buffer);
                uart1.trigger_rx_callbacks(uart1_rx_buffer);
            }
        }
        else if(huart->Instance == USART6)
        {
            auto &uart6 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart6);

            if(huart == uart6.get_handle())
            {
                uint16_t rx_size = Size;
                if(rx_size > sizeof(HI12RX_buffer))
                {
                    rx_size = sizeof(HI12RX_buffer);
                }

                HAL::UART::Data uart6_rx_data{HI12RX_buffer, rx_size};
                uart6.trigger_rx_callbacks(uart6_rx_data);

                HAL::UART::Data uart6_rx_buffer{HI12RX_buffer, sizeof(HI12RX_buffer)};
                uart6.receive_dma_idle(uart6_rx_buffer);
            }
        }
        else if(huart->Instance == UART7)
        {
            auto &uart7 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart7);

            if(huart == uart7.get_handle())
            {
                uint16_t rx_size = Size;
                if(rx_size > sizeof(UartTuneRx_buffer))
                {
                    rx_size = sizeof(UartTuneRx_buffer);
                }

                HAL::UART::Data uart7_rx_data{UartTuneRx_buffer, rx_size};
                uart7.trigger_rx_callbacks(uart7_rx_data);

                HAL::UART::Data uart7_rx_buffer{UartTuneRx_buffer, sizeof(UartTuneRx_buffer)};
                uart7.receive_dma_idle(uart7_rx_buffer);
            }
        }
        else if(huart->Instance == UART8)
        {
            auto &uart8 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart8);

            if(huart == uart8.get_handle())
            {
                uint16_t rx_size = Size;
                if(rx_size > sizeof(VisionRx_buffer))
                {
                    rx_size = sizeof(VisionRx_buffer);
                }

                HAL::UART::Data uart8_rx_data{VisionRx_buffer, rx_size};
                uart8.trigger_rx_callbacks(uart8_rx_data);

                HAL::UART::Data uart8_rx_buffer{VisionRx_buffer, sizeof(VisionRx_buffer)};
                uart8.receive_dma_idle(uart8_rx_buffer);
            }
        }
    }

    void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
    {
        if(huart->Instance == USART6)
        {
            HAL::UART::Data uart6_rx_buffer{HI12RX_buffer, sizeof(HI12RX_buffer)};
            auto &uart6 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart6);
            uart6.clear_ore_error(uart6_rx_buffer);
        }
        else if(huart->Instance == UART7)
        {
            HAL::UART::Data uart7_rx_buffer{UartTuneRx_buffer, sizeof(UartTuneRx_buffer)};
            auto &uart7 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart7);
            uart7.clear_ore_error(uart7_rx_buffer);
        }
        else if(huart->Instance == UART8)
        {
            HAL::UART::Data uart8_rx_buffer{VisionRx_buffer, sizeof(VisionRx_buffer)};
            auto &uart8 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart8);
            uart8.clear_ore_error(uart8_rx_buffer);
        }
    }
}
