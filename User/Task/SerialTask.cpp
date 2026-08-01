#include "SerialTask.hpp"
#include "../User/core/BSP/Vision/XAxisVision.hpp"
#include "UartTune.hpp"

uint8_t DT7Rx_buffer[18];
BSP::IMU::HI12_float HI12;
uint8_t HI12RX_buffer[164];

static void RestartHI12Receive()
{
    auto &uart6 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart6);
    HAL::UART::Data uart6_rx_buffer{HI12RX_buffer, sizeof(HI12RX_buffer)};
    uart6.restart_receive_dma_idle(uart6_rx_buffer);
}

static void CheckHI12Receive()
{
    static uint32_t last_check_tick = 0;
    static uint32_t last_update_count = 0;

    uint32_t now = HAL_GetTick();
    if(now - last_check_tick < 100)
    {
        return;
    }
    last_check_tick = now;

    uint32_t current_update_count = HI12.data.update_count;
    if(current_update_count == last_update_count)
    {
        RestartHI12Receive();
    }
    else
    {
        last_update_count = current_update_count;
    }
}

void SerivalInit()
{
    auto &uart6 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart6);
    HAL::UART::Data uart6_rx_buffer{HI12RX_buffer, sizeof(HI12RX_buffer)};
    HI12.SetUart(uart6.get_handle());
    uart6.restart_receive_dma_idle(uart6_rx_buffer);
    uart6.register_rx_callback([](const HAL::UART::Data &data)
    {
        if(data.buffer != nullptr && data.size >= 82)
        {
            HI12.DataUpdate(data.buffer, data.size);
        }
    });

    VisionInit();
    UartTuneInit();
}

extern "C" {
void Serial(void const * argument)
{
    (void)argument;
    SerivalInit();

    for(;;)
    {
        CheckHI12Receive();
        VisionPeriodicUpdate();
        UartTunePeriodicUpdate();
        osDelay(2);
    }
}
}
// UART7调参实现放在这里包含，避免Keil未重新加载工程时漏编译UartTune.cpp。
#define UARTTUNE_IMPLEMENTATION_INCLUDED_BY_SERIALTASK
#include "UartTune.cpp"
