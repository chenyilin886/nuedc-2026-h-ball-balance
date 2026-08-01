#include "MotorTask.hpp"

/* 电机实例 --------------------------------------------------------------------------------------------*/
BSP::Motor::Dji::GM2006<1> Motor2006(0x200, {1}, 0x200);

/* CAN 接收 ---------------------------------------------------------------------------------------------*/
void MotorInit(void)
{
    static auto &can1 = HAL::CAN::get_can_bus_instance().get_device(HAL::CAN::CanDeviceId::HAL_Can1);

    can1.register_rx_callback([](const HAL::CAN::Frame &frame)
    {
        Motor2006.Parse(frame);
    });
}

static void motor_control_logic()
{
    Motor2006.setCAN(static_cast<int16_t>(chassis_output.out_gm2006), 1);
    Motor2006.sendCAN();
}

extern "C" {
void Motor(void const * argument)
{
    (void)argument;
    MotorInit();

    for (;;)
    {
        motor_control_logic();
        osDelay(1);
    }
}
}