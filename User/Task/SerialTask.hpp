#ifndef SerialTask_h
#define SerialTask_h

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "../User/core/HAL/UART/uart_hal.hpp"
#include "../User/core/BSP/IMU/HI12_imu.hpp"

extern BSP::IMU::HI12_float HI12;
extern uint8_t HI12RX_buffer[164];
extern uint8_t DT7Rx_buffer[18];

#endif