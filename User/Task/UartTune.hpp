#ifndef UARTTUNE_HPP
#define UARTTUNE_HPP

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "../User/core/HAL/UART/uart_hal.hpp"
#include <cstdint>

typedef struct
{
    uint8_t enable;             // 调参通道在线标志/保留，默认1
    uint8_t last_error;         // 最近一次错误码：0正常，1未知命令，2参数数量错误，3未知字段，4数值解析错误，5接收队列溢出
    uint8_t queue_count;        // 当前等待解析的命令行数量
    uint8_t last_argc;          // 最近一次命令参数个数
    uint32_t rx_line_count;     // 已收到完整命令行数量
    uint32_t ok_count;          // 命令执行成功次数
    uint32_t error_count;       // 命令执行失败次数
    uint32_t drop_count;        // 命令队列满或行过长丢弃次数
    char last_cmd[64];          // 最近一次解析的命令
    char last_reply[128];       // 最近一次回复内容
} UartTuneState;

extern uint8_t UartTuneRx_buffer[128];
extern volatile UartTuneState uart7_tune_state;

void UartTuneInit(void);
void UartTunePeriodicUpdate(void);
void UartTuneUartRxCallback(const HAL::UART::Data &data);

#endif


