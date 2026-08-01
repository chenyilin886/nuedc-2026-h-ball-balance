#pragma once

#include "../BoardKey/BoardKey.hpp"
#include "../../HAL/UART/uart_hal.hpp"
#include <cstdint>

typedef struct
{
    uint8_t enable;                 // 使能：1=开启模式1要求3逻辑
    uint8_t cmd_mode;               // 指令模式：0空闲，1回中心，2目标位置
    int16_t target_mm;              // 手动/备用目标，要求3自动流程默认不使用
    int16_t req3_first_target_mm;   // 要求3第一目标位置，默认+50mm
    int16_t req3_final_target_mm;   // 要求3最终目标位置，默认-50mm
    int16_t req3_arrive_band_mm;    // 到达/稳定判定范围，用于切换目标
    uint32_t req3_stable_ms;        // 最终目标范围内需要保持的稳定时间
    uint32_t req3_time_limit_ms;    // 要求3评分参考时间上限
    uint8_t stop_lost_threshold;    // 视觉连续丢失次数达到该值后停止使用视觉数据
    uint32_t rx_timeout_ms;         // 超过该时间未收到XPOS则判定视觉离线
    uint32_t cmd_refresh_ms;        // XCMD指令周期刷新间隔
    uint8_t send_now;               // 在Watch中置1可强制立即发送一次XCMD
} VisionMode1Req3Param;
typedef struct
{
    uint8_t enable;                 // 使能：1=开启模式3手动目标调节
    int16_t target_mm;              // 模式3当前目标位置，单位mm
    int16_t step_mm;                // 长按每次增减的目标步长，单位mm
    int16_t min_target_mm;          // 模式3目标下限，单位mm
    int16_t max_target_mm;          // 模式3目标上限，单位mm
    uint32_t repeat_ms;             // 长按连续调节间隔，单位ms
    int8_t dir;                     // 当前调节方向：1增加，-1减少；每次长按释放后反向
} VisionMode3TargetParam;

typedef struct
{
    uint8_t active;                 // 1：按键已启动且当前处于模式3
    uint8_t adjusting;              // 1：模式3正在长按调节目标
    int16_t target_mm;              // 模式3当前目标位置，单位mm
    int8_t dir;                     // 下一次长按调节方向：1增加，-1减少
} VisionMode3TargetState;

typedef struct
{
    uint8_t active;                 // 1：按键已启动且当前处于模式1
    uint8_t online;                 // 1：UART8近期收到视觉数据，视觉在线
    uint8_t control_valid;          // 1：视觉数据有效，可用于小球闭环控制
    uint8_t arrived;                // 1：当前位置误差进入到达判定范围
    uint8_t req3_step;              // 要求3步骤：0空闲，1去+目标，2去-目标，3完成
    uint8_t req3_done;              // 1：最终目标已稳定足够时间，要求3完成
    uint8_t req3_timeout;           // 1：运行时间超过req3_time_limit_ms
    uint8_t rx_mode;                // 视觉XPOS回传的当前模式
    uint8_t found;                  // 视觉是否找到小球
    uint8_t valid;                  // 视觉测量结果是否有效
    uint8_t lost;                   // 视觉回传的连续丢球次数
    int16_t x_px;                   // 小球像素坐标
    int16_t target_px;              // 视觉目标像素坐标
    int16_t err_px;                 // 像素误差，target_px - x_px
    int16_t x_mm;                   // 小球毫米坐标
    int16_t target_mm;              // 视觉回传的目标毫米坐标
    int16_t cmd_target_mm;          // MCU当前下发给视觉/控制器的目标毫米坐标
    int16_t err_mm;                 // 毫米误差，target_mm - x_mm
} VisionMode1Req3State;

extern uint8_t VisionRx_buffer[64];

extern volatile VisionMode1Req3Param vision_mode1_req3;
extern volatile VisionMode3TargetParam vision_mode3_target;
extern volatile VisionMode1Req3State vision_mode1_req3_state;
extern volatile VisionMode3TargetState vision_mode3_target_state;

extern volatile uint8_t vision_online;
extern volatile uint8_t vision_rx_mode;
extern volatile uint8_t vision_found;
extern volatile uint8_t vision_valid;
extern volatile uint8_t vision_lost;
extern volatile int16_t vision_x_px;
extern volatile int16_t vision_target_px;
extern volatile int16_t vision_err_px;
extern volatile int16_t vision_x_mm;
extern volatile int16_t vision_target_mm;
extern volatile int16_t vision_err_mm;
extern volatile uint16_t vision_score;
extern volatile uint16_t vision_rx_seq;
extern volatile uint16_t vision_tx_seq;
extern volatile uint32_t vision_last_rx_tick;
extern volatile uint32_t vision_last_tx_tick;
extern volatile uint32_t vision_rx_frame_count;
extern volatile uint32_t vision_tx_frame_count;
extern volatile uint32_t vision_cs_error_count;
extern volatile uint32_t vision_frame_error_count;
extern volatile uint32_t vision_timeout_count;

extern volatile uint8_t vision_cmd_mode;
extern volatile int16_t vision_cmd_target_mm;
extern volatile uint8_t vision_cmd_send_now;
extern volatile uint8_t vision_control_valid;

void VisionInit(void);
void VisionPeriodicUpdate(void);
void VisionUartRxCallback(const HAL::UART::Data &data);
