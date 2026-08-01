#include "XAxisVision.hpp"
#include "../../../Task/ControlTask.hpp"
#include <cstring>

namespace
{
constexpr uint8_t X_HEAD1 = 0xAAU;
constexpr uint8_t X_HEAD2 = 0x55U;
constexpr uint8_t X_TYPE_XPOS = 0x01U;
constexpr uint8_t X_TYPE_XCMD = 0x81U;
constexpr uint8_t XPOS_LEN = 0x14U;
constexpr uint8_t XCMD_LEN = 0x05U;
constexpr uint8_t XPOS_TOTAL_LEN = 25U;
constexpr uint8_t XCMD_TOTAL_LEN = 10U;
constexpr uint8_t RX_PARSE_BUFFER_SIZE = 128U;
constexpr uint8_t MODE_IDLE = 0U;
constexpr uint8_t MODE_CENTER = 1U;
constexpr uint8_t MODE_TARGET = 2U;
constexpr uint8_t REQ3_STEP_IDLE = 0U;
constexpr uint8_t REQ3_STEP_TO_PLUS = 1U;
constexpr uint8_t REQ3_STEP_TO_MINUS = 2U;
constexpr uint8_t REQ3_STEP_DONE = 3U;
constexpr uint32_t CONTROL_VALID_HOLD_MS = 120U;

uint8_t VisionTx_buffer[XCMD_TOTAL_LEN];
uint8_t parse_buffer[RX_PARSE_BUFFER_SIZE];
uint16_t parse_size = 0U;
uint8_t last_cmd_mode_sent = 0xFFU;
int16_t last_cmd_target_sent = 0x7FFF;
uint32_t req3_start_tick = 0U;
uint32_t req3_elapsed_ms = 0U;
uint32_t req3_finish_ms = 0U;
uint32_t req3_stable_start_tick = 0U;
uint32_t req3_stable_elapsed_ms = 0U;
uint32_t last_control_valid_tick = 0U;
uint8_t mode3_last_long_press = 0U;
uint32_t mode3_last_adjust_tick = 0U;

uint16_t read_u16_le(const uint8_t *p)
{
    return static_cast<uint16_t>(p[0]) | (static_cast<uint16_t>(p[1]) << 8);
}

int16_t read_i16_le(const uint8_t *p)
{
    return static_cast<int16_t>(read_u16_le(p));
}

void write_u16_le(uint8_t *p, uint16_t value)
{
    p[0] = static_cast<uint8_t>(value & 0xFFU);
    p[1] = static_cast<uint8_t>((value >> 8) & 0xFFU);
}

void write_i16_le(uint8_t *p, int16_t value)
{
    write_u16_le(p, static_cast<uint16_t>(value));
}

uint8_t calc_xor(const uint8_t *p, uint16_t len)
{
    uint8_t cs = 0U;
    for(uint16_t i = 0U; i < len; ++i)
    {
        cs ^= p[i];
    }
    return cs;
}

int16_t abs_i16(int16_t value)
{
    return (value < 0) ? static_cast<int16_t>(-value) : value;
}
int16_t clamp_i16(int16_t value, int16_t min_value, int16_t max_value)
{
    if(min_value > max_value)
    {
        const int16_t tmp = min_value;
        min_value = max_value;
        max_value = tmp;
    }
    if(value < min_value)
    {
        return min_value;
    }
    if(value > max_value)
    {
        return max_value;
    }
    return value;
}

uint8_t clamp_mode(uint8_t mode)
{
    return (mode > MODE_TARGET) ? MODE_TARGET : mode;
}

uint8_t get_desired_mode()
{
    if(board_key_run_enable == 0U)
    {
        return MODE_IDLE;
    }

    if(board_key_mode == 0U)
    {
        return MODE_CENTER;
    }

    if(board_key_mode == 1U)
    {
        if(vision_mode1_req3.enable == 0U)
        {
            return MODE_IDLE;
        }
        return clamp_mode(vision_mode1_req3.cmd_mode);
    }

    if(board_key_mode == 2U)
    {
        return (vision_mode3_target.enable != 0U) ? MODE_TARGET : MODE_IDLE;
    }

    return MODE_IDLE;
}
int16_t get_desired_target(uint8_t mode)
{
    if(mode != MODE_TARGET)
    {
        return 0;
    }

    if(board_key_mode == 2U)
    {
        return vision_mode3_target.target_mm;
    }

    return vision_mode1_req3_state.cmd_target_mm;
}
int16_t get_req3_arrive_band_mm()
{
    return (vision_mode1_req3.req3_arrive_band_mm <= 0) ? 5 : vision_mode1_req3.req3_arrive_band_mm;
}

uint32_t get_req3_stable_ms()
{
    return (vision_mode1_req3.req3_stable_ms == 0U) ? 300U : vision_mode1_req3.req3_stable_ms;
}

uint32_t get_req3_time_limit_ms()
{
    return (vision_mode1_req3.req3_time_limit_ms == 0U) ? 5000U : vision_mode1_req3.req3_time_limit_ms;
}

void set_req3_cmd_target(int16_t target_mm)
{
    if(vision_mode1_req3_state.cmd_target_mm != target_mm)
    {
        vision_mode1_req3.send_now = 1U;
    }
    vision_mode1_req3_state.cmd_target_mm = target_mm;
}
int16_t get_mode3_step_mm()
{
    const int16_t step = abs_i16(vision_mode3_target.step_mm);
    return (step <= 0) ? 5 : step;
}

uint32_t get_mode3_repeat_ms()
{
    return (vision_mode3_target.repeat_ms == 0U) ? 200U : vision_mode3_target.repeat_ms;
}

void normalize_mode3_target()
{
    vision_mode3_target.target_mm = clamp_i16(vision_mode3_target.target_mm,
                                               vision_mode3_target.min_target_mm,
                                               vision_mode3_target.max_target_mm);
    if(vision_mode3_target.dir == 0)
    {
        vision_mode3_target.dir = 1;
    }
    vision_mode3_target_state.target_mm = vision_mode3_target.target_mm;
    vision_mode3_target_state.dir = vision_mode3_target.dir;
}

void set_mode3_cmd_target(int16_t target_mm)
{
    const int16_t clamped_target = clamp_i16(target_mm,
                                            vision_mode3_target.min_target_mm,
                                            vision_mode3_target.max_target_mm);
    if(vision_mode3_target.target_mm != clamped_target || vision_mode1_req3_state.cmd_target_mm != clamped_target)
    {
        vision_mode1_req3.send_now = 1U;
    }
    vision_mode3_target.target_mm = clamped_target;
    vision_mode3_target_state.target_mm = clamped_target;
    vision_mode1_req3_state.cmd_target_mm = clamped_target;
}

void update_mode3_target(uint32_t now)
{
    normalize_mode3_target();

    const uint8_t selected = (board_key_mode == 2U && vision_mode3_target.enable != 0U) ? 1U : 0U;
    vision_mode3_target_state.active = (selected != 0U && board_key_run_enable != 0U) ? 1U : 0U;

    if(selected == 0U)
    {
        vision_mode3_target_state.adjusting = 0U;
        mode3_last_long_press = 0U;
        mode3_last_adjust_tick = 0U;
        return;
    }

    const uint8_t long_press = (board_key_long_press != 0U) ? 1U : 0U;
    vision_mode3_target_state.adjusting = long_press;

    if(long_press != 0U)
    {
        const uint32_t repeat_ms = get_mode3_repeat_ms();
        if(mode3_last_long_press == 0U || mode3_last_adjust_tick == 0U || now - mode3_last_adjust_tick >= repeat_ms)
        {
            const int16_t delta = static_cast<int16_t>(get_mode3_step_mm() * ((vision_mode3_target.dir >= 0) ? 1 : -1));
            set_mode3_cmd_target(static_cast<int16_t>(vision_mode3_target.target_mm + delta));
            mode3_last_adjust_tick = now;
        }
    }
    else
    {
        if(mode3_last_long_press != 0U)
        {
            vision_mode3_target.dir = static_cast<int8_t>((vision_mode3_target.dir >= 0) ? -1 : 1);
            vision_mode3_target_state.dir = vision_mode3_target.dir;
        }
        mode3_last_adjust_tick = 0U;
    }

    mode3_last_long_press = long_press;
    set_mode3_cmd_target(vision_mode3_target.target_mm);
}

uint8_t is_in_band_for_target(int16_t target_mm, uint8_t rx_ok)
{
    if(rx_ok == 0U)
    {
        return 0U;
    }

    if(vision_mode1_req3_state.target_mm == target_mm)
    {
        return (abs_i16(vision_mode1_req3_state.err_mm) <= get_req3_arrive_band_mm()) ? 1U : 0U;
    }

    const int16_t direct_err_mm = static_cast<int16_t>(target_mm - vision_mode1_req3_state.x_mm);
    return (abs_i16(direct_err_mm) <= get_req3_arrive_band_mm()) ? 1U : 0U;
}

void reset_req3_sequence()
{
    if(vision_mode1_req3_state.req3_step != REQ3_STEP_IDLE || vision_mode1_req3_state.cmd_target_mm != 0)
    {
        vision_mode1_req3.send_now = 1U;
    }

    vision_mode1_req3_state.req3_step = REQ3_STEP_IDLE;
    vision_mode1_req3_state.req3_done = 0U;
    vision_mode1_req3_state.req3_timeout = 0U;
    req3_start_tick = 0U;
    req3_elapsed_ms = 0U;
    req3_finish_ms = 0U;
    req3_stable_start_tick = 0U;
    req3_stable_elapsed_ms = 0U;
    vision_mode1_req3_state.cmd_target_mm = 0;
}

void update_req3_sequence(uint32_t now, uint8_t mode, uint8_t rx_ok)
{
    if(vision_mode1_req3_state.active == 0U || mode != MODE_TARGET)
    {
        reset_req3_sequence();
        return;
    }

    if(vision_mode1_req3_state.req3_step == REQ3_STEP_IDLE)
    {
        vision_mode1_req3_state.req3_step = REQ3_STEP_TO_PLUS;
        vision_mode1_req3_state.req3_done = 0U;
        vision_mode1_req3_state.req3_timeout = 0U;
        req3_start_tick = now;
        req3_elapsed_ms = 0U;
        req3_finish_ms = 0U;
        req3_stable_start_tick = 0U;
        req3_stable_elapsed_ms = 0U;
        set_req3_cmd_target(vision_mode1_req3.req3_first_target_mm);
    }

    req3_elapsed_ms = now - req3_start_tick;
    if(vision_mode1_req3_state.req3_done == 0U && req3_elapsed_ms > get_req3_time_limit_ms())
    {
        vision_mode1_req3_state.req3_timeout = 1U;
    }

    if(vision_mode1_req3_state.req3_step == REQ3_STEP_TO_PLUS)
    {
        set_req3_cmd_target(vision_mode1_req3.req3_first_target_mm);
        if(is_in_band_for_target(vision_mode1_req3.req3_first_target_mm, rx_ok) != 0U)
        {
            vision_mode1_req3_state.req3_step = REQ3_STEP_TO_MINUS;
            req3_stable_start_tick = 0U;
            req3_stable_elapsed_ms = 0U;
            set_req3_cmd_target(vision_mode1_req3.req3_final_target_mm);
        }
    }
    else if(vision_mode1_req3_state.req3_step == REQ3_STEP_TO_MINUS)
    {
        set_req3_cmd_target(vision_mode1_req3.req3_final_target_mm);
        if(is_in_band_for_target(vision_mode1_req3.req3_final_target_mm, rx_ok) != 0U)
        {
            if(req3_stable_start_tick == 0U)
            {
                req3_stable_start_tick = now;
            }
            req3_stable_elapsed_ms = now - req3_stable_start_tick;
            if(req3_stable_elapsed_ms >= get_req3_stable_ms())
            {
                vision_mode1_req3_state.req3_step = REQ3_STEP_DONE;
                vision_mode1_req3_state.req3_done = 1U;
                req3_finish_ms = req3_elapsed_ms;
            }
        }
        else
        {
            req3_stable_start_tick = 0U;
            req3_stable_elapsed_ms = 0U;
        }
    }
    else if(vision_mode1_req3_state.req3_step == REQ3_STEP_DONE)
    {
        vision_mode1_req3_state.req3_done = 1U;
        set_req3_cmd_target(vision_mode1_req3.req3_final_target_mm);
    }
}

uint32_t get_rx_timeout_ms()
{
    return (vision_mode1_req3.rx_timeout_ms == 0U) ? 200U : vision_mode1_req3.rx_timeout_ms;
}

uint32_t get_cmd_refresh_ms()
{
    return (vision_mode1_req3.cmd_refresh_ms == 0U) ? 1000U : vision_mode1_req3.cmd_refresh_ms;
}

uint8_t get_stop_lost_threshold()
{
    return (vision_mode1_req3.stop_lost_threshold == 0U) ? 6U : vision_mode1_req3.stop_lost_threshold;
}

uint8_t is_raw_rx_ok()
{
    return (vision_mode1_req3_state.online != 0U &&
            vision_mode1_req3_state.found != 0U &&
            vision_mode1_req3_state.valid != 0U &&
            vision_mode1_req3_state.lost < get_stop_lost_threshold()) ? 1U : 0U;
}

uint8_t is_control_rx_ok(uint32_t now)
{
    if(vision_mode1_req3_state.online == 0U)
    {
        return 0U;
    }

    if(is_raw_rx_ok() != 0U)
    {
        return 1U;
    }

    if(last_control_valid_tick == 0U)
    {
        return 0U;
    }

    return (now - last_control_valid_tick <= CONTROL_VALID_HOLD_MS) ? 1U : 0U;
}

void sync_legacy_debug_vars_from_state()
{
    vision_online = vision_mode1_req3_state.online;
    vision_rx_mode = vision_mode1_req3_state.rx_mode;
    vision_found = vision_mode1_req3_state.found;
    vision_valid = vision_mode1_req3_state.valid;
    vision_lost = vision_mode1_req3_state.lost;
    vision_x_px = vision_mode1_req3_state.x_px;
    vision_target_px = vision_mode1_req3_state.target_px;
    vision_err_px = vision_mode1_req3_state.err_px;
    vision_x_mm = vision_mode1_req3_state.x_mm;
    vision_target_mm = vision_mode1_req3_state.target_mm;
    vision_err_mm = vision_mode1_req3_state.err_mm;
    vision_cmd_mode = get_desired_mode();
    vision_cmd_target_mm = vision_mode1_req3_state.cmd_target_mm;
    vision_cmd_send_now = vision_mode1_req3.send_now;
    vision_control_valid = vision_mode1_req3_state.control_valid;
}

void apply_control_state(uint32_t now)
{
    const uint8_t mode = get_desired_mode();
    const uint8_t active_mode = (mode == MODE_CENTER || mode == MODE_TARGET) ? 1U : 0U;
    const uint8_t raw_rx_ok = is_raw_rx_ok();
    const uint8_t control_rx_ok = is_control_rx_ok(now);

    vision_mode1_req3_state.active = (board_key_run_enable != 0U && board_key_mode == 1U && vision_mode1_req3.enable != 0U) ? 1U : 0U;
    update_req3_sequence(now, mode, raw_rx_ok);
    update_mode3_target(now);
    vision_mode1_req3_state.control_valid = (active_mode != 0U && control_rx_ok != 0U) ? 1U : 0U;
    vision_mode1_req3_state.arrived = is_in_band_for_target(vision_mode1_req3_state.cmd_target_mm, raw_rx_ok);

    volatile BallControlParam &active_ball_param = GetActiveBallParam();
    ball_param_mode1.enable = 0U;
    ball_param_mode2.enable = 0U;
    ball_param_mode3.enable = 0U;
    active_ball_param.enable = (active_mode != 0U && control_rx_ok != 0U) ? 1U : 0U;
    active_ball_param.target_pos_mm = static_cast<float>(vision_mode1_req3_state.cmd_target_mm);

    if(vision_mode1_req3_state.online == 0U)
    {
        SetBallState(0.0f, now, 0U);
    }

    sync_legacy_debug_vars_from_state();
}
void parse_xpos(const uint8_t *frame)
{
    const uint32_t now = HAL_GetTick();

    vision_rx_seq = read_u16_le(&frame[4]);
    vision_mode1_req3_state.rx_mode = frame[6];
    vision_mode1_req3_state.found = frame[7];
    vision_mode1_req3_state.valid = frame[8];
    vision_mode1_req3_state.x_px = read_i16_le(&frame[9]);
    vision_mode1_req3_state.target_px = read_i16_le(&frame[11]);
    vision_mode1_req3_state.err_px = read_i16_le(&frame[13]);
    vision_mode1_req3_state.x_mm = read_i16_le(&frame[15]);
    vision_mode1_req3_state.target_mm = read_i16_le(&frame[17]);
    vision_mode1_req3_state.err_mm = read_i16_le(&frame[19]);
    vision_score = read_u16_le(&frame[21]);
    vision_mode1_req3_state.lost = frame[23];
    vision_last_rx_tick = now;
    vision_mode1_req3_state.online = 1U;
    ++vision_rx_frame_count;

    const uint8_t raw_valid_for_control = is_raw_rx_ok();
    if(raw_valid_for_control != 0U)
    {
        last_control_valid_tick = now;
        SetBallState(static_cast<float>(vision_mode1_req3_state.x_mm), now, 1U);
    }
    else if(last_control_valid_tick == 0U || now - last_control_valid_tick > CONTROL_VALID_HOLD_MS)
    {
        SetBallState(static_cast<float>(vision_mode1_req3_state.x_mm), now, 0U);
    }

    apply_control_state(now);
}

void consume_bytes(uint16_t count)
{
    if(count >= parse_size)
    {
        parse_size = 0U;
        return;
    }

    memmove(parse_buffer, parse_buffer + count, parse_size - count);
    parse_size = static_cast<uint16_t>(parse_size - count);
}

void parse_buffer_frames()
{
    while(parse_size >= 5U)
    {
        uint16_t head = 0U;
        while(head + 1U < parse_size && !(parse_buffer[head] == X_HEAD1 && parse_buffer[head + 1U] == X_HEAD2))
        {
            ++head;
        }

        if(head > 0U)
        {
            consume_bytes(head);
        }

        if(parse_size < 5U)
        {
            return;
        }

        if(parse_buffer[0] != X_HEAD1 || parse_buffer[1] != X_HEAD2)
        {
            consume_bytes(1U);
            continue;
        }

        const uint8_t type = parse_buffer[2];
        const uint8_t len = parse_buffer[3];
        const uint16_t total_len = static_cast<uint16_t>(2U + 1U + 1U + len + 1U);

        if(total_len > RX_PARSE_BUFFER_SIZE || len < 2U)
        {
            ++vision_frame_error_count;
            consume_bytes(1U);
            continue;
        }

        if(parse_size < total_len)
        {
            return;
        }

        const uint8_t cs = calc_xor(&parse_buffer[2], static_cast<uint16_t>(2U + len));
        if(cs != parse_buffer[total_len - 1U])
        {
            ++vision_cs_error_count;
            consume_bytes(1U);
            continue;
        }

        if(type == X_TYPE_XPOS && len == XPOS_LEN && total_len == XPOS_TOTAL_LEN)
        {
            parse_xpos(parse_buffer);
        }
        else
        {
            ++vision_frame_error_count;
        }

        consume_bytes(total_len);
    }
}

void send_xcmd(uint8_t mode, int16_t target_mm)
{
    VisionTx_buffer[0] = X_HEAD1;
    VisionTx_buffer[1] = X_HEAD2;
    VisionTx_buffer[2] = X_TYPE_XCMD;
    VisionTx_buffer[3] = XCMD_LEN;
    write_u16_le(&VisionTx_buffer[4], vision_tx_seq);
    VisionTx_buffer[6] = mode;
    write_i16_le(&VisionTx_buffer[7], target_mm);
    VisionTx_buffer[9] = calc_xor(&VisionTx_buffer[2], 7U);

    auto &uart8 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart8);
    HAL::UART::Data tx_data{VisionTx_buffer, XCMD_TOTAL_LEN};
    if(uart8.transmit_dma(tx_data))
    {
        ++vision_tx_seq;
        ++vision_tx_frame_count;
        vision_last_tx_tick = HAL_GetTick();
        last_cmd_mode_sent = mode;
        last_cmd_target_sent = target_mm;
        vision_mode1_req3.send_now = 0U;
        sync_legacy_debug_vars_from_state();
    }
}
} // namespace

uint8_t VisionRx_buffer[64];

volatile VisionMode1Req3Param vision_mode1_req3 = {
    1U,     // enable   
    2U,     // cmd_mode: TARGET
    0,      // target_mm, manual/fallback
    50,     // req3_first_target_mm
    -60,    // req3_final_target_mm
    7,      // req3_arrive_band_mm，目标到达/稳定误差带为±5mm
    300U,   // req3_stable_ms
    5000U,  // req3_time_limit_ms
    6U,     // stop_lost_threshold
    200U,   // rx_timeout_ms
    1000U,  // cmd_refresh_ms
    1U      // send_now
};

volatile VisionMode1Req3State vision_mode1_req3_state = {0};
volatile VisionMode3TargetParam vision_mode3_target = {
    1U,     // enable：模式3手动目标调节使能
    0,      // target_mm：模式3初始目标位置
    5,      // step_mm：长按每次目标增减5mm
    -100,    // min_target_mm：模式3目标下限
    100,     // max_target_mm：模式3目标上限
    800U,   // repeat_ms：长按每200ms调节一次
    1       // dir：首次长按先增加，松开后自动反向
};

volatile VisionMode3TargetState vision_mode3_target_state = {0};

volatile uint8_t vision_online = 0U;
volatile uint8_t vision_rx_mode = 0U;
volatile uint8_t vision_found = 0U;
volatile uint8_t vision_valid = 0U;
volatile uint8_t vision_lost = 0U;
volatile int16_t vision_x_px = 0;
volatile int16_t vision_target_px = 0;
volatile int16_t vision_err_px = 0;
volatile int16_t vision_x_mm = 0;
volatile int16_t vision_target_mm = 0;
volatile int16_t vision_err_mm = 0;
volatile uint16_t vision_score = 0U;
volatile uint16_t vision_rx_seq = 0U;
volatile uint16_t vision_tx_seq = 0U;
volatile uint32_t vision_last_rx_tick = 0U;
volatile uint32_t vision_last_tx_tick = 0U;
volatile uint32_t vision_rx_frame_count = 0U;
volatile uint32_t vision_tx_frame_count = 0U;
volatile uint32_t vision_cs_error_count = 0U;
volatile uint32_t vision_frame_error_count = 0U;
volatile uint32_t vision_timeout_count = 0U;

volatile uint8_t vision_cmd_mode = 0U;
volatile int16_t vision_cmd_target_mm = 0;
volatile uint8_t vision_cmd_send_now = 1U;
volatile uint8_t vision_control_valid = 0U;

void VisionInit(void)
{
    auto &uart8 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart8);
    HAL::UART::Data rx_data{VisionRx_buffer, sizeof(VisionRx_buffer)};
    uart8.restart_receive_dma_idle(rx_data);
    uart8.register_rx_callback(VisionUartRxCallback);
    vision_mode1_req3.send_now = 1U;
    sync_legacy_debug_vars_from_state();
}

void VisionPeriodicUpdate(void)
{
    const uint32_t now = HAL_GetTick();
    if(vision_last_rx_tick != 0U && now - vision_last_rx_tick > get_rx_timeout_ms())
    {
        if(vision_mode1_req3_state.online != 0U)
        {
            ++vision_timeout_count;
        }
        vision_mode1_req3_state.online = 0U;
        last_control_valid_tick = 0U;
    }

    apply_control_state(now);

    const uint8_t desired_mode = get_desired_mode();
    const int16_t desired_target = get_desired_target(desired_mode);
    const bool changed = (desired_mode != last_cmd_mode_sent || desired_target != last_cmd_target_sent);
    const bool refresh = (now - vision_last_tx_tick >= get_cmd_refresh_ms());

    if(changed || refresh || vision_mode1_req3.send_now != 0U)
    {
        send_xcmd(desired_mode, desired_target);
    }
}

void VisionUartRxCallback(const HAL::UART::Data &data)
{
    if(data.buffer == nullptr || data.size == 0U)
    {
        return;
    }

    uint16_t copy_size = data.size;
    if(copy_size > sizeof(VisionRx_buffer))
    {
        copy_size = sizeof(VisionRx_buffer);
    }

    if(copy_size > RX_PARSE_BUFFER_SIZE)
    {
        copy_size = RX_PARSE_BUFFER_SIZE;
    }

    if(static_cast<uint16_t>(parse_size + copy_size) > RX_PARSE_BUFFER_SIZE)
    {
        ++vision_frame_error_count;
        parse_size = 0U;
    }

    memcpy(parse_buffer + parse_size, data.buffer, copy_size);
    parse_size = static_cast<uint16_t>(parse_size + copy_size);
    parse_buffer_frames();
    sync_legacy_debug_vars_from_state();
}
