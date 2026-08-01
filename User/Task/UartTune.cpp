#include "UartTune.hpp"
#include "ControlTask.hpp"
#include "../User/core/BSP/BoardKey/BoardKey.hpp"
#include "../User/core/BSP/Vision/XAxisVision.hpp"
#include "main.h"
#include <cstdlib>
#include <cstring>
#include <cstdio>

namespace
{
constexpr uint8_t RX_LINE_MAX = 96U;
constexpr uint8_t RX_QUEUE_DEPTH = 4U;
constexpr uint16_t TX_BUFFER_SIZE = 256U;
constexpr uint8_t MAX_ARGS = 12U;

enum TuneError : uint8_t
{
    TUNE_OK = 0U,
    TUNE_ERR_UNKNOWN_CMD = 1U,
    TUNE_ERR_BAD_ARGC = 2U,
    TUNE_ERR_UNKNOWN_FIELD = 3U,
    TUNE_ERR_PARSE_VALUE = 4U,
    TUNE_ERR_RX_OVERFLOW = 5U
};

enum class FieldType : uint8_t
{
    U8,
    I16,
    U32,
    Float
};

struct FieldInfo
{
    const char *name;
    FieldType type;
    volatile void *ptr;
};

char rx_build_line[RX_LINE_MAX];
uint8_t rx_build_len = 0U;
char rx_queue[RX_QUEUE_DEPTH][RX_LINE_MAX];
volatile uint8_t rx_queue_head = 0U;
volatile uint8_t rx_queue_tail = 0U;
volatile uint8_t rx_queue_count = 0U;
char tx_buffer[TX_BUFFER_SIZE];

FieldInfo fields[] = {
    {"board.run", FieldType::U8, &board_key_run_enable},
    {"board.mode", FieldType::U8, &board_key_mode},

    {"ball.enable", FieldType::U8, &ball_param.enable},
    {"ball.target", FieldType::Float, &ball_param.target_pos_mm},
    {"ball.kp", FieldType::Float, &ball_param.kp},
    {"ball.kd", FieldType::Float, &ball_param.kd},
    {"ball.theta_limit", FieldType::Float, &ball_param.theta_limit_deg},
    {"ball.vel_alpha", FieldType::Float, &ball_param.velocity_lpf_alpha},

    {"beam.enable", FieldType::U8, &beam_param.enable},
    {"beam.gyro_axis", FieldType::U8, &beam_param.gyro_axis},
    {"beam.theta_cmd", FieldType::Float, &beam_param.theta_cmd_deg},
    {"beam.bias", FieldType::Float, &beam_param.theta_bias_deg},
    {"beam.rate", FieldType::Float, &beam_param.theta_rate_limit_dps},
    {"beam.theta_limit", FieldType::Float, &beam_param.theta_cmd_limit_deg},
    {"beam.theta_sign", FieldType::Float, &beam_param.theta_sign},
    {"beam.gyro_sign", FieldType::Float, &beam_param.gyro_sign},
    {"beam.motor_dir", FieldType::Float, &beam_param.motor_dir},
    {"beam.angle_scale", FieldType::Float, &beam_param.angle_scale},
    {"beam.gyro_scale", FieldType::Float, &beam_param.gyro_scale},
    {"beam.angle.kp", FieldType::Float, &beam_param.angle.kp},
    {"beam.angle.ki", FieldType::Float, &beam_param.angle.ki},
    {"beam.angle.kd", FieldType::Float, &beam_param.angle.kd},
    {"beam.speed.kp", FieldType::Float, &beam_param.speed.kp},
    {"beam.speed.ki", FieldType::Float, &beam_param.speed.ki},
    {"beam.speed.kd", FieldType::Float, &beam_param.speed.kd},
    {"beam.rpm_limit", FieldType::Float, &beam_param.rpm_limit},
    {"beam.current_limit", FieldType::Float, &beam_param.current_limit},
    {"beam.acc_ff", FieldType::U8, &beam_param.acc_ff_enable},
    {"beam.acc_axis", FieldType::U8, &beam_param.acc_axis},
    {"beam.acc_remove_g", FieldType::U8, &beam_param.acc_remove_gravity},
    {"beam.acc_sign", FieldType::Float, &beam_param.acc_sign},
    {"beam.acc_zero_g", FieldType::Float, &beam_param.acc_zero_g},
    {"beam.acc_lpf", FieldType::Float, &beam_param.acc_lpf_alpha},
    {"beam.acc_ff_gain", FieldType::Float, &beam_param.acc_ff_gain},
    {"beam.acc_ff_limit", FieldType::Float, &beam_param.acc_ff_limit_deg},

    {"vision.enable", FieldType::U8, &vision_mode1_req3.enable},
    {"vision.cmd_mode", FieldType::U8, &vision_mode1_req3.cmd_mode},
    {"vision.target", FieldType::I16, &vision_mode1_req3.target_mm},
    {"vision.first", FieldType::I16, &vision_mode1_req3.req3_first_target_mm},
    {"vision.final", FieldType::I16, &vision_mode1_req3.req3_final_target_mm},
    {"vision.band", FieldType::I16, &vision_mode1_req3.req3_arrive_band_mm},
    {"vision.stable_ms", FieldType::U32, &vision_mode1_req3.req3_stable_ms},
    {"vision.limit_ms", FieldType::U32, &vision_mode1_req3.req3_time_limit_ms},
    {"vision.stop_lost", FieldType::U8, &vision_mode1_req3.stop_lost_threshold},
    {"vision.timeout_ms", FieldType::U32, &vision_mode1_req3.rx_timeout_ms},
    {"vision.refresh_ms", FieldType::U32, &vision_mode1_req3.cmd_refresh_ms},
    {"vision.send_now", FieldType::U8, &vision_mode1_req3.send_now},

    {"req3.start", FieldType::U8, &req3_open_loop.start},
    {"req3.first_theta", FieldType::Float, &req3_open_loop.first_theta_deg},
    {"req3.first_hold", FieldType::U32, &req3_open_loop.first_hold_ms},
    {"req3.second_theta", FieldType::Float, &req3_open_loop.second_theta_deg},
    {"req3.second_hold", FieldType::U32, &req3_open_loop.second_hold_ms},
    {"req3.final_theta", FieldType::Float, &req3_open_loop.final_theta_deg}
};

void copy_text_to_volatile(volatile char *dst, uint8_t dst_size, const char *src)
{
    uint8_t i = 0U;
    if(dst_size == 0U)
    {
        return;
    }

    while(i + 1U < dst_size && src[i] != '\0')
    {
        dst[i] = src[i];
        ++i;
    }
    dst[i] = '\0';
}

bool text_equal(const char *a, const char *b)
{
    return std::strcmp(a, b) == 0;
}

FieldInfo *find_field(const char *name)
{
    for(uint32_t i = 0U; i < sizeof(fields) / sizeof(fields[0]); ++i)
    {
        if(text_equal(fields[i].name, name))
        {
            return &fields[i];
        }
    }
    return nullptr;
}

bool parse_u32(const char *text, uint32_t &value)
{
    if(text == nullptr || text[0] == '\0')
    {
        return false;
    }

    char *end = nullptr;
    const unsigned long parsed = std::strtoul(text, &end, 0);
    if(end == text || *end != '\0')
    {
        return false;
    }

    value = static_cast<uint32_t>(parsed);
    return true;
}

bool parse_i32(const char *text, int32_t &value)
{
    if(text == nullptr || text[0] == '\0')
    {
        return false;
    }

    char *end = nullptr;
    const long parsed = std::strtol(text, &end, 0);
    if(end == text || *end != '\0')
    {
        return false;
    }

    value = static_cast<int32_t>(parsed);
    return true;
}

bool parse_float(const char *text, float &value)
{
    if(text == nullptr || text[0] == '\0')
    {
        return false;
    }

    char *end = nullptr;
    const float parsed = std::strtof(text, &end);
    if(end == text || *end != '\0')
    {
        return false;
    }

    value = parsed;
    return true;
}

bool write_field(FieldInfo &field, const char *value_text)
{
    switch(field.type)
    {
        case FieldType::U8:
        {
            uint32_t value = 0U;
            if(!parse_u32(value_text, value) || value > 255U)
            {
                return false;
            }
            *reinterpret_cast<volatile uint8_t *>(field.ptr) = static_cast<uint8_t>(value);
            return true;
        }
        case FieldType::I16:
        {
            int32_t value = 0;
            if(!parse_i32(value_text, value) || value < -32768 || value > 32767)
            {
                return false;
            }
            *reinterpret_cast<volatile int16_t *>(field.ptr) = static_cast<int16_t>(value);
            return true;
        }
        case FieldType::U32:
        {
            uint32_t value = 0U;
            if(!parse_u32(value_text, value))
            {
                return false;
            }
            *reinterpret_cast<volatile uint32_t *>(field.ptr) = value;
            return true;
        }
        case FieldType::Float:
        {
            float value = 0.0f;
            if(!parse_float(value_text, value))
            {
                return false;
            }
            *reinterpret_cast<volatile float *>(field.ptr) = value;
            return true;
        }
        default:
            return false;
    }
}

char *append_text(char *out, char *end, const char *text)
{
    while(out < end && *text != '\0')
    {
        *out++ = *text++;
    }
    return out;
}

char *append_uint(char *out, char *end, uint32_t value)
{
    if(out >= end)
    {
        return out;
    }
    const int written = std::snprintf(out, static_cast<size_t>(end - out), "%lu", static_cast<unsigned long>(value));
    if(written <= 0)
    {
        return out;
    }
    out += written;
    return out > end ? end : out;
}

char *append_int(char *out, char *end, int32_t value)
{
    if(out >= end)
    {
        return out;
    }
    const int written = std::snprintf(out, static_cast<size_t>(end - out), "%ld", static_cast<long>(value));
    if(written <= 0)
    {
        return out;
    }
    out += written;
    return out > end ? end : out;
}

char *append_float(char *out, char *end, float value)
{
    if(value != value)
    {
        return append_text(out, end, "nan");
    }

    if(value < 0.0f)
    {
        out = append_text(out, end, "-");
        value = -value;
    }

    uint32_t whole = static_cast<uint32_t>(value);
    uint32_t frac = static_cast<uint32_t>((value - static_cast<float>(whole)) * 1000000.0f + 0.5f);
    if(frac >= 1000000U)
    {
        frac -= 1000000U;
        ++whole;
    }

    out = append_uint(out, end, whole);
    out = append_text(out, end, ".");

    char frac_text[8];
    std::snprintf(frac_text, sizeof(frac_text), "%06lu", static_cast<unsigned long>(frac));
    return append_text(out, end, frac_text);
}

char *append_field_value(char *out, char *end, const FieldInfo &field)
{
    switch(field.type)
    {
        case FieldType::U8:
            return append_uint(out, end, *reinterpret_cast<volatile uint8_t *>(field.ptr));
        case FieldType::I16:
            return append_int(out, end, *reinterpret_cast<volatile int16_t *>(field.ptr));
        case FieldType::U32:
            return append_uint(out, end, *reinterpret_cast<volatile uint32_t *>(field.ptr));
        case FieldType::Float:
            return append_float(out, end, *reinterpret_cast<volatile float *>(field.ptr));
        default:
            return append_text(out, end, "?");
    }
}

void send_reply(const char *reply)
{
    copy_text_to_volatile(uart7_tune_state.last_reply, sizeof(uart7_tune_state.last_reply), reply);

    auto &uart7 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart7);
    HAL_UART_Transmit(uart7.get_handle(), reinterpret_cast<uint8_t *>(const_cast<char *>(reply)), static_cast<uint16_t>(std::strlen(reply)), 50U);
}

void set_error(TuneError error, const char *reply)
{
    uart7_tune_state.last_error = static_cast<uint8_t>(error);
    if(error == TUNE_OK)
    {
        ++uart7_tune_state.ok_count;
    }
    else
    {
        ++uart7_tune_state.error_count;
    }
    send_reply(reply);
}

uint8_t split_args(char *line, char *argv[], uint8_t max_args)
{
    uint8_t argc = 0U;
    bool in_token = false;

    for(char *p = line; *p != '\0'; ++p)
    {
        const bool space = (*p == ' ' || *p == '\t');
        if(space)
        {
            *p = '\0';
            in_token = false;
        }
        else if(!in_token)
        {
            if(argc < max_args)
            {
                argv[argc++] = p;
            }
            in_token = true;
        }
    }

    return argc;
}

void enqueue_current_line()
{
    if(rx_build_len == 0U)
    {
        return;
    }

    rx_build_line[rx_build_len] = '\0';
    if(rx_queue_count >= RX_QUEUE_DEPTH)
    {
        ++uart7_tune_state.drop_count;
        uart7_tune_state.last_error = TUNE_ERR_RX_OVERFLOW;
        rx_build_len = 0U;
        return;
    }

    std::memcpy(rx_queue[rx_queue_head], rx_build_line, rx_build_len + 1U);
    rx_queue_head = static_cast<uint8_t>((rx_queue_head + 1U) % RX_QUEUE_DEPTH);
    ++rx_queue_count;
    uart7_tune_state.queue_count = rx_queue_count;
    ++uart7_tune_state.rx_line_count;
    rx_build_len = 0U;
}

bool pop_line(char *line, uint8_t line_size)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();

    if(rx_queue_count == 0U)
    {
        if(primask == 0U)
        {
            __enable_irq();
        }
        return false;
    }

    std::strncpy(line, rx_queue[rx_queue_tail], line_size - 1U);
    line[line_size - 1U] = '\0';
    rx_queue_tail = static_cast<uint8_t>((rx_queue_tail + 1U) % RX_QUEUE_DEPTH);
    --rx_queue_count;
    uart7_tune_state.queue_count = rx_queue_count;

    if(primask == 0U)
    {
        __enable_irq();
    }
    return true;
}

bool set_field_by_name(const char *name, const char *value)
{
    FieldInfo *field = find_field(name);
    if(field == nullptr)
    {
        return false;
    }
    return write_field(*field, value);
}

void apply_preset_safe()
{
    set_field_by_name("ball.kp", "0.018");
    set_field_by_name("ball.kd", "0.020");
    set_field_by_name("ball.theta_limit", "2.60");
    set_field_by_name("ball.vel_alpha", "0.20");
    set_field_by_name("beam.rate", "190");
    set_field_by_name("beam.rpm_limit", "320");
}

void apply_preset_faster()
{
    set_field_by_name("ball.kp", "0.012");
    set_field_by_name("ball.kd", "0.0004");
    set_field_by_name("ball.theta_limit", "1.50");
    set_field_by_name("ball.vel_alpha", "0.18");
    set_field_by_name("beam.rate", "100");
    set_field_by_name("beam.rpm_limit", "180");
}

void apply_preset_strong()
{
    set_field_by_name("ball.kp", "0.015");
    set_field_by_name("ball.kd", "0.0006");
    set_field_by_name("ball.theta_limit", "1.80");
    set_field_by_name("ball.vel_alpha", "0.15");
    set_field_by_name("beam.rate", "120");
    set_field_by_name("beam.rpm_limit", "220");
}

void apply_preset_req3()
{
    set_field_by_name("vision.enable", "1");
    set_field_by_name("vision.cmd_mode", "2");
    set_field_by_name("vision.first", "50");
    set_field_by_name("vision.final", "-50");
    set_field_by_name("vision.band", "10");
    set_field_by_name("vision.stable_ms", "300");
    set_field_by_name("vision.limit_ms", "5000");
    set_field_by_name("vision.timeout_ms", "200");
    set_field_by_name("vision.refresh_ms", "200");
    set_field_by_name("vision.send_now", "1");
}

void apply_preset_center()
{
    board_key_run_enable = 1U;
    board_key_mode = 0U;
    vision_mode1_req3.send_now = 1U;
}

void reply_status()
{
    char *out = tx_buffer;
    char *end = tx_buffer + sizeof(tx_buffer) - 3U;
    out = append_text(out, end, "ok status run=");
    out = append_uint(out, end, board_key_run_enable);
    out = append_text(out, end, " mode=");
    out = append_uint(out, end, board_key_mode);
    out = append_text(out, end, " valid=");
    out = append_uint(out, end, vision_control_valid);
    out = append_text(out, end, " step=");
    out = append_uint(out, end, vision_mode1_req3_state.req3_step);
    out = append_text(out, end, " done=");
    out = append_uint(out, end, vision_mode1_req3_state.req3_done);
    out = append_text(out, end, " arr=");
    out = append_uint(out, end, vision_mode1_req3_state.arrived);
    out = append_text(out, end, " x=");
    out = append_int(out, end, vision_x_mm);
    out = append_text(out, end, " target=");
    out = append_float(out, end, ball_param.target_pos_mm);
    out = append_text(out, end, " vel=");
    out = append_float(out, end, ball_state.velocity_mm_s);
    out = append_text(out, end, " kp=");
    out = append_float(out, end, ball_param.kp);
    out = append_text(out, end, " kd=");
    out = append_float(out, end, ball_param.kd);
    out = append_text(out, end, " theta=");
    out = append_float(out, end, beam_ball_theta_cmd_deg);
    out = append_text(out, end, " total=");
    out = append_float(out, end, beam_theta_cmd_total);
    out = append_text(out, end, " rpm=");
    out = append_float(out, end, beam_motor_rpm_cmd);
    out = append_text(out, end, "\r\n");
    *out = '\0';
    set_error(TUNE_OK, tx_buffer);
}

void handle_command(char *line)
{
    char original[RX_LINE_MAX];
    std::strncpy(original, line, sizeof(original) - 1U);
    original[sizeof(original) - 1U] = '\0';
    copy_text_to_volatile(uart7_tune_state.last_cmd, sizeof(uart7_tune_state.last_cmd), original);

    char *argv[MAX_ARGS] = {nullptr};
    const uint8_t argc = split_args(line, argv, MAX_ARGS);
    uart7_tune_state.last_argc = argc;

    if(argc == 0U)
    {
        return;
    }

    if(text_equal(argv[0], "help") || text_equal(argv[0], "?"))
    {
        set_error(TUNE_OK, "ok cmds: set/get/status/preset/run/mode/help\r\n");
        return;
    }

    if(text_equal(argv[0], "status"))
    {
        reply_status();
        return;
    }

    if(text_equal(argv[0], "run"))
    {
        if(argc != 2U)
        {
            set_error(TUNE_ERR_BAD_ARGC, "err argc: run <0|1>\r\n");
            return;
        }
        uint32_t value = 0U;
        if(!parse_u32(argv[1], value) || value > 1U)
        {
            set_error(TUNE_ERR_PARSE_VALUE, "err value: run must be 0 or 1\r\n");
            return;
        }
        board_key_run_enable = static_cast<uint8_t>(value);
        vision_mode1_req3.send_now = 1U;
        set_error(TUNE_OK, "ok run\r\n");
        return;
    }

    if(text_equal(argv[0], "mode"))
    {
        if(argc != 2U)
        {
            set_error(TUNE_ERR_BAD_ARGC, "err argc: mode <0|1|2>\r\n");
            return;
        }
        uint32_t value = 0U;
        if(!parse_u32(argv[1], value) || value > 2U)
        {
            set_error(TUNE_ERR_PARSE_VALUE, "err value: mode must be 0, 1 or 2\r\n");
            return;
        }
        board_key_mode = static_cast<uint8_t>(value);
        if(board_key_mode == 1U)
        {
            vision_mode1_req3.cmd_mode = 2U;
        }
        vision_mode1_req3.send_now = 1U;
        set_error(TUNE_OK, "ok mode\r\n");
        return;
    }

    if(text_equal(argv[0], "preset"))
    {
        if(argc != 2U)
        {
            set_error(TUNE_ERR_BAD_ARGC, "err argc: preset <safe|faster|strong|req3|center>\r\n");
            return;
        }

        if(text_equal(argv[1], "safe"))
        {
            apply_preset_safe();
        }
        else if(text_equal(argv[1], "faster"))
        {
            apply_preset_faster();
        }
        else if(text_equal(argv[1], "strong"))
        {
            apply_preset_strong();
        }
        else if(text_equal(argv[1], "req3"))
        {
            apply_preset_req3();
        }
        else if(text_equal(argv[1], "center"))
        {
            apply_preset_center();
        }
        else
        {
            set_error(TUNE_ERR_PARSE_VALUE, "err preset\r\n");
            return;
        }

        set_error(TUNE_OK, "ok preset\r\n");
        return;
    }

    if(text_equal(argv[0], "get"))
    {
        if(argc != 2U)
        {
            set_error(TUNE_ERR_BAD_ARGC, "err argc: get <field>\r\n");
            return;
        }

        FieldInfo *field = find_field(argv[1]);
        if(field == nullptr)
        {
            set_error(TUNE_ERR_UNKNOWN_FIELD, "err field\r\n");
            return;
        }

        char *out = tx_buffer;
        char *end = tx_buffer + sizeof(tx_buffer) - 3U;
        out = append_text(out, end, "ok ");
        out = append_text(out, end, field->name);
        out = append_text(out, end, "=");
        out = append_field_value(out, end, *field);
        out = append_text(out, end, "\r\n");
        *out = '\0';
        set_error(TUNE_OK, tx_buffer);
        return;
    }

    if(text_equal(argv[0], "set"))
    {
        if(argc < 3U || ((argc - 1U) % 2U) != 0U)
        {
            set_error(TUNE_ERR_BAD_ARGC, "err argc: set <field> <value> ...\r\n");
            return;
        }

        uint8_t changed = 0U;
        for(uint8_t i = 1U; i + 1U < argc; i += 2U)
        {
            FieldInfo *field = find_field(argv[i]);
            if(field == nullptr)
            {
                set_error(TUNE_ERR_UNKNOWN_FIELD, "err field\r\n");
                return;
            }
            if(!write_field(*field, argv[i + 1U]))
            {
                set_error(TUNE_ERR_PARSE_VALUE, "err value\r\n");
                return;
            }
            ++changed;
        }
        vision_mode1_req3.send_now = 1U;

        char *out = tx_buffer;
        char *end = tx_buffer + sizeof(tx_buffer) - 3U;
        out = append_text(out, end, "ok set ");
        out = append_uint(out, end, changed);
        out = append_text(out, end, "\r\n");
        *out = '\0';
        set_error(TUNE_OK, tx_buffer);
        return;
    }

    set_error(TUNE_ERR_UNKNOWN_CMD, "err cmd\r\n");
}
} // namespace

uint8_t UartTuneRx_buffer[128];

volatile UartTuneState uart7_tune_state = {
    1U,     // enable
    0U,     // last_error
    0U,     // queue_count
    0U,     // last_argc
    0U,     // rx_line_count
    0U,     // ok_count
    0U,     // error_count
    0U,     // drop_count
    {0},    // last_cmd
    {0}     // last_reply
};

void UartTuneInit(void)
{
    auto &uart7 = HAL::UART::get_uart_bus_instance().get_device(HAL::UART::UartDeviceId::HAL_Uart7);
    HAL::UART::Data rx_data{UartTuneRx_buffer, sizeof(UartTuneRx_buffer)};
    uart7.restart_receive_dma_idle(rx_data);
    uart7.register_rx_callback(UartTuneUartRxCallback);
    send_reply("uart7 tune ready\r\n");
}

void UartTunePeriodicUpdate(void)
{
    char line[RX_LINE_MAX];
    while(pop_line(line, sizeof(line)))
    {
        handle_command(line);
    }
}

void UartTuneUartRxCallback(const HAL::UART::Data &data)
{
    if(data.buffer == nullptr || data.size == 0U)
    {
        return;
    }

    for(uint16_t i = 0U; i < data.size; ++i)
    {
        const char ch = static_cast<char>(data.buffer[i]);
        if(ch == '\r' || ch == '\n')
        {
            enqueue_current_line();
        }
        else if(ch == '\b' || ch == 0x7FU)
        {
            if(rx_build_len > 0U)
            {
                --rx_build_len;
            }
        }
        else if(ch >= 32 && ch <= 126)
        {
            if(rx_build_len + 1U < RX_LINE_MAX)
            {
                rx_build_line[rx_build_len++] = ch;
            }
            else
            {
                rx_build_len = 0U;
                ++uart7_tune_state.drop_count;
                uart7_tune_state.last_error = TUNE_ERR_RX_OVERFLOW;
            }
        }
    }
}


