#include "ControlTask.hpp"
#include "../User/core/BSP/IMU/HI12_imu.hpp"
#include "../User/core/BSP/BoardKey/BoardKey.hpp"
#include <cmath>

extern BSP::IMU::HI12_float HI12;

namespace
{
constexpr float CONTROL_PERIOD_S = 0.002f;
constexpr uint32_t CONTROL_PERIOD_MS = 2U;
constexpr float USER_THETA_CMD_LIMIT_DEG = 5.0f;
constexpr float DEG_TO_RAD = 0.017453292519943295f;
constexpr float RAD_TO_DEG = 57.29577951308232f;
}

ALG::PID::PID beam_speed_pid(40.0f, 0.0f, 0.0f, 2500.0f, 0.0f, 0.0f);

ControlTask chassis_target{0};
Output_chassis chassis_output{0};

volatile BeamControlParam beam_param = {
    1,      // 使能摆杆角度控制
    0,      // 陀螺仪轴选择
    0.0f,   // 手动摆杆目标角，单位deg
    0.2f,   // 摆杆水平零位补偿，单位deg
    190.0f, // 目标角变化速率限制，单位deg/s；<=0表示不限制
    5.0f,   // 目标角幅值限制，单位deg；<=0表示使用默认限幅
    1.0f,   // 摆杆角度反馈方向
    1.0f,   // 陀螺仪角速度反馈方向
    -1.0f,  // 电机输出方向
    10.0f,  // 角度误差缩放系数
    1.0f,   // 角速度反馈缩放系数
    {3.3f, 0.002f, 0.3f}, // 摆杆角度环PID：kp、ki、kd
    {40.0f, 0.0f, 0.0f},  // 电机速度环PID：kp、ki、kd
    320.0f, // 电机目标转速限幅，单位rpm
    2500.0f, // 电机电流指令限幅
    1,      // 加速度前馈使能
    1,      // 加速度前馈使用的加速度轴
    1,      // 是否扣除重力分量
    1.0f,   // 加速度方向
    -0.002f, // 静止水平时的加速度零偏
    0.2f,   // 加速度低通滤波系数，范围0~1
    0.35f,  // 加速度前馈增益
    1.0f    // 加速度前馈角度限幅，单位deg
};

volatile BallControlParam ball_param_mode1 = {
    0,      // 模式1小球位置外环使能，视觉有效且运行时由视觉任务置1
    0.0f,   // 模式1小球目标位置，单位mm
    0.0213f, // 模式1小球位置比例系数，单位deg/mm
    0.0223f, // 模式1小球速度阻尼系数，单位deg/(mm/s)
    2.60f,  // 模式1小球外环输出摆杆角限幅，单位deg
    0.3f,   // 模式1小球速度低通滤波系数，范围0~1
    2.0f,   // 模式1细微误差最大放大倍数；<=1关闭误差放大
    20.0f,  // 模式1细微误差放大作用范围，单位mm；误差越接近0放大越强
    2.0f,   // 模式1最小摆角补偿误差死区，单位mm；误差小于该值不补偿
    10.0f,  // 模式1最小摆角补偿速度死区，单位mm/s；速度大于该值不补偿
    0.12f   // 模式1小误差最小补偿摆角，单位deg；<=0关闭补偿
};

volatile BallControlParam ball_param_mode2 = {
    0,      // 模式2小球位置外环使能，视觉有效且运行时由视觉任务置1
    0.0f,   // 模式2小球目标位置，单位mm
    0.0214f, // 模式2小球位置比例系数，单位deg/mm
    0.02f, // 模式2小球速度阻尼系数，单位deg/(mm/s)
    2.60f,  // 模式2小球外环输出摆杆角限幅，单位deg
    0.3f,   // 模式2小球速度低通滤波系数，范围0~1
    2.0f,   // 模式2细微误差最大放大倍数；<=1关闭误差放大
    25.0f,  // 模式2细微误差放大作用范围，单位mm；误差越接近0放大越强
    3.0f,   // 模式2最小摆角补偿误差死区，单位mm；误差小于该值不补偿
    12.0f,  // 模式2最小摆角补偿速度死区，单位mm/s；速度大于该值不补偿
    0.15f   // 模式2小误差最小补偿摆角，单位deg；<=0关闭补偿
};
volatile BallControlParam ball_param_mode3 = {
    0,      // 模式3小球位置外环使能，视觉有效且运行时由视觉任务置1
    0.0f,   // 模式3小球目标位置，单位mm，由按键长按增减
    0.0213f, // 模式3小球位置比例系数，单位deg/mm
    0.0223f, // 模式3小球速度阻尼系数，单位deg/(mm/s)
    2.60f,  // 模式3小球外环输出摆杆角限幅，单位deg
    0.3f,   // 模式3小球速度低通滤波系数，范围0~1
    2.0f,   // 模式3细微误差最大放大倍数；<=1关闭误差放大
    25.0f,  // 模式3细微误差放大作用范围，单位mm；误差越接近0放大越强
    3.0f,   // 模式3最小摆角补偿误差死区，单位mm；误差小于该值不补偿
    12.0f,  // 模式3最小摆角补偿速度死区，单位mm/s；速度大于该值不补偿
    0.15f   // 模式3小误差最小补偿摆角，单位deg；<=0关闭补偿
};

// 兼容旧的Debug Watch名称：ball_param仍指向模式1参数。
volatile BallControlParam &ball_param = ball_param_mode1;
volatile BallState ball_state = {0, 0.0f, 0.0f, 0.0f, 0U, 0U, 0.0f};

volatile GravityCompParam gravity_comp_param_mode1 = {
    1U,     // 模式1固定上抬方向电流补偿使能
    -1.0f,  // 模式1上抬方向符号：1.0或-1.0，方向反了就改成相反数
    250.0f, // 模式1上抬时叠加的固定电流，单位同GM2006电流指令
    3.0f,   // 模式1上抬转速命令死区，小于该值不补偿，避免中点抖动
    250.0f  // 模式1补偿电流限幅，防止补偿量过大
};

volatile GravityCompParam gravity_comp_param_mode2 = {
    1U,     // 模式2固定上抬方向电流补偿使能
    -1.0f,  // 模式2上抬方向符号：1.0或-1.0，方向反了就改成相反数
    0.0f, // 模式2上抬时叠加的固定电流，单位同GM2006电流指令
    3.0f,   // 模式2上抬转速命令死区，小于该值不补偿，避免中点抖动
    250.0f  // 模式2补偿电流限幅，防止补偿量过大
};
volatile GravityCompParam gravity_comp_param_mode3 = {
    1U,     // 模式3固定上抬方向电流补偿使能
    -1.0f,  // 模式3上抬方向符号：1.0或-1.0，方向反了就改成相反数
    0.0f,   // 模式3上抬时叠加的固定电流，单位同GM2006电流指令
    3.0f,   // 模式3上抬转速命令死区，小于该值不补偿，避免中点抖动
    250.0f  // 模式3补偿电流限幅，防止补偿量过大
};

// 兼容旧的Debug Watch名称：gravity_comp_param仍指向模式1参数。
volatile GravityCompParam &gravity_comp_param = gravity_comp_param_mode1;

volatile OpenLoopReq3Param req3_open_loop_mode1 = {
    0,      // mode1 start: set to 1 in Debug Watch to run once
    -0.5f,  // mode1 first open-loop beam angle, deg
    1000U,  // mode1 first hold time, ms
    0.5f,   // mode1 second open-loop beam angle, deg
    1000U,  // mode1 second hold time, ms
    0.0f,   // mode1 final beam angle, deg
    0,      // mode1 active flag
    0,      // mode1 step: 0 idle, 1 first, 2 second, 3 finished
    0U,     // mode1 elapsed time in current step, ms
    0.0f    // mode1 current output angle, deg
};

volatile OpenLoopReq3Param req3_open_loop_mode2 = {
    0,      // mode2 start: set to 1 in Debug Watch to run once
    -0.5f,  // mode2 first open-loop beam angle, deg
    1000U,  // mode2 first hold time, ms
    0.5f,   // mode2 second open-loop beam angle, deg
    1000U,  // mode2 second hold time, ms
    0.0f,   // mode2 final beam angle, deg
    0,      // mode2 active flag
    0,      // mode2 step: 0 idle, 1 first, 2 second, 3 finished
    0U,     // mode2 elapsed time in current step, ms
    0.0f    // mode2 current output angle, deg
};

// Backward-compatible alias; old req3_open_loop name points to mode1 parameters.
volatile OpenLoopReq3Param &req3_open_loop = req3_open_loop_mode1;

volatile uint8_t beam_control_enable = 0;
volatile uint8_t beam_gyro_axis = 0;
volatile float beam_theta_cmd_deg = 0.0f;
volatile float beam_theta_bias_deg = 0.0f;
volatile float beam_theta_sign = 1.0f;
volatile float beam_gyro_sign = 1.0f;
volatile float beam_motor_dir = -1.0f;
volatile float beam_angle_scale = 10.0f;
volatile float beam_gyro_scale = 1.0f;
volatile float beam_kp_angle = 3.3f;
volatile float beam_ki_angle = 0.002f;
volatile float beam_kd_angle = 0.3f;
volatile float beam_speed_kp = 40.0f;
volatile float beam_speed_ki = 0.0f;
volatile float beam_speed_kd = 0.0f;
volatile float beam_rpm_limit = 320.0f;
volatile float beam_current_limit = 2500.0f;

volatile float beam_theta_deg = 0.0f;
volatile float beam_gyro_dps = 0.0f;
volatile float beam_angle_error_deg = 0.0f;
volatile float beam_angle_error_ctrl = 0.0f;
volatile float beam_gyro_ctrl = 0.0f;
volatile float beam_motor_rpm_cmd = 0.0f;
volatile float beam_motor_rpm_feedback = 0.0f;
volatile float beam_current_cmd = 0.0f;
volatile float beam_gravity_comp_current = 0.0f;
volatile float beam_theta_cmd_raw = 0.0f;
volatile float beam_theta_cmd_ramped = 0.0f;
volatile float beam_theta_cmd_total = 0.0f;
volatile float beam_theta_acc_ff_deg = 0.0f;
volatile float beam_acc_axis_g = 0.0f;
volatile float beam_acc_car_g = 0.0f;
volatile float beam_ball_theta_cmd_deg = 0.0f;
volatile uint32_t beam_imu_update_count = 0;
volatile uint8_t beam_imu_ok = 0;
volatile uint8_t beam_motor_ok = 0;

static float beam_theta_cmd_ramped_state = 0.0f;
static uint8_t beam_ramp_ready = 0;
static float beam_acc_car_g_filtered = 0.0f;

static float clamp_symmetric(float value, float limit)
{
    if(limit < 0.0f)
    {
        limit = -limit;
    }

    if(limit <= 0.0f)
    {
        return value;
    }

    if(value > limit)
    {
        return limit;
    }
    if(value < -limit)
    {
        return -limit;
    }
    return value;
}

static float abs_float(float value)
{
    return (value < 0.0f) ? -value : value;
}

static float get_effective_theta_cmd_limit()
{
    float limit = beam_param.theta_cmd_limit_deg;
    if(limit < 0.0f)
    {
        limit = -limit;
    }

    if(limit <= 0.0f || limit > USER_THETA_CMD_LIMIT_DEG)
    {
        return USER_THETA_CMD_LIMIT_DEG;
    }
    return limit;
}

static float clamp_unit(float value)
{
    if(value < 0.0f)
    {
        return 0.0f;
    }
    if(value > 1.0f)
    {
        return 1.0f;
    }
    return value;
}

static uint8_t clamp_axis(uint8_t axis)
{
    return axis > 2U ? 2U : axis;
}

static void sync_param_aliases_from_struct()
{
    beam_param.theta_cmd_deg = clamp_symmetric(beam_param.theta_cmd_deg, USER_THETA_CMD_LIMIT_DEG);
    beam_param.theta_bias_deg = clamp_symmetric(beam_param.theta_bias_deg, USER_THETA_CMD_LIMIT_DEG);
    beam_param.theta_cmd_limit_deg = get_effective_theta_cmd_limit();

    beam_control_enable = beam_param.enable;
    beam_gyro_axis = beam_param.gyro_axis;
    beam_theta_cmd_deg = beam_param.theta_cmd_deg;
    beam_theta_bias_deg = beam_param.theta_bias_deg;
    beam_theta_sign = beam_param.theta_sign;
    beam_gyro_sign = beam_param.gyro_sign;
    beam_motor_dir = beam_param.motor_dir;
    beam_angle_scale = beam_param.angle_scale;
    beam_gyro_scale = beam_param.gyro_scale;
    beam_kp_angle = beam_param.angle.kp;
    beam_ki_angle = beam_param.angle.ki;
    beam_kd_angle = beam_param.angle.kd;
    beam_speed_kp = beam_param.speed.kp;
    beam_speed_ki = beam_param.speed.ki;
    beam_speed_kd = beam_param.speed.kd;
    beam_rpm_limit = beam_param.rpm_limit;
    beam_current_limit = beam_param.current_limit;
}

static float update_theta_ramp(float target_deg, float theta_feedback_deg)
{
    const float limit = get_effective_theta_cmd_limit();
    if(limit > 0.0f)
    {
        target_deg = clamp_symmetric(target_deg, limit);
    }

    if(beam_ramp_ready == 0U)
    {
        beam_theta_cmd_ramped_state = theta_feedback_deg;
        beam_ramp_ready = 1U;
    }

    const float rate = beam_param.theta_rate_limit_dps;
    if(rate <= 0.0f)
    {
        beam_theta_cmd_ramped_state = target_deg;
    }
    else
    {
        const float max_step = rate * CONTROL_PERIOD_S;
        const float delta = target_deg - beam_theta_cmd_ramped_state;
        beam_theta_cmd_ramped_state += clamp_symmetric(delta, max_step);
    }

    return beam_theta_cmd_ramped_state;
}

static void reset_theta_ramp(float theta_feedback_deg)
{
    beam_theta_cmd_ramped_state = theta_feedback_deg;
    beam_ramp_ready = 1U;
    beam_theta_cmd_ramped = theta_feedback_deg;
}

static volatile OpenLoopReq3Param &get_active_req3_open_loop()
{
    // board_key_mode=0为模式1，board_key_mode=1为模式2。
    return (board_key_mode == 0U) ? req3_open_loop_mode1 : req3_open_loop_mode2;
}

volatile BallControlParam &GetActiveBallParam()
{
    // board_key_mode=0/1/2分别对应模式1/模式2/模式3参数。
    if(board_key_mode == 0U)
    {
        return ball_param_mode1;
    }
    if(board_key_mode == 1U)
    {
        return ball_param_mode2;
    }
    return ball_param_mode3;
}

volatile GravityCompParam &GetActiveGravityCompParam()
{
    // board_key_mode=0/1/2分别对应模式1/模式2/模式3重力补偿。
    if(board_key_mode == 0U)
    {
        return gravity_comp_param_mode1;
    }
    if(board_key_mode == 1U)
    {
        return gravity_comp_param_mode2;
    }
    return gravity_comp_param_mode3;
}static uint8_t is_req3_open_loop_requested()
{
    volatile OpenLoopReq3Param &open_loop = get_active_req3_open_loop();
    return (open_loop.start != 0U || open_loop.active != 0U) ? 1U : 0U;
}

static float update_req3_open_loop_cmd(float manual_theta_cmd)
{
    volatile OpenLoopReq3Param &open_loop = get_active_req3_open_loop();
    const float limit = get_effective_theta_cmd_limit();
    manual_theta_cmd = clamp_symmetric(manual_theta_cmd, limit);

    if(open_loop.start == 0U)
    {
        if(open_loop.active != 0U)
        {
            const float stop_theta_cmd = clamp_symmetric(open_loop.final_theta_deg, limit);
            beam_param.theta_cmd_deg = stop_theta_cmd;
            open_loop.active = 0U;
            open_loop.step = 0U;
            open_loop.elapsed_ms = 0U;
            open_loop.theta_cmd_deg = stop_theta_cmd;
            return stop_theta_cmd;
        }
        open_loop.theta_cmd_deg = manual_theta_cmd;
        return manual_theta_cmd;
    }

    if(open_loop.active == 0U)
    {
        open_loop.active = 1U;
        open_loop.step = 1U;
        open_loop.elapsed_ms = 0U;
    }

    float theta_cmd = manual_theta_cmd;

    if(open_loop.step == 1U)
    {
        theta_cmd = open_loop.first_theta_deg;
        open_loop.elapsed_ms += CONTROL_PERIOD_MS;
        if(open_loop.elapsed_ms >= open_loop.first_hold_ms)
        {
            open_loop.step = 2U;
            open_loop.elapsed_ms = 0U;
        }
    }
    else if(open_loop.step == 2U)
    {
        theta_cmd = open_loop.second_theta_deg;
        open_loop.elapsed_ms += CONTROL_PERIOD_MS;
        if(open_loop.elapsed_ms >= open_loop.second_hold_ms)
        {
            open_loop.step = 3U;
            open_loop.elapsed_ms = 0U;
        }
    }
    else
    {
        theta_cmd = open_loop.final_theta_deg;
        beam_param.theta_cmd_deg = clamp_symmetric(theta_cmd, limit);
        open_loop.start = 0U;
        open_loop.active = 0U;
        open_loop.step = 3U;
        open_loop.elapsed_ms = 0U;
    }

    theta_cmd = clamp_symmetric(theta_cmd, limit);
    open_loop.theta_cmd_deg = theta_cmd;
    return theta_cmd;
}
static void update_ball_velocity()
{
    if(ball_state.valid == 0U)
    {
        ball_state.velocity_mm_s = 0.0f;
        ball_state.last_timestamp_ms = ball_state.timestamp_ms;
        ball_state.last_pos_mm = ball_state.pos_mm;
        return;
    }

    const uint32_t timestamp = ball_state.timestamp_ms;
    if(timestamp == ball_state.last_timestamp_ms)
    {
        return;
    }

    const uint32_t dt_ms = timestamp - ball_state.last_timestamp_ms;
    if(dt_ms == 0U || dt_ms > 500U)
    {
        ball_state.velocity_mm_s = 0.0f;
        ball_state.last_timestamp_ms = timestamp;
        ball_state.last_pos_mm = ball_state.pos_mm;
        return;
    }

    const float dt_s = static_cast<float>(dt_ms) * 0.001f;
    const float velocity_raw = (ball_state.pos_mm - ball_state.last_pos_mm) / dt_s;
    volatile BallControlParam &active_ball_param = GetActiveBallParam();
    const float alpha = clamp_unit(active_ball_param.velocity_lpf_alpha);
    ball_state.velocity_mm_s += alpha * (velocity_raw - ball_state.velocity_mm_s);
    ball_state.last_timestamp_ms = timestamp;
    ball_state.last_pos_mm = ball_state.pos_mm;
}

static float compute_ball_theta_cmd()
{
    update_ball_velocity();
    volatile BallControlParam &active_ball_param = GetActiveBallParam();
    if(active_ball_param.enable == 0U || ball_state.valid == 0U)
    {
        ball_state.theta_cmd_deg = 0.0f;
        return 0.0f;
    }

    const float pos_error_mm = ball_state.pos_mm - active_ball_param.target_pos_mm;
    float control_error_mm = pos_error_mm;
    float fine_error_gain = active_ball_param.fine_error_gain;
    const float fine_error_band_mm = abs_float(active_ball_param.fine_error_band_mm);
    if(fine_error_gain < 1.0f)
    {
        fine_error_gain = 1.0f;
    }
    if(fine_error_band_mm > 0.0f && fine_error_gain > 1.0f)
    {
        const float boost_ratio = 1.0f - clamp_unit(abs_float(pos_error_mm) / fine_error_band_mm);
        const float error_boost = 1.0f + ((fine_error_gain - 1.0f) * boost_ratio);
        control_error_mm = pos_error_mm * error_boost;
    }

    float theta_cmd = (active_ball_param.kp * control_error_mm) + (active_ball_param.kd * ball_state.velocity_mm_s);

    const float err_deadband_mm = abs_float(active_ball_param.min_theta_err_deadband_mm);
    const float vel_deadband_mm_s = abs_float(active_ball_param.min_theta_vel_deadband_mm_s);
    const float min_theta_deg = abs_float(active_ball_param.min_theta_deg);
    if(min_theta_deg > 0.0f &&
       abs_float(pos_error_mm) > err_deadband_mm &&
       abs_float(ball_state.velocity_mm_s) < vel_deadband_mm_s)
    {
        theta_cmd += (pos_error_mm > 0.0f) ? min_theta_deg : -min_theta_deg;
    }

    theta_cmd = clamp_symmetric(theta_cmd, active_ball_param.theta_limit_deg);
    ball_state.theta_cmd_deg = theta_cmd;
    return theta_cmd;
}

static float compute_gravity_comp_current(float motor_rpm_cmd)
{
    volatile GravityCompParam &active_gravity_comp_param = GetActiveGravityCompParam();
    if(active_gravity_comp_param.enable == 0U)
    {
        return 0.0f;
    }

    float deadband = active_gravity_comp_param.rpm_deadband;
    if(deadband < 0.0f)
    {
        deadband = -deadband;
    }

    const float up_effort = active_gravity_comp_param.up_dir * motor_rpm_cmd;
    if(up_effort <= deadband)
    {
        return 0.0f;
    }

    float limit = active_gravity_comp_param.max_current;
    if(limit < 0.0f)
    {
        limit = -limit;
    }
    if(limit <= 0.0f)
    {
        limit = active_gravity_comp_param.up_current;
        if(limit < 0.0f)
        {
            limit = -limit;
        }
    }

    const float comp_current = active_gravity_comp_param.up_dir * active_gravity_comp_param.up_current;
    return clamp_symmetric(comp_current, limit);
}

static float compute_acc_ff_deg(float theta_deg)
{
    if(beam_param.acc_ff_enable == 0U)
    {
        beam_acc_axis_g = 0.0f;
        beam_acc_car_g = 0.0f;
        beam_theta_acc_ff_deg = 0.0f;
        beam_acc_car_g_filtered = 0.0f;
        return 0.0f;
    }

    const uint8_t axis = clamp_axis(beam_param.acc_axis);
    const float theta_rad = theta_deg * DEG_TO_RAD;
    const float acc_axis_g = beam_param.acc_sign * (HI12.data.acc[axis] - beam_param.acc_zero_g);
    const float gravity_g = (beam_param.acc_remove_gravity != 0U) ? sinf(theta_rad) : 0.0f;
    const float acc_car_g = acc_axis_g - gravity_g;
    const float alpha = clamp_unit(beam_param.acc_lpf_alpha);

    beam_acc_car_g_filtered += alpha * (acc_car_g - beam_acc_car_g_filtered);

    float theta_ff = -beam_param.acc_ff_gain * atanf(beam_acc_car_g_filtered) * RAD_TO_DEG;
    theta_ff = clamp_symmetric(theta_ff, beam_param.acc_ff_limit_deg);

    beam_acc_axis_g = acc_axis_g;
    beam_acc_car_g = beam_acc_car_g_filtered;
    beam_theta_acc_ff_deg = theta_ff;
    return theta_ff;
}

static void stop_beam_control(float theta_feedback_deg)
{
    beam_speed_pid.reset();
    chassis_output.out_gm2006 = 0.0f;
    beam_angle_error_ctrl = 0.0f;
    beam_gyro_ctrl = 0.0f;
    beam_motor_rpm_cmd = 0.0f;
    beam_current_cmd = 0.0f;
    beam_gravity_comp_current = 0.0f;
    beam_theta_cmd_raw = clamp_symmetric(beam_param.theta_cmd_deg + beam_param.theta_bias_deg, get_effective_theta_cmd_limit());
    beam_theta_cmd_total = theta_feedback_deg;
    beam_theta_acc_ff_deg = 0.0f;
    beam_ball_theta_cmd_deg = 0.0f;
    beam_acc_axis_g = 0.0f;
    beam_acc_car_g = 0.0f;
    reset_theta_ramp(theta_feedback_deg);

    chassis_target.motor_rpm_cmd = 0.0f;
    chassis_target.current_cmd = 0.0f;
}

static void update_beam_control()
{
    beam_param.enable = board_key_run_enable;
    sync_param_aliases_from_struct();

    const uint8_t gyro_axis = clamp_axis(beam_param.gyro_axis);
    const float theta = beam_param.theta_sign * HI12.data.pitch_deg;
    const float gyro = beam_param.gyro_sign * HI12.data.gyro[gyro_axis];
    const float rpm_feedback = Motor2006.getVelocityRpm(1);
    const bool imu_ok = HI12.data.verify_ok && (HI12.data.update_count > 0U);
    const bool motor_ok = Motor2006.isConnected(1, 3);

    beam_theta_deg = theta;
    beam_gyro_dps = gyro;
    beam_motor_rpm_feedback = rpm_feedback;
    beam_imu_update_count = HI12.data.update_count;
    beam_imu_ok = imu_ok ? 1U : 0U;
    beam_motor_ok = motor_ok ? 1U : 0U;

    chassis_target.theta_meas_deg = theta;
    chassis_target.gyro_meas_dps = gyro;
    chassis_target.motor_rpm_feedback = rpm_feedback;
    chassis_target.imu_update_count = HI12.data.update_count;
    chassis_target.imu_ok = imu_ok;
    chassis_target.motor_ok = motor_ok;
    chassis_target.control_enabled = (beam_param.enable != 0U);

    if(beam_param.enable == 0U || !imu_ok || !motor_ok)
    {
        stop_beam_control(theta);
        return;
    }

    const uint8_t req3_running = is_req3_open_loop_requested();
    const float theta_cmd_request = update_req3_open_loop_cmd(beam_param.theta_cmd_deg);
    const float theta_cmd_base = clamp_symmetric(theta_cmd_request + beam_param.theta_bias_deg, get_effective_theta_cmd_limit());
    const float ball_theta_cmd = (req3_running != 0U) ? 0.0f : compute_ball_theta_cmd();
    if(req3_running != 0U)
    {
        ball_state.theta_cmd_deg = 0.0f;
    }
    const float theta_cmd_raw = theta_cmd_base + ball_theta_cmd;
    const float theta_cmd_ramped = update_theta_ramp(theta_cmd_raw, theta);
    const float theta_acc_ff = compute_acc_ff_deg(theta);
    float theta_cmd_total = theta_cmd_ramped + theta_acc_ff;

    theta_cmd_total = clamp_symmetric(theta_cmd_total, get_effective_theta_cmd_limit());

    const float angle_error = theta_cmd_total - theta;
    const float angle_error_ctrl = angle_error * beam_param.angle_scale;
    const float gyro_ctrl = gyro * beam_param.gyro_scale;
    const float rpm_from_angle = (beam_param.angle.kp * angle_error_ctrl) - (beam_param.angle.kd * gyro_ctrl);
    const float rpm_limited = clamp_symmetric(rpm_from_angle, beam_param.rpm_limit);
    const float motor_rpm_cmd = beam_param.motor_dir * rpm_limited;
    const float current_limit = beam_param.current_limit;

    beam_speed_pid.setK(beam_param.speed.kp, beam_param.speed.ki, beam_param.speed.kd);
    beam_speed_pid.setMax(current_limit < 0.0f ? -current_limit : current_limit);

    float current_cmd = beam_speed_pid.UpDate(motor_rpm_cmd, rpm_feedback);
    current_cmd = clamp_symmetric(current_cmd, current_limit);
    const float gravity_comp_current = compute_gravity_comp_current(motor_rpm_cmd);
    current_cmd = clamp_symmetric(current_cmd + gravity_comp_current, current_limit);

    beam_theta_cmd_raw = theta_cmd_raw;
    beam_theta_cmd_ramped = theta_cmd_ramped;
    beam_theta_cmd_total = theta_cmd_total;
    beam_theta_acc_ff_deg = theta_acc_ff;
    beam_ball_theta_cmd_deg = ball_theta_cmd;
    beam_angle_error_deg = angle_error;
    beam_angle_error_ctrl = angle_error_ctrl;
    beam_gyro_ctrl = gyro_ctrl;
    beam_motor_rpm_cmd = motor_rpm_cmd;
    beam_current_cmd = current_cmd;
    beam_gravity_comp_current = gravity_comp_current;

    chassis_target.theta_cmd_deg = theta_cmd_raw;
    chassis_target.theta_cmd_ramped_deg = theta_cmd_ramped;
    chassis_target.theta_cmd_total_deg = theta_cmd_total;
    chassis_target.theta_acc_ff_deg = theta_acc_ff;
    chassis_target.theta_ball_cmd_deg = ball_theta_cmd;
    chassis_target.angle_error_deg = angle_error;
    chassis_target.motor_rpm_cmd = motor_rpm_cmd;
    chassis_target.current_cmd = current_cmd;
    chassis_output.out_gm2006 = current_cmd;
}

void SetBallState(float pos_mm, uint32_t timestamp_ms, uint8_t valid)
{
    ball_state.pos_mm = pos_mm;
    ball_state.timestamp_ms = timestamp_ms;
    ball_state.valid = valid;
}

extern "C" {
void Control(void const * argument)
{
    (void)argument;
    BSP::WATCH_STATE::BuzzerManagerSimple::getInstance().init();

    osDelay(20);
    stop_beam_control(0.0f);

    for (;;)
    {
        update_beam_control();
        osDelay(2);
    }
}
}


