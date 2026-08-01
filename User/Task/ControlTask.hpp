#ifndef CONTROLTASK_HPP
#define CONTROLTASK_HPP

#include "FreeRTOS.h"
#include "cmsis_os.h"
#include "../User/core/Alg/PID/pid.hpp"
#include "../User/core/BSP/Motor/Dji/DjiMotor.hpp"
#include <cstdint>

typedef struct
{
    float theta_cmd_deg;
    float theta_cmd_ramped_deg;
    float theta_cmd_total_deg;
    float theta_meas_deg;
    float theta_acc_ff_deg;
    float theta_ball_cmd_deg;
    float gyro_meas_dps;
    float angle_error_deg;
    float motor_rpm_cmd;
    float motor_rpm_feedback;
    float current_cmd;
    uint32_t imu_update_count;
    bool imu_ok;
    bool motor_ok;
    bool control_enabled;
} ControlTask;

typedef struct
{
    float out_gm2006;
} Output_chassis;

typedef struct
{
    float kp;
    float ki;
    float kd;
} BeamPidParam;

typedef struct
{
    uint8_t enable;
    uint8_t gyro_axis;
    float theta_cmd_deg;
    float theta_bias_deg;
    float theta_rate_limit_dps;
    float theta_cmd_limit_deg;
    float theta_sign;
    float gyro_sign;
    float motor_dir;
    float angle_scale;
    float gyro_scale;
    BeamPidParam angle;
    BeamPidParam speed;
    float rpm_limit;
    float current_limit;
    uint8_t acc_ff_enable;
    uint8_t acc_axis;
    uint8_t acc_remove_gravity;
    float acc_sign;
    float acc_zero_g;
    float acc_lpf_alpha;
    float acc_ff_gain;
    float acc_ff_limit_deg;
} BeamControlParam;

typedef struct
{
    uint8_t enable;
    float target_pos_mm;
    float kp;
    float kd;
    float theta_limit_deg;
    float velocity_lpf_alpha;
    float fine_error_gain;
    float fine_error_band_mm;
    float min_theta_err_deadband_mm;
    float min_theta_vel_deadband_mm_s;
    float min_theta_deg;
} BallControlParam;

typedef struct
{
    uint8_t valid;
    float pos_mm;
    float last_pos_mm;
    float velocity_mm_s;
    uint32_t timestamp_ms;
    uint32_t last_timestamp_ms;
    float theta_cmd_deg;
} BallState;

typedef struct
{
    uint8_t start;
    float first_theta_deg;
    uint32_t first_hold_ms;
    float second_theta_deg;
    uint32_t second_hold_ms;
    float final_theta_deg;
    uint8_t active;
    uint8_t step;
    uint32_t elapsed_ms;
    float theta_cmd_deg;
} OpenLoopReq3Param;

typedef struct
{
    uint8_t enable;        // 1：使能固定上抬方向电流补偿
    float up_dir;          // 上抬方向符号：1.0或-1.0，方向反了就改成相反数
    float up_current;      // 上抬时叠加的固定电流，单位同GM2006电流指令
    float rpm_deadband;    // 上抬转速命令死区，小于该值不补偿，避免中点抖动
    float max_current;     // 补偿电流限幅，防止补偿量过大
} GravityCompParam;

extern BSP::Motor::Dji::GM2006<1> Motor2006;

extern ControlTask chassis_target;
extern Output_chassis chassis_output;

// Main Debug Watch inputs. Expand these structs to tune online.
extern volatile BeamControlParam beam_param;
extern volatile BallControlParam ball_param_mode1;
extern volatile BallControlParam ball_param_mode2;
extern volatile BallControlParam ball_param_mode3;
extern volatile BallControlParam &ball_param;
extern volatile BallState ball_state;
extern volatile OpenLoopReq3Param req3_open_loop_mode1;
extern volatile OpenLoopReq3Param req3_open_loop_mode2;
extern volatile OpenLoopReq3Param &req3_open_loop;
extern volatile GravityCompParam gravity_comp_param_mode1;
extern volatile GravityCompParam gravity_comp_param_mode2;
extern volatile GravityCompParam gravity_comp_param_mode3;
extern volatile GravityCompParam &gravity_comp_param;

volatile BallControlParam &GetActiveBallParam();
volatile GravityCompParam &GetActiveGravityCompParam();
// Backward-compatible aliases. Prefer tuning beam_param directly.
extern volatile uint8_t beam_control_enable;
extern volatile uint8_t beam_gyro_axis;
extern volatile float beam_theta_cmd_deg;
extern volatile float beam_theta_bias_deg;
extern volatile float beam_theta_sign;
extern volatile float beam_gyro_sign;
extern volatile float beam_motor_dir;
extern volatile float beam_angle_scale;
extern volatile float beam_gyro_scale;
extern volatile float beam_kp_angle;
extern volatile float beam_ki_angle;
extern volatile float beam_kd_angle;
extern volatile float beam_speed_kp;
extern volatile float beam_speed_ki;
extern volatile float beam_speed_kd;
extern volatile float beam_rpm_limit;
extern volatile float beam_current_limit;

// Debug Watch outputs.
extern volatile float beam_theta_deg;
extern volatile float beam_gyro_dps;
extern volatile float beam_angle_error_deg;
extern volatile float beam_angle_error_ctrl;
extern volatile float beam_gyro_ctrl;
extern volatile float beam_motor_rpm_cmd;
extern volatile float beam_motor_rpm_feedback;
extern volatile float beam_current_cmd;
extern volatile float beam_gravity_comp_current;
extern volatile float beam_theta_cmd_raw;
extern volatile float beam_theta_cmd_ramped;
extern volatile float beam_theta_cmd_total;
extern volatile float beam_theta_acc_ff_deg;
extern volatile float beam_acc_axis_g;
extern volatile float beam_acc_car_g;
extern volatile float beam_ball_theta_cmd_deg;
extern volatile uint32_t beam_imu_update_count;
extern volatile uint8_t beam_imu_ok;
extern volatile uint8_t beam_motor_ok;

void SetBallState(float pos_mm, uint32_t timestamp_ms, uint8_t valid);

#endif