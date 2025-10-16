#ifndef MOTOR_DRIVER_INCLUDE
#define MOTOR_DRIVER_INCLUDE

#include <stdint.h>
#include "robot_hardware/interface.h"
#include <system_config.h>

typedef void (*motor_command_callback_func)(uint8_t *response, uint32_t size, void* userData);

int arm_motor_command(uint64_t timeout, motor_command_callback_func callback, void* userData);
int disarm_motor_command(uint64_t timeout, motor_command_callback_func callback, void* userData);

int set_motion_control_method_motor_command(uint8_t motionMethod, uint64_t timeout, motor_command_callback_func callback, void* userData);
int set_modulation_method_motor_command(uint8_t modulationMethod, uint64_t timeout, motor_command_callback_func callback, void* userData);

// Make sure motors are in velocity mode
int set_motor_velocities(float *velocity, uint64_t timeout, motor_command_callback_func callback, void* userData);

int get_motor_control_config(uint64_t timeout, motor_command_callback_func callback, void* userData);

int get_motor_error(uint8_t motorID, uint64_t timeout, motor_command_callback_func callback, void* userData);
int get_motor_pid_parameters(uint8_t motorID, feedback_controller_enum_t, uint64_t timeout, motor_command_callback_func callback, void* userData);
int set_motor_pid_parameters(uint8_t motorID, set_feedback_controller_parameters parameters, uint64_t timeout, motor_command_callback_func callback, void* userData);
int start_measuring_pid_metrics(uint8_t motorID, pid_metrics_test_arguments, uint64_t timeout, motor_command_callback_func callback, void* userData);
int stop_measuring_pid_metrics(uint8_t motorID, uint64_t timeout, motor_command_callback_func callback, void* userData);
int get_measured_pid_metrics(uint8_t motorID, uint64_t timeout, motor_command_callback_func callback, void* userData);

int get_motor_heartbeat_config(uint64_t timeout, motor_command_callback_func callback, void* userData);
int set_motor_heartbeat_config(motor_heartbeat_config_packed_t* parameters, uint64_t timeout, motor_command_callback_func callback, void* userData);

int get_motor_timeout_config(uint64_t timeout, motor_command_callback_func callback, void* userData);
int set_motor_timeout_config(motor_timeout_config_t* config, uint64_t timeout, motor_command_callback_func callback, void* userData);

void motor_driver_init();
void motor_driver_task();

void init_multi_motor_command_tracker();

inline int is_motor_identifier_valid(motor_identifier_t identifier)
{
	return identifier < MOTOR_COUNT;
}

typedef struct motor_driver motor_driver_t;

// int arm_motor(motor_identifier_t);
// int disarm_motor(motor_identifier_t);
// int set_motor_motion_method(motor_identifier_t, motion_method_t);
// int set_motor_motion_target(motor_identifier_t, float);
// int set_motor_rotational();

#endif