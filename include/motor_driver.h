#ifndef MOTOR_DRIVER_INCLUDE
#define MOTOR_DRIVER_INCLUDE

#include <stdint.h>
typedef uint8_t motor_identifier;

int arm_motor_command();
int disarm_motor_command();

int set_motion_control_method_motor_command(uint8_t motionMethod);
int set_modulation_method_motor_command(uint8_t modulationMethod);

// Make sure motors are in veloicty mode
int set_motor_velocities(float *velocity);

void motor_driver_init();
void motor_driver_task();

#define MOTOR_COUNT 2

typedef enum command_result
{
	command_ok,
	command_failed_buffer_allocation_failed,
	command_failed_command_already_buffered,
	command_failed_command_already_queued,
	command_failed_incorrect_motion_mode,

	command_failed_missing_header,
	command_failed_invalid_identifier,
	command_failed_incorrect_parameter_size,

	command_failed_command_id_mismatch,
	command_failed_data_corruption,
	command_failed_execution_state_not_ok,

	commaind_failed_timedout,
}command_result_t;

#endif