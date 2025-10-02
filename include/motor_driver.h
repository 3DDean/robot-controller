#ifndef MOTOR_DRIVER_INCLUDE
#define MOTOR_DRIVER_INCLUDE

#include <stdint.h>
typedef uint8_t motor_identifier;

typedef uint8_t feedback_controller_enum_t;
typedef uint32_t time32_t;
#pragma pack(1)

typedef struct
{
	float min;
	float max;
} limit_packed;

typedef struct
{
	// Kp
	float proportionalGain;
	// Ki
	float integratorGain;
	// Kd
	float differentiatorGain;

	float lowPassFilterTimeConstant;

	float rampLimit;

	limit_packed outputLimit;

	limit_packed integratorLimit;
} feedback_controller_parameters;

typedef struct
{
	feedback_controller_enum_t targetController;
	feedback_controller_parameters parameters;
} set_feedback_controller_parameters;

typedef struct
{
	feedback_controller_enum_t feedbackIdentifier;
	float setValue;
	float desiredAmplitude;
} pid_metrics_test_arguments;

typedef struct
{
	uint8_t isOvershooting : 1;
	uint8_t wasInBounds : 1;

	time32_t startTime;
	time32_t settleTime;
	time32_t riseTime;

	float desiredAmplitude;

	time32_t peakTime;
	float peak;

	float lastAbsError;
	float lastValue;
	float output;

	float startValue;
} pid_performance_metrics_packed;

#pragma pack()

int arm_motor_command(uint64_t timeout);
int disarm_motor_command(uint64_t timeout);

int set_motion_control_method_motor_command(uint8_t motionMethod, uint64_t timeout);
int set_modulation_method_motor_command(uint8_t modulationMethod, uint64_t timeout);

// Make sure motors are in veloicty mode
int set_motor_velocities(float *velocity, uint64_t timeout);

int get_motor_control_config(uint64_t timeout);

int get_motor_error(uint8_t motorID, uint64_t timeout);
int get_motor_pid_parameters(uint8_t motorID, feedback_controller_enum_t, uint64_t timeout);
int set_motor_pid_parameters(uint8_t motorID, set_feedback_controller_parameters parameters, uint64_t timeout);
int start_measuring_pid_metrics(uint8_t motorID, pid_metrics_test_arguments, uint64_t timeout);
int stop_measuring_pid_metrics(uint8_t motorID, uint64_t timeout);
int get_measured_pid_metrics(uint8_t motorID, uint64_t timeout);

void motor_driver_init();
void motor_driver_task();

void init_multi_motor_command_buffers();

#define MOTOR_COUNT 2

typedef enum command_result
{
	command_ok,
	command_failed_buffer_allocation_failed,
	command_failed_command_already_buffered,
	command_failed_command_already_queued,
	command_failed_incorrect_motion_mode,
	command_failed_multi_motor_command_buffer_unavailble,
	command_response_failed_missing_state,
	command_response_single_exceeds_max_size,
	command_failed_multi_motor_command_buffer_size_exceeds_allocated,
	command_failed_missing_header,
	command_failed_invalid_identifier,
	command_failed_incorrect_parameter_size,

	command_failed_command_id_mismatch,
	command_failed_data_corruption,
	command_failed_execution_state_not_ok,

	command_failed_timeout,
	command_failed_not_implemented,
} command_result_t;

typedef struct motor_driver motor_driver_t;

#endif