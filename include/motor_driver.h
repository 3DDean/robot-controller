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

int arm_motor_command();
int disarm_motor_command();

int set_motion_control_method_motor_command(uint8_t motionMethod);
int set_modulation_method_motor_command(uint8_t modulationMethod);

// Make sure motors are in veloicty mode
int set_motor_velocities(float *velocity);

int get_motor_error(uint8_t motorID);
int get_motor_pid_parameters(uint8_t motorID, feedback_controller_enum_t);
int set_motor_pid_parameters(uint8_t motorID, set_feedback_controller_parameters parameters);
int start_measuring_pid_metrics(uint8_t motorID, pid_metrics_test_arguments);
int stop_measuring_pid_metrics(uint8_t motorID);
int get_measured_pid_metrics(uint8_t motorID);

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
} command_result_t;

#endif