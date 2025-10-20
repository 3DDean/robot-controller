#ifndef MOTOR_DRIVER_INCLUDE
#define MOTOR_DRIVER_INCLUDE

#include "common/fixed_point.h"
#include "robot_hardware/interface.h"
#include <assert.h>
#include <stddef.h>
#include <stdint.h>
#include <system_config.h>

#define MOTOR_COMMAND_HEADER_SIZE 2

typedef struct motor_driver motor_driver_t;
typedef struct motor_command_data motor_command_data_t;

struct motor_command_data
{
	uint8_t command;
	uint8_t state;
	uint8_t args[];
};

typedef struct motor_command_data motor_command_data_t;

typedef void (*motor_command_callback_func)(motor_command_data_t *response, uint32_t size, void *userPtr, uint32_t userData);

typedef void (*heartbeat_failure_callback)(motor_driver_t *, void *userData);
// int arm_motor_command(uint64_t timeout, motor_command_callback_func callback, void *userData);
// int disarm_motor_command(uint64_t timeout, motor_command_callback_func callback, void *userData);

// int set_motion_control_method_motor_command(uint8_t motionMethod, uint64_t timeout, motor_command_callback_func callback, void *userData);
// int set_modulation_method_motor_command(uint8_t modulationMethod, uint64_t timeout, motor_command_callback_func callback, void *userData);

// // Make sure motors are in velocity mode
// int set_motor_velocities(float *velocity, uint64_t timeout, motor_command_callback_func callback, void *userData);

// int get_motor_control_config(uint64_t timeout, motor_command_callback_func callback, void *userData);

// int get_motor_error(uint8_t motorID, uint64_t timeout, motor_command_callback_func callback, void *userData);
// int get_motor_pid_parameters(uint8_t motorID, feedback_controller_enum_t, uint64_t timeout, motor_command_callback_func callback, void *userData);
// int set_motor_pid_parameters(uint8_t motorID, set_feedback_controller_parameters parameters, uint64_t timeout, motor_command_callback_func callback, void *userData);
// int start_measuring_pid_metrics(uint8_t motorID, pid_metrics_test_arguments, uint64_t timeout, motor_command_callback_func callback, void *userData);
// int stop_measuring_pid_metrics(uint8_t motorID, uint64_t timeout, motor_command_callback_func callback, void *userData);
// int get_measured_pid_metrics(uint8_t motorID, uint64_t timeout, motor_command_callback_func callback, void *userData);

// int get_motor_heartbeat_config(uint64_t timeout, motor_command_callback_func callback, void *userData);
// int set_motor_heartbeat_config(motor_heartbeat_config_packed_t *parameters, uint64_t timeout, motor_command_callback_func callback, void *userData);

// int get_motor_timeout_config(uint64_t timeout, motor_command_callback_func callback, void *userData);
// int set_motor_timeout_config(motor_timeout_config_t *config, uint64_t timeout, motor_command_callback_func callback, void *userData);

void motor_driver_init();
void motor_driver_task();

void init_multi_motor_command_tracker();

inline int is_motor_identifier_valid(motor_identifier_t identifier)
{
	return identifier < MOTOR_COUNT;
}

typedef struct motor_group motor_group_t;
typedef struct motor_group_command motor_group_command_t;
typedef struct motor_group_command_callback_data motor_group_command_callback_data_t;

#define MOTOR_GROUP_COUNT 2

// TODO motor init function
struct motor_heartbeat_config
{
	uint8_t enabled;

	// How many times to try before giving up
	uint8_t retries;
	// How often to send a heartbeat command
	uint16_t periodMS;
	// How long to wait before marking declaring a timeout
	uint16_t timeoutMS;

	heartbeat_failure_callback heartbeatFailureCallback;
	void *heartbeatFailureUserData;
};

typedef struct motor_heartbeat_config motor_heartbeat_config_t;

typedef void (*motor_group_command_callback)(motor_group_command_t *);

struct motor_group_command
{
	uint8_t motorResultMask;

	uint8_t commandID;

	motor_command_data_t *motorResponses[MOTOR_GROUP_COUNT];
};

struct motor_group_command_callback_data
{
	// uint8_t index;
	// motor_group_command_t* groupCommand;
};

struct motor_group
{
	motor_driver_t *motors[MOTOR_GROUP_COUNT];

	motor_group_command_t command;
	// motor_group_command_callback_data_t callbackData[MOTOR_GROUP_COUNT];
};

#define MOTOR_COMMAND_GROUP_OFFSET 5

#define MOTOR_SYSTEM_COMMAND_GROUP		  (0 << MOTOR_COMMAND_GROUP_OFFSET)
#define MOTOR_COMMUNICATION_COMMAND_GROUP (1 << MOTOR_COMMAND_GROUP_OFFSET)
#define MOTOR_MOTOR_COMMAND_GROUP		  (2 << MOTOR_COMMAND_GROUP_OFFSET)
#define MOTOR_PERIPHERAL_COMMAND_GROUP	  (3 << MOTOR_COMMAND_GROUP_OFFSET)

#define ARM_MOTOR_COMMAND					   (MOTOR_MOTOR_COMMAND_GROUP | 0)
#define DISARM_MOTOR_COMMAND				   (MOTOR_MOTOR_COMMAND_GROUP | 1)
#define GET_MOTOR_STATE_COMMAND				   (MOTOR_MOTOR_COMMAND_GROUP | 2)
#define GET_MOTOR_CONTROL_CONFIG_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 3)
#define SET_MODULATION_METHOD_MOTOR_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 4)
#define SET_MOTION_METHOD_MOTOR_COMMAND		   (MOTOR_MOTOR_COMMAND_GROUP | 5)
#define SET_MOTOR_MOTION_TARGET_COMMAND		   (MOTOR_MOTOR_COMMAND_GROUP | 6)
#define GET_MOTOR_ERROR_COMMAND				   (MOTOR_MOTOR_COMMAND_GROUP | 7)
#define GET_MOTOR_PID_PARAMETERS_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 8)
#define SET_MOTOR_PID_PARAMETERS_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 9)
#define START_MEASURING_PID_METRICS_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 10)
#define STOP_MEASURING_PID_METRICS_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 11)
#define GET_MOTOR_MEASURED_PID_METRICS_COMMAND (MOTOR_MOTOR_COMMAND_GROUP | 12)

// Could also have a command for send packets where user send an array of packets

int motor_group_send_command(motor_group_t *motorGroup, uint8_t commandID, uint8_t *args, uint32_t argSize);

inline int motor_group_arm(motor_group_t *motorGroup)
{
	motor_group_send_command(motorGroup, ARM_MOTOR_COMMAND, NULL, 0);
}

inline int motor_group_disarm(motor_group_t *motorGroup)
{
	motor_group_send_command(motorGroup, DISARM_MOTOR_COMMAND, NULL, 0);
}

inline int motor_group_set_motion_control_method(motor_group_t *motorGroup, motion_method_t *args, uint32_t argSize)
{
	assert(args);
	assert(argSize);
	motor_group_send_command(motorGroup, SET_MOTION_METHOD_MOTOR_COMMAND, args, argSize);
}

inline int motor_group_set_modulation_method(motor_group_t *motorGroup, modulation_method_t *args, uint32_t argSize)
{
	assert(args);
	assert(argSize);
	motor_group_send_command(motorGroup, SET_MODULATION_METHOD_MOTOR_COMMAND, args, argSize);
}

// args should be size of motors in motor group
inline int motor_group_set_motion_targets(motor_group_t *motorGroup, float *args, uint32_t argSize)
{
	assert(args);
	assert(argSize);
	static_assert(sizeof(float) == sizeof(fixed_point));

	uint32_t motionTargets = argSize / sizeof(float);
	float *argEnd = args + motionTargets;
	float *argItt = args;

	do
	{

		*(fixed_point *)argItt = float_to_fixed(*argItt);
		++argItt;
	} while (argItt != argEnd);

	motor_group_send_command(motorGroup, SET_MODULATION_METHOD_MOTOR_COMMAND, (uint8_t *)args, argSize);
}

inline int get_motor_control_config(motor_group_t *motorGroup)
{
	motor_group_send_command(motorGroup, GET_MOTOR_CONTROL_CONFIG_COMMAND, NULL, 0);
}

#endif