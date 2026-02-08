#ifndef MOTOR_GROUP_INCLUDE
#define MOTOR_GROUP_INCLUDE

#include "motor_driver.h"
#include "robot_hardware/motor_interface.h"

typedef struct motor_group motor_group_t;
typedef struct motor_group_command_result motor_group_command_result_t;
typedef struct motor_group_command_callback_data motor_group_command_callback_data_t;

#define MOTOR_GROUP_COUNT	   2
#define MOTOR_GROUP_MAX_MOTORS 16

typedef void (*motor_group_command_callback)(motor_group_command_result_t *, void *userPtr);

// TODO add processing for motor group command
struct motor_group_command_result
{
	uint16_t hasResults;

	uint8_t commandID;

	motor_group_command_callback callback;
	void *userPtr;

	command_result_buffer_t *responses[];
};

#define MOTOR_GROUP_COMMAND_SIZE(MOTOR_COUNT) (sizeof(motor_group_command_result_t) + (sizeof(command_result_buffer_t *) * MOTOR_COUNT))

#define MOTOR_GROUP_COMMAND_FIFO_SIZE			   4
#define MOTOR_GROUP_COMMAND_FIFO_MASK_INDEX(INDEX) (INDEX & (MOTOR_GROUP_COMMAND_FIFO_SIZE - 1))

struct motor_group_command_fifo
{
	uint_fast8_t head;
	uint_fast8_t tail;

	motor_group_command_result_t *command[MOTOR_GROUP_COMMAND_FIFO_SIZE];
};

typedef struct motor_group_command_fifo motor_group_command_fifo_t;

struct motor_group
{
	uint8_t count;
	uint16_t resultFinishedMask;

	motor_group_command_fifo_t commandFIFO;

	motor_heartbeat_config_t heartbeatConfig;
	command_timeout_config_t timeoutConfig;

	motor_driver_t motors[];
};

// Could also have a command for send packets where user send an array of packets

void motor_group_init(motor_group_t *group, motor_init_parameters_t *motors, uint32_t motorCount, uint8_t *commandBuffer, uint32_t cmdBuffSize, motor_event_callback_t motorEventCallback, void *motorEventUserArgs);

int motor_group_send_command(motor_group_t *motorGroup, uint8_t commandID, const uint8_t *const args, uint32_t argSize, motor_group_command_callback callback, void *userArgs);

int motor_group_arm(motor_group_t *motorGroup, motor_group_command_callback callback, void *userArgs);
int motor_group_disarm(motor_group_t *motorGroup, motor_group_command_callback callback, void *userArgs);

int motor_group_set_motion_control_method(motor_group_t *motorGroup, motor_control_motion_control_method_t *args, uint32_t argSize, motor_group_command_callback callback, void *userArgs);
int motor_group_set_modulation_method(motor_group_t *motorGroup, motor_control_modulation_method_t *args, uint32_t argSize, motor_group_command_callback callback, void *userArgs);

// args should be size of motors in motor group
int motor_group_set_motion_targets(motor_group_t *motorGroup, float *args, uint32_t argSize, motor_group_command_callback callback, void *userArgs);

int motor_group_get_control_configs(motor_group_t *motorGroup, motor_group_command_callback callback, void *userArgs);

int motor_group_set_motor_timeout_config(motor_group_t *motorGroup, communication_timeout_config_packed_t *config, motor_group_command_callback callback, void *userArgs);
int motor_group_get_motor_timeout_config(motor_group_t *motorGroup, motor_group_command_callback callback, void *userArgs);

int motor_group_run_task(motor_group_t *motorGroup);

void motor_group_enable_heartbeat(motor_group_t *motorGroup);
void motor_group_disable_heartbeat(motor_group_t *motorGroup);

int motor_group_disable_power_on_disarm_lock(motor_group_t *motorGroup, motor_group_command_callback callback, void *userArgs);

#endif