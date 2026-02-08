#include "motor_group.h"
#include "buffer.h"
#include "common/fixed_point.h"
#include "hardware/powman.h"
#include "motor_driver.h"

#include <assert.h>
#include <hardware/structs/interp.h>
#include <pico/types.h>
#include <stdint.h>
#include <string.h>

void motor_group_init(motor_group_t *group,
	motor_init_parameters_t *parameters,
	uint32_t motorCount,
	uint8_t *commandBuffer,
	uint32_t cmdBuffSize,
	motor_event_callback_t motorEventCallback,
	void *motorEventUserArgs)
{
	assert(motorCount);
	assert(commandBuffer);

	group->count = motorCount;

	const uint32_t commandBufferSize = MOTOR_GROUP_COMMAND_SIZE(motorCount);
	const uint32_t requiredSize = commandBufferSize * MOTOR_GROUP_COMMAND_FIFO_SIZE;
	assert(requiredSize == cmdBuffSize);

	group->heartbeatConfig = (motor_heartbeat_config_t){
		.enabled = false,
		.retries = 3,
		.periodMS = 100,
		.timeoutMS = 20,
	};

	group->timeoutConfig = (command_timeout_config_t){
		.syncwordTimeout = 8,
		.maxRetryCount = 3,
		.timeoutDuration = 50,
	};

	group->resultFinishedMask = 0;
	for (int i = 0; i < motorCount; i++)
	{
		group->resultFinishedMask |= 1 << i;
	}

	for (int i = 0; i < motorCount; i++)
	{
		init_motor(
			&group->motors[i],
			&parameters[i],
			&group->heartbeatConfig,
			&group->timeoutConfig,
			motorEventCallback,
			motorEventUserArgs);
	}

	group->commandFIFO.head = 0;
	group->commandFIFO.tail = 0;

	for (int i = 0; i < MOTOR_GROUP_COMMAND_FIFO_SIZE; i++)
	{
		group->commandFIFO.command[i] = (motor_group_command_result_t *)(commandBuffer + (i * commandBufferSize));
	}
}

void motor_group_command_finished_callback(command_result_buffer_t *response, uint32_t size, void *userPtr, uint32_t userData)
{
	motor_group_command_result_t *motorGroupCommand = (motor_group_command_result_t *)userPtr;
	motorGroupCommand->hasResults |= 1 << userData;
	motorGroupCommand->responses[userData] = response;
}

motor_group_command_result_t *get_motor_group_command(motor_group_t *group)
{
	uint_fast8_t index = MOTOR_GROUP_COMMAND_FIFO_MASK_INDEX(group->commandFIFO.tail);
	motor_group_command_result_t *result = group->commandFIFO.command[index];

	// Check if result is in use
	if (result->callback)
		return NULL;

	return result;
}

void reserve_motor_group_command(motor_group_t *group)
{
	++group->commandFIFO.tail;
}

int motor_group_send_command(motor_group_t *motorGroup, uint8_t commandID, const uint8_t *const args, uint32_t argSize, motor_group_command_callback callback, void *userPtr)
{
	// TODO reorganize
	motor_group_command_result_t *command = get_motor_group_command(motorGroup);
	if (!command)
		return command_failed_failed_to_allocate_command_group_response;

	uint64_t timeout = 0;

	const uint32_t motorCount = motorGroup->count;
	const uint32_t size = get_motor_argument_size(commandID);

	assert(size * motorCount == argSize);
	assert(callback);

	for (int i = 0; i < motorCount; i++)
	{
		if (motor_has_command_queued(&motorGroup->motors[i]))
			return command_failed_command_already_queued;
	}
	uint8_t *commandBuffers[MOTOR_GROUP_MAX_MOTORS];

	if (!reserve_buffers(commandBuffers, motorCount))
		return command_failed_buffer_allocation_failed;

	reserve_motor_group_command(motorGroup);
	for (int i = 0; i < motorCount; i++)
	{
		const uint8_t *const argPtr = args + i * size;

		write_packet(commandBuffers[i], commandID, argPtr, size);
	}

	*command = (motor_group_command_result_t){
		.hasResults = 0,
		.commandID = commandID,
		.callback = callback,
		.userPtr = userPtr,
	};

	for (int i = 0; i < motorCount; i++)
	{
		// TODO modify multi motor command
		queue_motor_command(&motorGroup->motors[i], commandBuffers[i], timeout, motor_group_command_finished_callback, command, i);
	}
	return command_ok;
}

int motor_group_arm(motor_group_t *motorGroup, motor_group_command_callback callback, void *userArgs)
{
	return motor_group_send_command(motorGroup, ARM_MOTOR_COMMAND, NULL, 0, callback, userArgs);
}

int motor_group_disarm(motor_group_t *motorGroup, motor_group_command_callback callback, void *userArgs)
{
	return motor_group_send_command(motorGroup, DISARM_MOTOR_COMMAND, NULL, 0, callback, userArgs);
}

int motor_group_set_motion_control_method(motor_group_t *motorGroup, motor_control_motion_control_method_t *args, uint32_t argSize, motor_group_command_callback callback, void *userArgs)
{
	assert(args);
	assert(argSize);
	return motor_group_send_command(motorGroup, SET_MOTION_METHOD_MOTOR_COMMAND, args, argSize, callback, userArgs);
}

int motor_group_set_modulation_method(motor_group_t *motorGroup, motor_control_modulation_method_t *args, uint32_t argSize, motor_group_command_callback callback, void *userArgs)
{
	assert(args);
	assert(argSize);
	return motor_group_send_command(motorGroup, SET_MODULATION_METHOD_MOTOR_COMMAND, args, argSize, callback, userArgs);
}

int motor_group_disable_power_on_disarm_lock(motor_group_t *motorGroup, motor_group_command_callback callback, void *userArgs)
{
	return motor_group_send_command(motorGroup, DISABLE_POWER_DISARM_LOCK_COMMAND,  NULL, 0, callback, userArgs);
}

// args should be size of motors in motor group
int motor_group_set_motion_targets(motor_group_t *motorGroup, float *args, uint32_t argSize, motor_group_command_callback callback, void *userArgs)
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

	return motor_group_send_command(motorGroup, SET_MOTOR_MOTION_TARGET_COMMAND, (uint8_t *)args, argSize, callback, userArgs);
}

int motor_group_get_control_configs(motor_group_t *motorGroup, motor_group_command_callback callback, void *userArgs)
{
	return motor_group_send_command(motorGroup, GET_MOTOR_CONTROL_CONFIG_COMMAND, NULL, 0, callback, userArgs);
}

int motor_group_set_motor_timeout_config(motor_group_t *motorGroup, communication_timeout_config_packed_t *config, motor_group_command_callback callback, void *userArgs)
{
	return motor_group_send_command(motorGroup, SET_MOTOR_TIMEOUT_CONFIG, (uint8_t *)config, sizeof(communication_timeout_config_packed_t) * motorGroup->count, callback, userArgs);
}

int motor_group_get_motor_timeout_config(motor_group_t *motorGroup, motor_group_command_callback callback, void *userArgs)
{
	return motor_group_send_command(motorGroup, SET_MOTOR_TIMEOUT_CONFIG, NULL, 0, callback, userArgs);
}

int motor_group_run_task(motor_group_t *motorGroup)
{
	for (int i = 0; i < motorGroup->count; i++)
	{
		motor_communication_task(&motorGroup->motors[i]);
	}

	if (motorGroup->commandFIFO.head != motorGroup->commandFIFO.tail)
	{
		uint32_t motorGroupIndex = MOTOR_GROUP_COMMAND_FIFO_MASK_INDEX(motorGroup->commandFIFO.head);
		motor_group_command_result_t *result = motorGroup->commandFIFO.command[motorGroupIndex];
		if (result->hasResults == motorGroup->resultFinishedMask)
		{
			motor_group_command_callback callback = result->callback;
			assert(callback);
			result->callback = NULL;

			callback(result, result->userPtr);
			motorGroup->commandFIFO.head++;
		}
	}

	return 0;
}

void motor_group_enable_heartbeat(motor_group_t *motorGroup)
{
	motorGroup->heartbeatConfig.enabled = true;
}

void motor_group_disable_heartbeat(motor_group_t *motorGroup)
{
	motorGroup->heartbeatConfig.enabled = false;
}