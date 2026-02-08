#include "motion/differental.h"
#include "motion_driver.h"
#include "motor_driver.h"

#include "hardware/powman.h"
#include "robot_hardware/motion_interface.h"
#include <assert.h>
#include <string.h>

const motion_driver_capabilities_t differentialDriverCapabilities =
	{
		.hasOrientationControl = 0,
		.hasVelocityControl = 1,
};

differential_driver_t differentialDriver;

uint8_t motorReceivingBuffer[MOTOR_COUNT][MOTOR_RECEIVING_BUFFER_SIZE] __attribute__((aligned(MOTOR_RECEIVING_BUFFER_SIZE)));

int motors_in_velocity_control_mode()
{
	return differentialDriver.motors[0].motionMethod == velocity_motor_control_motion_control_method &&
		   differentialDriver.motors[1].motionMethod == velocity_motor_control_motion_control_method;
}

int motors_velocity_equals_zero()
{
	return differentialDriver.motors[0].setPoint != 0 && differentialDriver.motors[1].setPoint != 0;
}

void differential_driver_motor_group_callback(motor_group_command_result_t *result, void *userArgs);

void differential_driver_motor_event_callback(motor_driver_t *driver, motor_event_enum event, void *userData);

// Forward declare disarm so that arm motor callback can attempt to disarm motor
int differential_driver_disarm(void *ptr, motion_driver_disarm_reason_t disarmedReason, command_callback_data_t *callbackData);

void differential_driver_motor_initialize_callback(command_result_buffer_t *results, uint32_t size, void *usrPtr)
{
	command_callback_data_t *callbackSlot = NULL;
	motor_initialization_stage_t initializationState = (motor_initialization_stage_t)usrPtr;

	// command_callback_data_t *callbackData = (command_callback_data_t *)userArgs;
	// command_result_buffer_t *resultBuffer = NULL;
	if (results->state != command_ok)
	{
		if (differentialDriver.motorInitializationError)
			deref_buffer((uint8_t *)differentialDriver.motorInitializationError);

		differentialDriver.motorInitializationError = results;
		differentialDriver.motionState.state = motion_driver_failure;
		return;
	}
	else
	{
		if (initializationState == finished_motor_initialization_stage)
		{
			differentialDriver.motionState.state = motion_driver_ready;
			motor_group_enable_heartbeat(&differentialDriver.motorGroup);

			deref_buffer((uint8_t *)results);

			return;
		}
	}

	int result = allocate_command_callback(&callbackSlot, differential_driver_motor_initialize_callback, NULL);

	if (result == command_ok)
	{
		switch (initializationState)
		{
		case disarming_motor_motor_initialization_stage: {
			set_command_callback_userargs(callbackSlot, (void *)zeroing_velocity_motor_initialization_stage);
			results->command = zeroing_velocity_motor_initialization_stage;

			float zeroVelocity[DIFFERENTIAL_MOTOR_COUNT] = {
				0.0f,
				0.0f};

			result = motor_group_set_motion_targets(&differentialDriver.motorGroup, zeroVelocity, sizeof(zeroVelocity), differential_driver_motor_group_callback, callbackSlot);
			break;
		}

		case zeroing_velocity_motor_initialization_stage: {
			set_command_callback_userargs(callbackSlot, (void *)setting_motion_control_mode_initialization_stage);
			results->command = setting_motion_control_mode_initialization_stage;

			motor_control_motion_control_method_t motionMethods[DIFFERENTIAL_MOTOR_COUNT] = {
				velocity_motor_control_motion_control_method,
				velocity_motor_control_motion_control_method};

			result = motor_group_set_motion_control_method(&differentialDriver.motorGroup, motionMethods, sizeof(motionMethods), differential_driver_motor_group_callback, callbackSlot);

			break;
		}

		case setting_motion_control_mode_initialization_stage: {
			set_command_callback_userargs(callbackSlot, (void *)disabling_sticky_bit);
			results->command = disabling_sticky_bit;

			result = motor_group_disable_power_on_disarm_lock(&differentialDriver.motorGroup, differential_driver_motor_group_callback, callbackSlot);
			// Set motor to ready
			// set_command_callback_userargs(callbackSlot, (void *)setting_motion_control_mode_initialization_stage);
			break;
		}
		case disabling_sticky_bit: {
			break;
		}
		}
	}

	if (result != command_ok)
	{
		// Failure to initialize comms
		// Write error details to error tracker
		differentialDriver.motionState.state = motion_driver_failure;
		results->command = initializationState;
		results->state = result;
		// results->args[0] = (uint8_t)initializationState;
	}
	else
	{
		deref_buffer((uint8_t *)results);
	}
}

int differential_driver_initialize_motors()
{
	motor_group_disable_heartbeat(&differentialDriver.motorGroup);
	differentialDriver.motionState.state = motion_driver_initializing;
	command_callback_data_t *callbackSlot = NULL;

	// Allocate buffer in case we get an error durring initialization
	if (!differentialDriver.motorInitializationError)
	{
		command_result_buffer_t *errorBuffer = (command_result_buffer_t *)get_available_buffer();
		if (!errorBuffer)
			return command_failed_buffer_allocation_failed;
		differentialDriver.motorInitializationError = errorBuffer;
	}

	int result = allocate_command_callback(&callbackSlot, differential_driver_motor_initialize_callback, (void *)disarming_motor_motor_initialization_stage);
	if (result != command_ok)
	{
		differentialDriver.motionState.state = motion_driver_failure;
		return result;
	}

	return differential_driver_disarm(NULL, motor_communication_initialization_motion_disarm, callbackSlot);
}

int process_motor_group_results(motor_group_command_result_t *result, command_result_buffer_t *consolidationBuffer)
{
	bool disarmMotor = false;
	int state = command_ok;

	uint8_t argSize = 0;
	uint8_t *nextArgs = &consolidationBuffer->args[DIFFERENTIAL_MOTOR_COUNT];
	uint8_t *bufferEnd = (uint8_t *)&consolidationBuffer + 64;
	for (int i = 0; i < DIFFERENTIAL_MOTOR_COUNT; i++)
	{
		command_result_buffer_t *response = result->responses[i];
		uint8_t commandState = response->state;

		if (consolidationBuffer)
		{
			consolidationBuffer->args[i] = commandState;
			uint8_t *tempPtr = nextArgs + response->argSize;
			if (tempPtr <= bufferEnd)
			{
				memcpy(nextArgs, response->args, response->argSize);
				consolidationBuffer->argSize += response->argSize;
				nextArgs += response->argSize;
				argSize += response->argSize;
			}
			else
			{
				// Would overflow
			}
		}

		if (commandState != command_ok)
		{
			state = command_failed_motion_driver_motor_error;
			disarmMotor = true;
		}

		deref_buffer((uint8_t *)result->responses[i]);
	}

	if (consolidationBuffer)
	{
		consolidationBuffer->state = state;
		consolidationBuffer->argSize = argSize + DIFFERENTIAL_MOTOR_COUNT;
	}

	return state;
}

void differential_driver_arm_motor_group_callback(motor_group_command_result_t *results, void *userArgs)
{
	command_callback_data_t *callbackData = (command_callback_data_t *)userArgs;
	command_result_buffer_t *resultBuffer = NULL;
	if (callbackData)
	{
		resultBuffer = callbackData->results;
	}
	int result = process_motor_group_results(results, resultBuffer);

	if (result == command_ok)
	{
		differentialDriver.motionState.isArmed = armed_motion_driver;
	}
	else
	{
		differential_driver_disarm(NULL, command_error_motor_disarm, NULL);
	}
	if (userArgs)
	{
		callbackData->resultSize = resultBuffer->argSize + sizeof(command_result_buffer_t);
		run_callback(callbackData);
	}
}

int differential_driver_arm(void *ptr, command_callback_data_t *callbackData)
{
	assert(ptr == NULL);

	int result;
	if (!motors_in_velocity_control_mode())
	{
		result = command_failed_incorrect_motion_mode;
		goto callback_check;
	}

	result = motor_group_arm(&differentialDriver.motorGroup, differential_driver_arm_motor_group_callback, callbackData);
	if (result == command_ok)
	{
		differentialDriver.motionState.isArmed = armed_motion_driver;
		return result;
	}

callback_check:
	if (callbackData)
		run_callback_with_args(callbackData, result, NULL, 0);

	return result;
}

void differential_driver_disarm_motor_group_callback(motor_group_command_result_t *results, void *userArgs)
{
	command_callback_data_t *callbackData = (command_callback_data_t *)userArgs;
	command_result_buffer_t *resultBuffer = NULL;
	if (callbackData)
	{
		resultBuffer = callbackData->results;
	}

	int result = process_motor_group_results(results, resultBuffer);
	differentialDriver.motionState.isArmed = disarmed_motion_driver;

	if (result != command_ok)
		differentialDriver.motionState.disarmReason = motor_disarm_command_failed_motion_disarm;

	if (userArgs)
	{
		callbackData->resultSize = resultBuffer->argSize + sizeof(command_result_buffer_t);
		run_callback(callbackData);
	}
}

int differential_driver_disarm(void *ptr, motion_driver_disarm_reason_t disarmedReason, command_callback_data_t *callbackData)
{
	assert(ptr == NULL);
	int result = command_ok;

	differentialDriver.motionState.disarmReason = disarmedReason;

	result = motor_group_disarm(&differentialDriver.motorGroup, differential_driver_disarm_motor_group_callback, callbackData);

	if (callbackData && result != command_ok)
		run_callback_with_args(callbackData, result, NULL, 0);

	return result;
}

velocity_target_t differential_driver_get_velocity_target(void *ptr)
{
	assert(ptr == NULL);
	velocity_target_t target = {
		{
			.x = differentialDriver.velocityTarget.linear,
			.y = 0,
			.z = 0,
		},
		{
			.x = 0,
			.y = 0,
			.z = differentialDriver.velocityTarget.rotational,
		}};
	return target;
}

int differential_driver_set_velocity_target(void *ptr, velocity_target_t parameters, command_callback_data_t *callbackData)
{
	assert(ptr == NULL);

	differential_velocity_target_t target = {
		.linear = parameters.linearVelocity.x,
		.rotational = parameters.rotationalVelocity.z,
	};

	// This probably shouldn't be assigned here as on an error target velocity isn't set
	differentialDriver.velocityTarget = target;

	float linearVelocity = parameters.linearVelocity.x;
	float rotationalVelocity = parameters.rotationalVelocity.z;
	// Originally modified from
	// https://github.com/ROBOTIS-GIT/OpenCR/blob/master/arduino/opencr_arduino/opencr/libraries/turtlebot3/src/turtlebot3/turtlebot3_motor_driver.cpp
	float rotationalAdjustment = rotationalVelocity * (differentialDriver.wheelSeparation / 2);

	float velocities[DIFFERENTIAL_MOTOR_COUNT] = {
		(linearVelocity - rotationalAdjustment) / differentialDriver.wheelCircumference,
		-(linearVelocity + rotationalAdjustment) / differentialDriver.wheelCircumference};

	int result = motor_group_set_motion_targets(&differentialDriver.motorGroup, velocities, sizeof(velocities), differential_driver_motor_group_callback, callbackData);
	if (result != command_ok)
	{
		if (callbackData)
			run_callback_with_args(callbackData, result, NULL, 0);
	}

	return result;
}

orientation_target_t differential_driver_get_orientation_target(void *ptr)
{
	orientation_target_t orientation = {
		{0, 0, 0},
		{0, 0, 0}};

	return orientation;
}
int differential_driver_set_orientation_target(void *ptr, orientation_target_t parameters, command_callback_data_t *callbackData)
{
	if (callbackData)
		run_callback_with_args(callbackData, command_failed_capability_missing, NULL, 0);

	return command_failed_capability_missing;
}

buffer_t differential_driver_paremeter_lookup(differential_driver_t *driver, differential_motion_driver_parameters_t identifier)
{
	buffer_t data = {.size = 0, .data = NULL};

	switch (identifier)
	{
	case wheel_separation_differential_driver_config_parameter:
		data.data = (uint8_t *)&differentialDriver.wheelSeparation;
		data.size = sizeof(differentialDriver.wheelSeparation);
		break;
	case wheel_circumference_differential_driver_config_parameter:
		data.data = (uint8_t *)&differentialDriver.wheelSeparation;
		data.size = sizeof(differentialDriver.wheelSeparation);
		break;
	}
	return data;
}

// I don't like this implementation
buffer_t differential_driver_get_parameter(void *ptr, motion_driver_parameter_t identifier)
{
	assert(ptr == NULL);

	return differential_driver_paremeter_lookup(&differentialDriver, identifier);
}

int differential_driver_set_parameter(void *ptr, motion_driver_parameter_t identifier, buffer_iterator_t *parameter)
{
	assert(ptr == NULL);
	buffer_t parameterData = differential_driver_paremeter_lookup(&differentialDriver, identifier);
	uint32_t iteratorSize = iterator_remaining(parameter);

	if (parameterData.size <= iteratorSize)
	{
		memcpy(parameter->itt, parameterData.data, parameterData.size);
		parameter->itt += parameterData.size;
		return command_ok;
	}

	return command_failed_motion_driver_parameter_not_found;
};

motion_driver_capabilities_t differential_driver_get_capabilities(motion_driver_t *driver)
{
	return differentialDriverCapabilities;
}

void report_error(uint32_t errorNum, uint8_t *details, uint32_t detailSize)
{
}

int differential_driver_init(void *ptr, uint8_t *args, uint32_t argSize)
{
	differential_velocity_target_t velocityTarget =
		{
			0.0f, 0.0f};

	differentialDriver.motionState.isArmed = disarmed_motion_driver;
	differentialDriver.velocityTarget = velocityTarget;
	differentialDriver.motionState.state = motion_driver_initializing;

	motor_init_parameters_t motorInitParams[DIFFERENTIAL_MOTOR_COUNT] =
		{
			{
				.uartInstance = get_uart_instance(0),
				.receivingBuffer = motorReceivingBuffer[0],
			},
			{
				.uartInstance = get_uart_instance(1),
				.receivingBuffer = motorReceivingBuffer[1],
			},
		};

	motor_group_init(&differentialDriver.motorGroup,
					 motorInitParams, DIFFERENTIAL_MOTOR_COUNT,
					 differentialDriver.motorGroupCmdBuffer,
					 sizeof(differentialDriver.motorGroupCmdBuffer),
					 differential_driver_motor_event_callback,
					 NULL);

	if (argSize == sizeof(differential_driver_config_t))
	{
		differential_driver_config_t *config = (differential_driver_config_t *)args;

		differentialDriver.wheelSeparation = config->wheelSeparation;
		differentialDriver.wheelCircumference = config->wheelCircumference;
		motor_group_enable_heartbeat(&differentialDriver.motorGroup);

		int result = differential_driver_initialize_motors();

		return result;
	}

	differentialDriver.motors[0].setPoint = 0.001f;
	differentialDriver.motors[1].setPoint = 0.001f;

	return -1;
};

int differential_driver_deinit(void *driver)
{
}

void differential_driver_motor_group_callback(motor_group_command_result_t *results, void *userArgs)
{
	command_callback_data_t *callbackData = (command_callback_data_t *)userArgs;
	command_result_buffer_t *resultBuffer = NULL;
	if (callbackData)
	{
		resultBuffer = callbackData->results;
	}
	int result = process_motor_group_results(results, resultBuffer);

	if (result != command_ok)
		differential_driver_disarm(NULL, command_error_motor_disarm, NULL);

	if (userArgs)
	{
		callbackData->resultSize = resultBuffer->argSize + sizeof(command_result_buffer_t);
		run_callback(callbackData);
	}
}

// uint32_t connectionLostCount;
uint64_t timeoutStartTime;
void differential_driver_motor_event_callback(motor_driver_t *driver, motor_event_enum event, void *userData)
{
	uint64_t currentTime = powman_timer_get_ms();

	uint64_t timeDifference = currentTime - timeoutStartTime;

	// The way you do this is with stuff and things
	switch (event)
	{
	case motor_arm_lock_active:
		differential_driver_initialize_motors();
		break;
	case connection_established_event:
		differentialDriver.motionState.state = motion_driver_awaiting_initializing;
		// motor_group_set_heartbeat_period(&differentialDriver.motorGroup, 100, 3);
		break;
	case connection_lost_event:
		differential_driver_disarm(NULL, heartbeat_failure_motion_driver_disarm, NULL);
		// motor_group_set_heartbeat_period(&differentialDriver.motorGroup, 100, 2);
		differentialDriver.motionState.state = motion_driver_motor_timeout;
		break;
	case connection_lost_repeat_event:
		// if (timeDifference > 500)
		// {
		// 	motor_group_set_heartbeat_period(&differentialDriver.motorGroup, 250, 1);
		// }
		// else if (timeDifference > 2000)
		// {
		// 	motor_group_set_heartbeat_period(&differentialDriver.motorGroup, 500, 1);
		// }
		break;
	}
}

int differential_driver_run_task(void *driver)
{
	int motorGroupTaskResult = motor_group_run_task(&differentialDriver.motorGroup);

	return motorGroupTaskResult;
}

uint32_t differential_driver_get_error(void *driver, command_result_buffer_t *error, uint32_t maxErrorSize)
{
	if (differentialDriver.motorInitializationError)
	{
		// Add DIFFERENTIAL_MOTOR_COUNT because motor status is tacked on at the end
		uint32_t errorSize = differentialDriver.motorInitializationError->argSize + sizeof(command_result_buffer_t) + DIFFERENTIAL_MOTOR_COUNT;

		memcpy(error, differentialDriver.motorInitializationError, errorSize);
		return errorSize;
	}

	return 0;
}

int differential_driver_clear_error(void *driver)
{
	if (differentialDriver.motorInitializationError)
	{
		deref_buffer((uint8_t *)differentialDriver.motorInitializationError);
		differentialDriver.motorInitializationError = NULL;
		return command_ok;
	}
	return command_failed_no_error_to_clear;
}

// TODO figure out how to notify host system that initialization has finished
int differential_driver_start_motor_initialization(void *driver, uint8_t force)
{
	if (force || differentialDriver.motionState.state == motion_driver_failure)
	{
		if (differentialDriver.motorInitializationError)
			return command_failed_previous_error_not_cleared;

		// I don't know if there would be any benefit in making this more specific
		differentialDriver.motionState.state = motion_driver_initializing;
		return differential_driver_initialize_motors();
	}

	return command_failed_motor_already_initialized;
}

motion_driver_state_t *differential_driver_get_state(void *driver)
{
	return &differentialDriver.motionState;
}

command_timeout_config_t *differential_driver_get_command_timeout_config(void *driver)
{
	return &differentialDriver.motorGroup.timeoutConfig;
}

motor_heartbeat_config_t *differential_driver_get_motor_heartbeat_config(void *driver)
{
	return &differentialDriver.motorGroup.heartbeatConfig;
}

motor_driver_t *differential_driver_get_motor(void *driver, uint32_t index)
{
	if (index < 2)
		return &differentialDriver.motors[index];
	return NULL;
}

motion_driver_t differentialMotionDriver = {
	.init = differential_driver_init,
	.deinit = differential_driver_deinit,
	.arm = differential_driver_arm,
	.disarm = differential_driver_disarm,

	.get_velocity_target = differential_driver_get_velocity_target,
	.set_velocity_target = differential_driver_set_velocity_target,

	.get_orientation_target = differential_driver_get_orientation_target,
	.set_orientation_target = differential_driver_set_orientation_target,

	.get_parameter = differential_driver_get_parameter,
	.set_parameter = differential_driver_set_parameter,

	.get_capabilities = differential_driver_get_capabilities,

	.run_task = differential_driver_run_task,

	.get_error = differential_driver_get_error,
	.clear_error = differential_driver_clear_error,
	.start_motor_initialization = differential_driver_start_motor_initialization,
	.get_state = differential_driver_get_state,

	.get_command_timeout_config = differential_driver_get_command_timeout_config,
	.get_motor_heartbeat_config = differential_driver_get_motor_heartbeat_config,
	.get_motor = differential_driver_get_motor,

	// void* driverPrivate;
	.driverPrivate = NULL,
};

motion_driver_t *get_differential_driver()
{
	return &differentialMotionDriver;
}