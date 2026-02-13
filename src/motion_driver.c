#include "motion_driver.h"
#include "command.h"
#include <stddef.h>
#include <string.h>
#include <assert.h>

int motion_driver_init(motion_driver_t *driver, uint8_t *args, uint32_t argSize)
{
	return driver->init(driver, args, argSize);
}

int motion_driver_deinit(motion_driver_t *driver)
{
	return driver->deinit(driver);
}

int motion_driver_arm(motion_driver_t *driver, command_callback_data_t *callbackData)
{
	return driver->arm(driver->driverPrivate, callbackData);
}

int motion_driver_disarm(motion_driver_t *driver, motion_driver_disarm_reason_t reason, command_callback_data_t *callbackData)
{
	return driver->disarm(driver->driverPrivate, reason, callbackData);
}

velocity_target_t motion_driver_get_velocity(motion_driver_t *driver)
{
	return driver->get_velocity_target(driver->driverPrivate);
}

int motion_driver_set_velocity(motion_driver_t *driver, velocity_target_t parameters, command_callback_data_t *callbackData)
{
	return driver->set_velocity_target(driver->driverPrivate, parameters, callbackData);
}

orientation_target_t motion_driver_get_orientation(motion_driver_t *driver)
{
	return driver->get_orientation_target(driver->driverPrivate);
}

int motion_driver_set_orientation(motion_driver_t *driver, orientation_target_t parameters, command_callback_data_t *callbackData)
{
	return driver->set_orientation_target(driver->driverPrivate, parameters, callbackData);
}

buffer_t motion_driver_get_parameter(motion_driver_t *driver, motion_driver_parameter_t identifier)
{
	return driver->get_parameter(driver->driverPrivate, identifier);
}

int motion_driver_set_parameter(motion_driver_t *driver, motion_driver_parameter_t identifier, buffer_iterator_t *parameter)
{
	return driver->set_parameter(driver->driverPrivate, identifier, parameter);
}

int motion_driver_get_capabilities(motion_driver_t *driver, motion_driver_capabilities_t *capabilities)
{
	*capabilities = driver->get_capabilities();
	return command_ok;
}

uint32_t motion_driver_get_error(motion_driver_t *driver, command_result_buffer_t *error, uint32_t maxErrorSize)
{
	return driver->get_error(driver->driverPrivate, error, maxErrorSize);
}

int motion_driver_clear_error(motion_driver_t *driver)
{
	return driver->clear_error(driver->driverPrivate);
}

int motion_driver_start_motor_initialization(motion_driver_t *driver, uint8_t force)
{
	return driver->start_motor_initialization(driver->driverPrivate, force);
}

motion_driver_state_t *motion_driver_get_mutable_state(motion_driver_t *driver)
{
	return driver->get_state(driver->driverPrivate);
}

const motion_driver_state_t *motion_driver_get_state(motion_driver_t *driver)
{
	return driver->get_state(driver->driverPrivate);
}

void motion_driver_set_command_timeout_config(motion_driver_t *driver, command_timeout_config_t *config)
{
	command_timeout_config_t *targetConfig = driver->get_command_timeout_config(driver->driverPrivate);
	*targetConfig = *config;
}

const command_timeout_config_t *motion_driver_get_command_timeout_config(motion_driver_t *driver)
{
	return driver->get_command_timeout_config(driver->driverPrivate);
}

void motion_driver_set_motor_heartbeat_config(motion_driver_t *driver, motor_heartbeat_config_packed_t *config)
{
	motor_heartbeat_config_t *targetConfig = driver->get_motor_heartbeat_config(driver->driverPrivate);
	targetConfig->retries = config->retries;
	targetConfig->periodMS = config->periodMS;
	targetConfig->timeoutMS = config->timeoutMS;
}

motor_heartbeat_config_packed_t motion_driver_get_motor_heartbeat_config(motion_driver_t *driver)
{
	motor_heartbeat_config_t *config = driver->get_motor_heartbeat_config(driver->driverPrivate);

	return (motor_heartbeat_config_packed_t){
		.retries = config->retries,
		.periodMS = config->periodMS,
		.timeoutMS = config->timeoutMS,
	};
}

motor_driver_t *motion_driver_get_motor(motion_driver_t *driver, uint8_t identifier)
{
	return driver->get_motor(driver, identifier);
}

int motion_driver_run_task(motion_driver_t *driver)
{
	return driver->run_task(driver);
}

int motion_driver_motor_command_passthrough(motion_driver_t *driver, buffer_iterator_t *args, command_callback_data_t *callbackData);

// A magic number to help check that the nested results is actually a pointer to a driver
#define MOTOR_ENABLE_PASSTHROUGH_MAGIC_NUMBER 123

void motion_driver_enable_motor_passthrough_callback(command_result_buffer_t *buffer, uint32_t size, void *usrPtr)
{
	command_callback_data_t *callbackData = (command_callback_data_t *)usrPtr;

	assert(callbackData->resultSize == MOTOR_ENABLE_PASSTHROUGH_MAGIC_NUMBER);
	motion_driver_t *driver = (motion_driver_t *)callbackData->results;
	motion_driver_state_t *driverState = motion_driver_get_mutable_state(driver);

	if (buffer->state == command_ok)
	{
		driverState->state = motion_driver_motor_passthrough_enabled;
	}

	callbackData->results = buffer;
	callbackData->resultSize = size;
	run_callback(callbackData);
}

/**
 * @brief Runs command using the motion driver
 *
 * @param driver Target motion driver
 * @param identifier Command identifier
 * @param args Arguments
 * @param callback Callback function, Cannot be null
 * @param userPtr Userpointer for callback function
 * @return int Result
 */
int motion_driver_process_command(motion_driver_t *driver, identifier_t identifier, buffer_iterator_t *args, command_finished_callback callback, void *userPtr)
{
	// In terms of responding this may not respond immediately
	command_callback_data_t *callbackData = NULL;
	int result = allocate_command_callback(&callbackData, callback, userPtr);
	if (result != command_ok)
		return result;

	command_result_buffer_t *resultBuffer = callbackData->results;

	resultBuffer->command = identifier;
	resultBuffer->state = command_failed_unknown_command;
	resultBuffer->argSize = 0;

	motion_driver_state_t *driverState = motion_driver_get_mutable_state(driver);

	if (driverState->state == motion_driver_motor_passthrough_enabled)
	{
		switch (identifier)
		{
			case ENABLE_MOTOR_COMMAND_PASSTHROUGH:
				resultBuffer->state = command_ok;
				break;
			case DISABLE_MOTOR_COMMAND_PASSTHROUGH:
				driverState->state = motion_driver_initializing;
				break;
			case MOTOR_PASSTHROUGH_COMMAND:
				return motion_driver_motor_command_passthrough(driver, args, callbackData);
			default:
				resultBuffer->state = command_failed_incorrect_passthrough_mode;
				break;
		}

		goto callback;
	}

	switch (identifier)
	{
	case ARM_MOTION_DRIVER:
		return motion_driver_arm(driver, callbackData);

	case DISARM_MOTION_DRIVER: {
		return motion_driver_disarm(driver, command_issued_motion_driver_disarm, callbackData);
	}
	case GET_VELOCITY_TARGET_MOTION_DRIVER: {
		velocity_target_t target = motion_driver_get_velocity(driver);
		command_result_copy_args(resultBuffer, &target, sizeof(target));

		resultBuffer->state = command_ok;
		break;
	}
	case SET_VELOCITY_TARGET_MOTION_DRIVER: {
		velocity_target_t *paremeters = READ_BUFFER(args, velocity_target_t);
		return motion_driver_set_velocity(driver, *paremeters, callbackData);
	}
	case GET_ORIENTATION_TARGET_MOTION_DRIVER: {
		orientation_target_t target = motion_driver_get_orientation(driver);
		command_result_copy_args(resultBuffer, &target, sizeof(target));

		resultBuffer->state = command_ok;
		break;
	}
	case SET_ORIENTATION_TARGET_MOTION_DRIVER: {
		orientation_target_t *target = READ_BUFFER(args, orientation_target_t);

		return motion_driver_set_orientation(driver, *target, callbackData);
	}

	// Atypical return path due to getting buffer_t
	case GET_MOTION_DRIVER_PARAMETER: {
		motion_driver_parameter_t *parameter = READ_BUFFER(args, motion_driver_parameter_t);
		buffer_t parameterData = motion_driver_get_parameter(driver, *parameter);

		if (parameterData.data)
		{
			command_result_copy_args(resultBuffer, parameterData.data, parameterData.size);
			resultBuffer->state = command_ok;
		}
		else
			resultBuffer->state = command_failed_motion_driver_parameter_not_found;

		break;
	}
	case SET_MOTION_DRIVER_PARAMETER: {
		motion_driver_parameter_t *parameter = READ_BUFFER(args, motion_driver_parameter_t);

		resultBuffer->state = motion_driver_set_parameter(driver, *parameter, args);
		break;
	}
	case GET_MOTION_DRIVER_TIMEOUT_CONFIG:
	case SET_MOTION_DRIVER_TIMEOUT_CONFIG:

	case GET_MOTION_DRIVER_ERROR: {
		resultBuffer->state = command_failed_no_error_to_get;
		// This is intentional motion driver's get error function copies error to buffer
		resultBuffer->argSize =
			motion_driver_get_error(driver,
									(command_result_buffer_t *)resultBuffer->args,
									BUFFER_MAX_SIZE - sizeof(command_result_buffer_t));

		if (resultBuffer->argSize)
		{
			resultBuffer->state = command_ok;
		}
		break;
	}
	case CLEAR_MOTION_DRIVER_ERROR:
		resultBuffer->state = motion_driver_clear_error(driver);
		break;

		// TODO add check for if motor is initialized and option to force initialization
	case REINITIALIZE_MOTOR_MOTION_DRIVER: {
		uint8_t *force = READ_BUFFER(args, uint8_t);
		resultBuffer->state = motion_driver_start_motor_initialization(driver, *force);
		break;
	}

	case GET_MOTION_DRIVER_STATE: {
		command_result_copy_args(resultBuffer, driverState, sizeof(motion_driver_state_t));

		resultBuffer->state = command_ok;
		break;
	}

	case SET_MOTION_DRIVER_COMMAND_TIMEOUT_CONFIG: {
		command_timeout_config_t *commandTimeout = READ_BUFFER(args, command_timeout_config_t);
		motion_driver_set_command_timeout_config(driver, commandTimeout);
		break;
	}

	case GET_MOTION_DRIVER_COMMAND_TIMEOUT_CONFIG: {
		const command_timeout_config_t *timeoutConfig = motion_driver_get_command_timeout_config(driver);
		command_result_copy_args(resultBuffer, timeoutConfig, sizeof(command_timeout_config_t));

		resultBuffer->state = command_ok;
		break;
	}

	case SET_MOTION_DRIVER_MOTOR_HEARTBEAT_CONFIG: {
		motor_heartbeat_config_packed_t *commandTimeout = READ_BUFFER(args, motor_heartbeat_config_packed_t);
		motion_driver_set_motor_heartbeat_config(driver, commandTimeout);
		break;
	}
	case GET_MOTION_DRIVER_MOTOR_HEARTBEAT_CONFIG: {
		motor_heartbeat_config_packed_t timeoutConfig = motion_driver_get_motor_heartbeat_config(driver);
		command_result_copy_args(resultBuffer, &timeoutConfig, sizeof(command_timeout_config_t));

		resultBuffer->state = command_ok;
		break;
	}
	case ENABLE_MOTOR_COMMAND_PASSTHROUGH: {
		command_callback_data_t *passthroughEnableCallback = reserve_callback_slot();
		if (!passthroughEnableCallback)
		{
			resultBuffer->state = command_failed_failed_to_reserve_callback_slot;
			goto callback;
		}
		*passthroughEnableCallback =
			(command_callback_data_t){
				.callback = motion_driver_enable_motor_passthrough_callback,
				.results = callbackData->results,
				.resultSize = callbackData->resultSize,
				.userPtr = callbackData,
			};

		// This is dumb, but it's the simplest solution I can think of
		callbackData->results = (command_result_buffer_t *)driver;
		callbackData->resultSize = MOTOR_ENABLE_PASSTHROUGH_MAGIC_NUMBER;

		return motion_driver_disarm(driver, communication_timeout_motion_driver_disarm, passthroughEnableCallback);
	}
	break;
	case DISABLE_MOTOR_COMMAND_PASSTHROUGH:
		resultBuffer->state = command_ok;
		// Do nothing
		break;
	case MOTOR_PASSTHROUGH_COMMAND:
		resultBuffer->state = command_failed_incorrect_passthrough_mode;
		break;
	case MOTION_DRIVER_KEEP_ALIVE_COMMAND:
		resultBuffer->state = command_ok;
		break;
	default:
		resultBuffer->state = command_failed_unknown_command;
		break;
	}

callback:
	callbackData->resultSize = sizeof(command_result_buffer_t) + resultBuffer->argSize;
	run_callback(callbackData);

	return command_ok;
}

struct motor_passthrough_command_args
{
	uint8_t motorID;
	uint8_t args[];
};

typedef struct motor_passthrough_command_args motor_passthrough_command_args_t;

void motor_passthrough_command_callback(command_result_buffer_t *response, uint32_t size, void *userPtr, uint32_t userData)
{
	command_callback_data_t *callbackData = (command_callback_data_t *)(userPtr);
	command_result_buffer_t *resultBuffer = callbackData->results;

	if (resultBuffer->argSize)
	{
		motor_passthrough_command_args_t *passthroughArgs = (motor_passthrough_command_args_t *)resultBuffer->args;
		const uint32_t totalArgSize = resultBuffer->argSize + size;

		if (totalArgSize + 3 < 64)
		{
			resultBuffer->state = response->state;
			memcpy(passthroughArgs->args, response, size);

			resultBuffer->argSize = totalArgSize;
		}
		else
		{
			passthroughArgs->args[0] = response->command;
			passthroughArgs->args[1] = response->state;

			resultBuffer->argSize += 2;

			resultBuffer->state = command_failed_result_would_overflow;
		}

		callbackData->resultSize += resultBuffer->argSize;
	}
	deref_buffer((uint8_t *)response);
	run_callback(callbackData);
}

uint32_t get_motor_timeout(uint8_t command)
{
	switch (command)
	{
		// flash read write commands
	case SAVE_MOTOR_PARAMETERS:
		return 100;
	case LOAD_MOTOR_PARAMETERS:
		return 100;
	case CLEAR_MOTOR_PARAMETERS:
		return 200;
	default:
		return 0;
	}
}

int motion_driver_motor_command_passthrough(motion_driver_t *driver, buffer_iterator_t *args, command_callback_data_t *callbackData)
{
	command_result_buffer_t *resultBuffer = callbackData->results;
	resultBuffer->command = MOTOR_PASSTHROUGH_COMMAND;
	callbackData->resultSize = 3;

	uint8_t *motorID = READ_BUFFER(args, uint8_t);
	if (!motorID)
	{
		resultBuffer->state = command_failed_argument_missing;
		resultBuffer->argSize = 0;

		goto callback;
	}

	((motor_passthrough_command_args_t *)resultBuffer->args)->motorID = *motorID;
	resultBuffer->argSize = 1;

	motor_driver_t *motor = motion_driver_get_motor(driver, *motorID);

	if (motor)
	{
		uint8_t *commandStart = args->itt;
		motor_command_packet_t *commandPacket = READ_BUFFER(args, motor_command_packet_t);

		if (commandPacket->syncword != MOTOR_PACKET_SYNCWORD)
		{
			resultBuffer->state = command_failed_passthrough_missing_syncword;
			goto callback;
		}

		uint32_t packetSize = (args->end - commandStart);
		uint32_t temp = commandPacket->size + 4;
		if (temp != packetSize)
		{
			resultBuffer->state = command_failed_passthrough_size_incorrect;
			goto callback;
		}

		uint32_t timeout = get_motor_timeout(commandPacket->commandId);

		ref_buffer(commandStart);
		queue_motor_command(motor, commandStart, timeout, motor_passthrough_command_callback, callbackData, 0);
		return command_ok;
	}
	else
	{
		resultBuffer->state = command_failed_invalid_identifier;
	}
	uint8_t state = resultBuffer->state;

callback:

	callbackData->resultSize += resultBuffer->argSize;
	run_callback(callbackData);
	return state;
}
