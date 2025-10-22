#include "motion_driver.h"
#include <stddef.h>
#include <string.h>

int motion_driver_init(motion_driver_t *driver, uint8_t* args, uint32_t argSize)
{
	return driver->init(driver, args, argSize);
}

int motion_driver_deinit(motion_driver_t *driver)
{
	return driver->deinit(driver);
}

int motion_driver_arm(motion_driver_t *driver)
{
	return driver->arm(driver->driverPrivate);
}

int motion_driver_disarm(motion_driver_t *driver, motion_driver_disarm_reason_t reason)
{
	return driver->disarm(driver->driverPrivate, reason);
}

velocity_target_t motion_driver_get_velocity(motion_driver_t *driver)
{
	return driver->get_velocity_target(driver->driverPrivate);
}

int motion_driver_set_velocity(motion_driver_t *driver, velocity_target_t parameters)
{
	return driver->set_velocity_target(driver->driverPrivate, parameters);
}

orientation_target_t motion_driver_get_orientation(motion_driver_t *driver)
{
	return driver->get_orientation_target(driver->driverPrivate);
}

int motion_driver_set_orientation(motion_driver_t *driver, orientation_target_t parameters)
{
	return driver->set_orientation_target(driver->driverPrivate, parameters);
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

int motion_driver_run_task(motion_driver_t* driver)
{
	return driver->run_task(driver);
}

int motion_driver_process_command(motion_driver_t *driver, identifier_t identifier, buffer_iterator_t *args, command_finished_callback callback, void *userPtr)
{
	command_result_buffer_t *resultBuffer = (command_result_buffer_t *)get_available_buffer();
	if (!resultBuffer)
		return command_failed_buffer_allocation_failed;

	resultBuffer->command = identifier;
	resultBuffer->state = command_failed_unknown_command;

	union {
		velocity_target_t velocityTarget;
		orientation_target_t orientationTarget;
	} response;

	uint32_t responseSize = sizeof(command_result_buffer_t);

	switch (identifier)
	{
	case ARM_MOTION_DRIVER:
		resultBuffer->state = motion_driver_arm(driver);
		break;
	case DISARM_MOTION_DRIVER: {
		motion_driver_disarm_reason_t *reason = READ_BUFFER(args, motion_driver_disarm_reason_t);
		resultBuffer->state = motion_driver_disarm(driver, *reason);
		break;
	}
	case GET_VELOCITY_TARGET_MOTION_DRIVER: {
		*(velocity_target_t *)resultBuffer->args = motion_driver_get_velocity(driver);
		responseSize += sizeof(velocity_target_t);
		resultBuffer->state = command_ok;
		break;
	}
	case SET_VELOCITY_TARGET_MOTION_DRIVER: {
		velocity_target_t *paremeters = READ_BUFFER(args, velocity_target_t);
		resultBuffer->state = motion_driver_set_velocity(driver, *paremeters);
		break;
	}
	case GET_ORIENTATION_TARGET_MOTION_DRIVER: {
		*(orientation_target_t *)resultBuffer->args = motion_driver_get_orientation(driver);
		responseSize += sizeof(orientation_target_t);

		resultBuffer->state = command_ok;
		break;
	}
	case SET_ORIENTATION_TARGET_MOTION_DRIVER: {
		orientation_target_t *target = READ_BUFFER(args, orientation_target_t);

		resultBuffer->state = motion_driver_set_orientation(driver, *target);
		break;
	}

	// Atypical return path due to getting buffer_t
	case GET_MOTION_DRIVER_PARAMETER: {
		motion_driver_parameter_t *parameter = READ_BUFFER(args, motion_driver_parameter_t);
		buffer_t parameterData = motion_driver_get_parameter(driver, *parameter);

		resultBuffer->state = (parameterData.data) ? command_ok : command_failed_motion_driver_parameter_not_found;

		memcpy(resultBuffer->args, parameterData.data, parameterData.size);

		break;
	}
	case SET_MOTION_DRIVER_PARAMETER: {
		motion_driver_parameter_t *parameter = READ_BUFFER(args, motion_driver_parameter_t);

		resultBuffer->state = motion_driver_set_parameter(driver, *parameter, args);
		break;
	}
	case GET_MOTION_DRIVER_TIMEOUT_CONFIG:
	case SET_MOTION_DRIVER_TIMEOUT_CONFIG:
	
	default:
		resultBuffer->state = command_failed_unknown_command;
		break;
	}

	callback(resultBuffer, responseSize, userPtr);
	return command_ok;
}
