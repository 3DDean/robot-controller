#include "motion_driver.h"
#include <stddef.h>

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

int motion_driver_process_command(motion_driver_t *driver, command_data_t cmdData, identifier_t identifier, buffer_iterator_t *args)
{
	int result = command_failed_unknown_command;

	union {
		velocity_target_t velocityTarget;
		orientation_target_t orientationTarget;
	} response;

	uint32_t responseSize = 0;

	switch (identifier)
	{
	case arm_motion_controller:
		result = motion_driver_arm(driver);
		break;
	case disarm_motion_controller: {
		motion_driver_disarm_reason_t *reason = READ_BUFFER(args, motion_driver_disarm_reason_t);
		result = motion_driver_disarm(driver, *reason);
		break;
	}
	case get_motion_controller_velocity_target: {
		response.velocityTarget = motion_driver_get_velocity(driver);

		result = command_ok;
		break;
	}
	case set_motion_controller_velocity_target: {
		velocity_target_t *paremeters = READ_BUFFER(args, velocity_target_t);
		result = motion_driver_set_velocity(driver, *paremeters);
		break;
	}
	case get_motion_controller_orientation_target: {
		response.orientationTarget = motion_driver_get_orientation(driver);

		result = command_ok;
		break;
	}
	case set_motion_controller_orientation_target: {
		orientation_target_t *target = READ_BUFFER(args, orientation_target_t);

		result = motion_driver_set_orientation(driver, *target);
		break;
	}

	// Atypical return path due to getting buffer_t
	case get_motion_controller_parameter: {
		motion_driver_parameter_t *parameter = READ_BUFFER(args, motion_driver_parameter_t);
		buffer_t parameterData = motion_driver_get_parameter(driver, *parameter);

		result = (parameterData.data) ? command_ok : command_failed_motion_driver_parameter_not_found;
		report_command_result(cmdData, identifier, result, parameterData.data, parameterData.size);

		return command_ok;
	}
	case set_motion_controller_parameter: {
		motion_driver_parameter_t *parameter = READ_BUFFER(args, motion_driver_parameter_t);

		result = motion_driver_set_parameter(driver, *parameter, args);
		break;
	}
	default:
		result = command_failed_unknown_command;
		break;
	}

	report_command_result(cmdData, identifier, result, (uint8_t *)&response, responseSize);
	// Return command_ok so command stack doesn't send a second response
	return command_ok;
}
