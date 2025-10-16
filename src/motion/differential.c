#include "motion/differental.h"
#include "motion_driver.h"
#include "motor_driver.h"
#include "robot_hardware/interface.h"
#include <assert.h>

const motion_driver_capabilities_t differentialDriverCapabilities =
	{
		.hasOrientationControl = 0,
		.hasVelocityControl = 1,
};

differential_driver_t differentialDriver;

int differential_driver_send_velocity_commands()
{
	float linearVelocity = differentialDriver.velocityTarget.linear;
	float rotationalVelocity = differentialDriver.velocityTarget.rotational;
	// Originally modified from
	// https://github.com/ROBOTIS-GIT/OpenCR/blob/master/arduino/opencr_arduino/opencr/libraries/turtlebot3/src/turtlebot3/turtlebot3_motor_driver.cpp
	float rotationalAdjustment = rotationalVelocity * (differentialDriver.wheelSeparation / 2);

	float leftVelocity = (linearVelocity - rotationalAdjustment) / differentialDriver.wheelCircumference;
	float rightVelocity = -(linearVelocity + rotationalAdjustment) / differentialDriver.wheelCircumference;

	// motor_set_velocity(differentialDriver.leftMotor, leftVelocity);
	// motor_set_velocity(differentialDriver.rightMotor, rightVelocity);
}

int differential_driver_arm(void *ptr)
{
	assert(ptr == NULL);
	differentialDriver.isArmed = armed_motion_driver;

	// arm_motor(differentialDriver.leftMotor);
	// arm_motor(differentialDriver.rightMotor);
}

int differential_driver_disarm(void *ptr, motion_driver_disarm_reason_t disarmedReason)
{
	assert(ptr == NULL);
	differentialDriver.isArmed = disarmed_motion_driver;
	differentialDriver.disarmReason = disarmedReason;

	// disarm_motor(differentialDriver.leftMotor);
	// disarm_motor(differentialDriver.rightMotor);
	return command_ok;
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

int differential_driver_set_velocity_target(void *ptr, velocity_target_t parameters)
{
	assert(ptr == NULL);

	differential_velocity_target_t target = {
		.linear = parameters.linearVelocity.x,
		.rotational = parameters.rotationalVelocity.z,
	};

	differentialDriver.velocityTarget = target;

	differential_driver_send_velocity_commands();

	return command_ok;
}

orientation_target_t differential_driver_get_orientation_target(void *ptr)
{
	orientation_target_t orientation = {
		{0, 0, 0},
		{0, 0, 0}};

	return orientation;
}
int differential_driver_set_orientation_target(void *ptr, orientation_target_t parameters)
{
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

void differential_driver_task(void *ptr)
{
	// differentialDriver.isArmed
}

int differential_driver_init(void *ptr, buffer_t configBuffer)
{
	differential_velocity_target_t velocityTarget =
		{
			0.0f, 0.0f};

	differentialDriver.isArmed = disarmed_motion_driver;
	differentialDriver.velocityTarget = velocityTarget;

	if (configBuffer.size == sizeof(differential_driver_config_t))
	{
		differential_driver_config_t *config = (differential_driver_config_t *)configBuffer.data;

		uint8_t motorsValid = 0;

		motorsValid = is_motor_identifier_valid(config->leftMotor);
		motorsValid |= (is_motor_identifier_valid(config->rightMotor) << 1);

		if (motorsValid != 0x3)
		{
			differentialDriver.wheelSeparation = config->wheelSeparation;
			differentialDriver.wheelCircumference = config->wheelCircumference;
			differentialDriver.leftMotor = config->leftMotor;
			differentialDriver.rightMotor = config->rightMotor;
		}
		else
		{
			uint8_t errorDetails[2] = {invalid_motor_identifier, motorsValid};

			report_error(failed_to_initialize_motion_driver, errorDetails, sizeof(errorDetails));
			return -1;
		}
	}
	return -1;
};

motion_driver_t const differentialMotionDriver = {
	.arm = differential_driver_arm,
	.disarm = differential_driver_disarm,

	.get_velocity_target = differential_driver_get_velocity_target,
	.set_velocity_target = differential_driver_set_velocity_target,

	.get_orientation_target = differential_driver_get_orientation_target,
	.set_orientation_target = differential_driver_set_orientation_target,

	.get_parameter = differential_driver_get_parameter,
	.set_parameter = differential_driver_set_parameter,

	.get_capabilities = differential_driver_get_capabilities,

	// void* driverPrivate;
	.driverPrivate = NULL,
};
