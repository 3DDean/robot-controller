#include "robot_hardware.hpp"

motor_hardware::motor_hardware()
{
}

motor_hardware::motor_hardware(usb_device_handle &&handle)
	: deviceHandle(std::move(handle))
{
	// if()
	deviceHandle.reset();
	// deviceHandle.set_auto_detach_kernel_driver(1);

	// Calling device configuration breaks things
	//  deviceHandle.set_configuration(0);
	deviceHandle.claim_interface(0);
}

// TODO add imu sensor readings
// TODO Add commands setting motion_control_command_timeout_congfig

bool motor_hardware::arm_motion(device_response &response)
{
	return execute_command(
		response,
		ARM_MOTION_DRIVER);
}

bool motor_hardware::disarm_motion(device_response &response)
{
	return execute_command(
		response,
		DISARM_MOTION_DRIVER);
}

bool motor_hardware::set_motion_velocity(device_response &response, float linear, float rotational)
{
	return execute_command(
		response,
		SET_VELOCITY_TARGET_MOTION_DRIVER,
		velocity_target_t{{linear, 0, 0}, {0, 0, rotational}});
}

bool motor_hardware::set_motor_heartbeat_config(device_response &response, uint8_t retries, uint16_t periodMS, uint16_t timeoutMS)
{
	return execute_command(
		response,
		SET_MOTION_DRIVER_MOTOR_HEARTBEAT_CONFIG,
		motor_heartbeat_config_packed{
			.retries = retries,
			.periodMS = periodMS,
			.timeoutMS = timeoutMS,
		});
}

// This one probably shouldn't
bool motor_hardware::set_motor_timeout_config(device_response &response, motor_timeout_behavior_t behavior, uint16_t periodMS)
{
	return execute_command(
		response,
		SET_MOTION_DRIVER_COMMAND_TIMEOUT_CONFIG,
		motor_timeout_config{
			.behavior = behavior,
			.periodMS = periodMS,
		});
}

// TODO implement force option in pico firmware
bool motor_hardware::initialize_motion_driver(device_response &response, bool force)
{
	return execute_command(
		response,
		REINITIALIZE_MOTOR_MOTION_DRIVER, force);
}

bool motor_hardware::get_motion_driver_state(device_response &response)
{
	return execute_command(
		response,
		GET_MOTION_DRIVER_STATE);
}

bool motor_hardware::get_motion_driver_error(device_response &response)
{
	return execute_command(
		response,
		GET_MOTION_DRIVER_ERROR);
}

bool motor_hardware::clear_motion_driver_error(device_response &response)
{
	return execute_command(
		response,
		CLEAR_MOTION_DRIVER_ERROR);
}

bool motor_hardware::enable_motor_command_passthrough(device_response &response)
{
	return execute_command(
		response,
		ENABLE_MOTOR_COMMAND_PASSTHROUGH);
}

bool motor_hardware::disable_motor_command_passthrough(device_response &response)
{
	return execute_command(
		response,
		DISABLE_MOTOR_COMMAND_PASSTHROUGH);
}

bool motor_hardware::is_good()
{
	return deviceHandle.is_good();
}

bool motor_hardware::set_light_state(device_response &response, uint8_t motor, bool enableLowerLight, bool enableUpperLight)
{
	uint8_t lightState = (uint8_t)enableLowerLight | (enableUpperLight << 1);
	return send_motor_passthrough_command(
		response,
		motor,
		98,
		lightState);
}

bool motor_hardware::motor_hardware::process_libusb_result(libusb_error result)
{
	switch (result)
	{
	case LIBUSB_SUCCESS:
		return true;
	case LIBUSB_ERROR_TIMEOUT:
	case LIBUSB_ERROR_BUSY:
	case LIBUSB_ERROR_INTERRUPTED:
		LOG_DATA("Communication error: %s\n\t%s\n", libusb_error_name(result), libusb_strerror(result));
		break;
	default:
		deviceHandle = usb_device_handle();
		LOG_DATA("Fatal communication error: %s\n\t%s\n", libusb_error_name(result), libusb_strerror(result));
		break;
	}
	return false;
}

#define RESPONSE_HEADER_SIZE 3

bool motor_hardware::read_result(device_response &response, unsigned int timeout)
{
	int transferredBytes = 0;
	libusb_error result = bulk_transfer(0x81, &response.command, sizeof(response), timeout, transferredBytes);

	if(!process_libusb_result(result))
	{
		LOG_DATA("Communication error on response read\n");
		return false;
	}

	if(transferredBytes < RESPONSE_HEADER_SIZE)
	{
		LOG_DATA("Response header incomplete, Received %i\n", transferredBytes);
		return false;
	}
	else if(uint32_t responseSize = response.argSize + RESPONSE_HEADER_SIZE; responseSize != transferredBytes)
	{
		if(transferredBytes < responseSize)
		{
			LOG_DATA("Response incomplete. Reported Size %i, Bytes Transferred %i\n", responseSize, transferredBytes);
		}
		else
		{
			LOG_DATA("Response has more bytes than expected. Reported Size %i, Bytes Transferred %i\n", responseSize, transferredBytes);
		}
		return false;
	}

	return true;
}

libusb_error motor_hardware::bulk_transfer(unsigned char endpoint, uint8_t *data, size_t size, unsigned int timeout, int &transferredBytes)
{
	return deviceHandle.bulk_transfer(endpoint, data, size, &transferredBytes, timeout);
}