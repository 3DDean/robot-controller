#include "robot_hardware.hpp"

motor_hardware::motor_hardware() : communicationErrorMax(3)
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

bool motor_hardware::is_good()
{
	return deviceHandle.is_good();
}
// TODO add imu sensor readings
// TODO Add commands setting motion_control_command_timeout_congfig

motor_hardware::command_result motor_hardware::arm_motion(device_response &response)
{
	return execute_command(
		response,
		ARM_MOTION_DRIVER);
}

motor_hardware::command_result motor_hardware::disarm_motion(device_response &response)
{
	return execute_command(
		response,
		DISARM_MOTION_DRIVER);
}

motor_hardware::command_result motor_hardware::set_motion_velocity(device_response &response, float linear, float rotational)
{
	return execute_command(
		response,
		SET_VELOCITY_TARGET_MOTION_DRIVER,
		velocity_target_t{{linear, 0, 0}, {0, 0, rotational}});
}

motor_hardware::command_result motor_hardware::set_motor_heartbeat_config(device_response &response, uint8_t retries, uint16_t periodMS, uint16_t timeoutMS)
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
motor_hardware::command_result motor_hardware::set_motor_timeout_config(device_response &response, motor_timeout_behavior_t behavior, uint16_t periodMS)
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
motor_hardware::command_result motor_hardware::initialize_motion_driver(device_response &response, bool force)
{
	return execute_command(
		response,
		REINITIALIZE_MOTOR_MOTION_DRIVER, force);
}

motor_hardware::command_result motor_hardware::get_motion_driver_state(device_response &response)
{
	return execute_command(
		response,
		GET_MOTION_DRIVER_STATE);
}

motor_hardware::command_result motor_hardware::get_motion_driver_error(device_response &response)
{
	return execute_command(
		response,
		GET_MOTION_DRIVER_ERROR);
}

motor_hardware::command_result motor_hardware::clear_motion_driver_error(device_response &response)
{
	return execute_command(
		response,
		CLEAR_MOTION_DRIVER_ERROR);
}

motor_hardware::command_result motor_hardware::keep_motion_alive(device_response &response)
{
	return execute_command(
		response,
		MOTION_DRIVER_KEEP_ALIVE_COMMAND);
}

motor_hardware::command_result motor_hardware::enable_direct_motor_commands(device_response &response)
{
	return execute_command(
		response,
		ENABLE_MOTOR_COMMAND_PASSTHROUGH);
}

motor_hardware::command_result motor_hardware::disable_direct_motor_commands(device_response &response)
{
	return execute_command(
		response,
		DISABLE_MOTOR_COMMAND_PASSTHROUGH);
}

motor_hardware::command_result motor_hardware::arm_motor(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		arm_motor_motor_control_command);
}

motor_hardware::command_result motor_hardware::disarm_motor(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		disarm_motor_motor_control_command);
}

motor_hardware::command_result motor_hardware::get_motor_state(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		get_motor_status_motor_control_command);
}

motor_hardware::command_result motor_hardware::get_motor_control_config(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		get_motor_control_config_motor_control_command);
}

motor_hardware::command_result motor_hardware::set_motor_modulation_method(device_response &response, uint8_t motor, modulation_method_t method)
{
	return send_motor_passthrough_command(
		response,
		motor,
		set_modulation_method_motor_control_command, method);
}

motor_hardware::command_result motor_hardware::set_motor_motion_method(device_response &response, uint8_t motor, motion_method_t method)
{
	return send_motor_passthrough_command(
		response,
		motor,
		set_motion_method_motor_control_command, method);
}

motor_hardware::command_result motor_hardware::set_motor_motion_target(device_response &response, uint8_t motor, float target)
{
	return send_motor_passthrough_command(
		response,
		motor,
		set_motion_target_motor_control_command, target);
}

motor_hardware::command_result motor_hardware::get_motor_error(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		get_motor_error_motor_control_command);
}

motor_hardware::command_result motor_hardware::get_motor_pid_parameters(device_response &response, uint8_t motor, feedback_controller_enum_t identifier)
{
	return send_motor_passthrough_command(
		response,
		motor,
		get_motor_pid_parameters_motor_control_command,
		identifier);
}

motor_hardware::command_result motor_hardware::set_motor_pid_parameters(
	device_response &response,
	uint8_t motor,
	feedback_controller_enum_t identifier,
	feedback_controller_parameters parameters)
{
	return send_motor_passthrough_command(
		response,
		motor,
		set_motor_pid_parameters_motor_control_command,
		identifier,
		parameters);
}

motor_hardware::command_result motor_hardware::start_measuring_pid_metrics(
	device_response &response,
	uint8_t motor,
	feedback_controller_enum_t identifier,
	float setValue,
	float desiredAmplitude)
{
	return send_motor_passthrough_command(
		response,
		motor,
		start_measuring_pid_metrics_motor_control_command,
		identifier,
		setValue,
		desiredAmplitude);
}

motor_hardware::command_result motor_hardware::stop_measuring_pid_metrics(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		stop_measuring_pid_metrics_motor_control_command);
}

motor_hardware::command_result motor_hardware::get_pid_metrics(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		get_pid_metrics_motor_control_command);
}

motor_hardware::command_result motor_hardware::get_low_pass_filter(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		get_low_pass_filter_parameters);
}

motor_hardware::command_result motor_hardware::set_low_pass_filter(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		set_low_pass_filter_parameters);
}

motor_hardware::command_result motor_hardware::save_settings(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		save_motor_parameters);
}

motor_hardware::command_result motor_hardware::load_settings(device_response &response, uint8_t motor, bool forceDefault)
{
	return send_motor_passthrough_command(
		response,
		motor,
		load_motor_parameters, forceDefault);
}

motor_hardware::command_result motor_hardware::clear_settings(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		clear_motor_parameters);
}

motor_hardware::command_result motor_hardware::get_available_motor_peripherals(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		get_available_peripherals_command);
}

motor_hardware::command_result motor_hardware::get_motor_peripherals_state(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		get_peripherals_state_command);
}

motor_hardware::command_result motor_hardware::set_motor_light_state(device_response &response, uint8_t motor, bool enableLowerLight, bool enableUpperLight)
{
	uint8_t lightState = (uint8_t)enableLowerLight | (enableUpperLight << 1);
	return send_motor_passthrough_command(
		response,
		motor,
		set_light_state_command,
		lightState);
}

motor_hardware::command_result motor_hardware::motor_keep_alive(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		keep_communications_alive_command);
}

motor_hardware::command_result motor_hardware::get_motor_communication_timeout_config(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		get_communications_timeout_config_command);
}

motor_hardware::command_result motor_hardware::set_motor_communications_timeout_config(device_response &response, uint8_t motor, motor_timeout_behavior_t behavior, uint16_t periodMS)
{
	return send_motor_passthrough_command(
		response,
		motor,
		set_communications_timeout_config_command);
}

motor_hardware::command_result motor_hardware::shutdown_motor(device_response &response, uint8_t motor)
{
	return send_motor_passthrough_command(
		response,
		motor,
		shutdown_system_command);
}

motor_hardware::command_result motor_hardware::motor_hardware::process_libusb_result(libusb_error result)
{
	switch (result)
	{
	case LIBUSB_SUCCESS:
		return command_result::good;
	case LIBUSB_ERROR_TIMEOUT:
	case LIBUSB_ERROR_BUSY:
	case LIBUSB_ERROR_INTERRUPTED:
		LOG_DATA("Communication error: %s\n\t%s\n", libusb_error_name(result), libusb_strerror(result));
		return command_result::communication_error;
	default:
		deviceHandle = usb_device_handle();
		LOG_DATA("Fatal communication error: %s\n\t%s\n", libusb_error_name(result), libusb_strerror(result));
		return command_result::fatal_communication_error;
	}
}

#define RESPONSE_HEADER_SIZE 3

motor_hardware::command_result motor_hardware::read_result(device_response &response, unsigned int timeout)
{
	int transferredBytes = 0;
	libusb_error result = bulk_transfer(0x81, &response.command, sizeof(response), timeout, transferredBytes);

	if (command_result commsResult = process_libusb_result(result); commsResult != command_result::good)
	{
		LOG_DATA("Communication error on response read\n");
		return commsResult;
	}

	if (transferredBytes < RESPONSE_HEADER_SIZE)
	{
		LOG_DATA("Response header incomplete, Received %i\n", transferredBytes);
		return command_result::communication_error;
	}
	else if (uint32_t responseSize = response.argSize + RESPONSE_HEADER_SIZE; responseSize != transferredBytes)
	{
		if (transferredBytes < responseSize)
		{
			LOG_DATA("Response incomplete. Reported Size %i, Bytes Transferred %i\n", responseSize, transferredBytes);
		}
		else
		{
			LOG_DATA("Response has more bytes than expected. Reported Size %i, Bytes Transferred %i\n", responseSize, transferredBytes);
		}
		return command_result::communication_error;
	}

	communicationErrorCount = 0;
	return command_result::good;
}

libusb_error motor_hardware::bulk_transfer(unsigned char endpoint, uint8_t *data, size_t size, unsigned int timeout, int &transferredBytes)
{
	return deviceHandle.bulk_transfer(endpoint, data, size, &transferredBytes, timeout);
}