#include "robot_controller.hpp"

int failureCount = 0;
usb_device_handle open_device(usb_device_list &deviceList)
{
	for (usb_device device : deviceList)
	{
		struct libusb_device_descriptor descriptor = device.get_device_descriptor();

		if (descriptor.idVendor == 0x3DDE)
		{
			return std::move(device.open());
		}
	}

	if (failureCount++ > 0)
	{
		LOG_DATA("Failed to find device\n")
		failureCount = 0;
	}
	return std::move(usb_device_handle());
}

void parse_command_error(const char *const str, motor_hardware::command_result result, device_response &response)
{
	LOG_DATA(str);

	switch (result)
	{
	case motor_hardware::command_result::communication_error:
		LOG_DATA(" due to a communication error")
		break;
	case motor_hardware::command_result::fatal_communication_error:
		LOG_DATA(" due to a fatal communication error")
		break;
	case motor_hardware::command_result::state_error: {
		if (response.state == command_failed_motion_driver_motor_error)
		{
			LOG_DATA(" due an issue with a motor\n")
			uint8_t *argsDetails = response.args + MOTOR_COUNT;
			uint8_t *end = response.args + response.argSize;
			for (size_t i = 0; i < MOTOR_COUNT; i++)
			{
				uint8_t motorResult = response.args[i];

				std::cout << "\tMotor " << i << ": " << get_robot_response_state_string(motorResult) << ", ";

				get_motor_result_details(0, response.args[i], argsDetails, end);
				std::cout << "\n";
			}
		}
		else
		{
			LOG_DATA(" %s", get_robot_response_state_string(response.state));
		}
		break;
	}

	// Only used for an error with a direct motor command
	case motor_hardware::command_result::motor_state_error: {
		direct_motor_command_response *direct = (direct_motor_command_response *)response.args;
		// TODO figure out better parsing for this
		if (direct->state == command_failed_execution_state_not_ok)
		{
			LOG_DATA(" on motor %i,%s", direct->motor, get_motor_result_state_name(direct->args[1]));
		}
		else
		{
			LOG_DATA(" on motor %i,%s", direct->motor, get_robot_response_state_string(direct->state));
		}
		break;
	}

	default:
		break;
	}

	LOG_DATA("\n");
}

bool robot_controller::clear_error()
{
	device_response response;
	LOG_DATA("clearing motion driver error\n");
	if (hardware_command_result result = motorHardware.get_motion_driver_error(response); result != hardware_command_result::good)
	{
		if (result == hardware_command_result::state_error)
			if (response.state == command_failed_no_error_to_get)
				return true;

		parse_command_error("Failed to get motion error", result, response);
		return false;
	}

	get_motion_driver_command_response_string(GET_MOTION_DRIVER_ERROR, response.args);

	if (hardware_command_result result = motorHardware.clear_motion_driver_error(response); result != hardware_command_result::good)
	{
		if (result == hardware_command_result::state_error)
			if (response.state == command_failed_no_error_to_clear)
				return true;

		parse_command_error("Failed to clear motion error", result, response);
		return false;
	}

	return true;
}
//
// TODO clean up error handlings
// Results of this should be
bool robot_controller::initialize_motion(usb_device_list &deviceList)
{
	usb_device_handle deviceHandle = open_device(deviceList);
	if (deviceHandle.is_good())
	{
		motorHardware = motor_hardware(std::move(deviceHandle));

		device_response response;
		if (hardware_command_result result = motorHardware.disable_direct_motor_commands(response); result != hardware_command_result::good)
		{
			parse_command_error("Failed to disable motor passthrough", result, response);
			return false;
		}

		int commandAttempts = 0;
		const int maxGetStatusAttempts = 10;
		if (!clear_error())
		{
			if (!motorHardware.is_good())
				return false;
		}

		LOG_DATA("Initializing motor\n");

		if (hardware_command_result result = motorHardware.initialize_motion_driver(response, false); result != hardware_command_result::good)
		{
			if (result == hardware_command_result::state_error)
				if (response.state == command_failed_motor_already_initialized)
					return true;

			parse_command_error("Failed to motor initialization", result, response);
			return false;
		}

		do
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
			if (hardware_command_result result = motorHardware.get_motion_driver_state(response); result != hardware_command_result::good)
			{
				parse_command_error("Failed get state", result, response);
				if (result == hardware_command_result::fatal_communication_error)
					return false;
			}
			else
			{
				switch (*(motion_driver_state_enum_t *)response.args)
				{
				case motion_driver_initializing:
					break;
				case motion_driver_ready:
					LOG_DATA("Initialization succeeded\n");
					return true;
				case motion_driver_failure:
					LOG_DATA("Initialization failed\n");
					motorHardware = motor_hardware();
					return false;
				}
			}

			if (commandAttempts++ == maxGetStatusAttempts)
			{
				LOG_DATA("Initiation timed out\n");
				return false;
			}
		} while (true);
	}

	return false;
}

bool robot_controller::is_good()
{
	return motorHardware.is_good();
}

bool robot_controller::arm_motion()
{
	device_response response;
	LOG_DATA("Arming motor\n");
	if (hardware_command_result result = motorHardware.arm_motion(response); result != hardware_command_result::good)
	{
		if (result == hardware_command_result::state_error)
			if (response.state == command_failed_incorrect_motion_mode)
				motorHardware = motor_hardware();

		parse_command_error("Failed to arm motor", result, response);
		return false;
	}

	return true;
}

bool robot_controller::disarm_motion()
{
	device_response response;

	LOG_DATA("Disarming motor\n");
	if (hardware_command_result result = motorHardware.disarm_motion(response); result != hardware_command_result::good)
	{
		parse_command_error("Failed to disarm motor", result, response);
		return false;
	}

	return false;
}

bool robot_controller::set_motion_velocity(float linear, float rotational)
{
	device_response response;

	LOG_DATA("Setting Velocity %f, %f\n", linear, rotational);

	if (hardware_command_result result = motorHardware.set_motion_velocity(response, linear, rotational); result != hardware_command_result::good)
	{
		parse_command_error("Failed to set velocity", result, response);

		return false;
	}
	return true;
}

bool robot_controller::keep_motion_alive()
{
	device_response response;

	LOG_DATA("Keeping motion alive\n");

	if (hardware_command_result result = motorHardware.keep_motion_alive(response); result != hardware_command_result::good)
	{
		parse_command_error("Failed to keep motion alive", result, response);

		return false;
	}
	return true;
}

bool robot_controller::enable_direct_motor_commands()
{
	device_response response;

	LOG_DATA("Enabling direct motor commands\n")

	if (hardware_command_result result = motorHardware.enable_direct_motor_commands(response); result != hardware_command_result::good)
	{
		parse_command_error("Failed to enable direct motor commands", result, response);
		return false;
	}

	return true;
}

bool robot_controller::disable_direct_motor_commands()
{
	device_response response;

	LOG_DATA("Disable motor passthrough\n")

	if (hardware_command_result result = motorHardware.disable_direct_motor_commands(response); result != hardware_command_result::good)
	{
		parse_command_error("Failed to disable direct motor commands", result, response);

		return false;
	}

	return true;
}

bool robot_controller::arm_motor(uint8_t motor)
{
	device_response response;

	LOG_DATA("Arming motor %i\n", motor)

	if (hardware_command_result result = motorHardware.arm_motor(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed to arm motor", result, response);

		return false;
	}
	return true;
}

bool robot_controller::disarm_motor(uint8_t motor)
{
	device_response response;

	LOG_DATA("Disarming motor %i\n", motor)

	if (hardware_command_result result = motorHardware.disarm_motor(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed disarm motor", result, response);

		return false;
	}
	return true;
}

bool robot_controller::get_motor_state(uint8_t motor, motor_state_packed &state)
{
	device_response response;

	LOG_DATA("Getting motor state %i\n", motor)

	if (hardware_command_result result = motorHardware.get_motor_state(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed to get motor state", result, response);

		return false;
	}
	// return response.read_motor_args(state);
}

bool robot_controller::get_motor_control_config(uint8_t motor, motion_config_packed &config)
{
	device_response response;

	LOG_DATA("Getting motor control config %i\n", motor)

	if (hardware_command_result result = motorHardware.get_motor_control_config(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed to get motor control config", result, response);

		return false;
	}
	// return response.read_motor_args(config);
}

bool robot_controller::set_motor_modulation_method(uint8_t motor, modulation_method_t method)
{
	device_response response;

	LOG_DATA("Setting motor modulation method %i\n", motor)

	if (hardware_command_result result = motorHardware.set_motor_modulation_method(response, motor, method); result != hardware_command_result::good)
	{
		parse_command_error("Failed to set motor modulation method", result, response);

		return false;
	}
	return true;
}

bool robot_controller::set_motor_motion_method(uint8_t motor, motion_method_t method)
{
	device_response response;

	LOG_DATA("Setting motor motion method %i\n", motor)

	if (hardware_command_result result = motorHardware.set_motor_motion_method(response, motor, method); result != hardware_command_result::good)
	{
		parse_command_error("Failed to set motor motion method", result, response);

		return false;
	}
	return true;
}

bool robot_controller::set_motor_motion_target(uint8_t motor, float target)
{
	device_response response;

	LOG_DATA("Setting motor motion target %i\n", motor)

	if (hardware_command_result result = motorHardware.set_motor_motion_target(response, motor, target); result != hardware_command_result::good)
	{
		parse_command_error("Failed to set motor motion target", result, response);

		return false;
	}
	return true;
}

// Incomplete,
bool robot_controller::get_motor_error(uint8_t motor)
{
	device_response response;

	LOG_DATA("Getting motor error %i\n", motor)

	if (hardware_command_result result = motorHardware.get_motor_error(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed setting light state", result, response);

		return false;
	}
	return true;
}

bool robot_controller::get_motor_pid_parameters(uint8_t motor, feedback_controller_enum_t identifier,
												set_feedback_controller_parameters &parameters)
{
	device_response response;

	LOG_DATA("Getting motor feedback parameters %i for %s\n", motor, get_feedback_controller_name(identifier))

	if (hardware_command_result result = motorHardware.get_motor_pid_parameters(response, motor, identifier); result != hardware_command_result::good)
	{
		parse_command_error("Failed to get motor feedback parameters", result, response);

		return false;
	}
	// return response.read_motor_args(parameters);
}

bool robot_controller::set_motor_pid_parameters(uint8_t motor, feedback_controller_enum_t identifier,
												feedback_controller_parameters parameters)
{
	device_response response;

	LOG_DATA("Setting motor %i feedback parameters for %s\n", motor, get_feedback_controller_name(identifier))

	if (hardware_command_result result = motorHardware.set_motor_pid_parameters(response, motor, identifier, parameters);
		result != hardware_command_result::good)
	{
		parse_command_error("Failed to set motor feedback parameters", result, response);

		return false;
	}
	return true;
}

bool robot_controller::start_measuring_pid_metrics(uint8_t motor, feedback_controller_enum_t identifier, float setValue,
												   float desiredAmplitude)
{
	device_response response;

	LOG_DATA("Starting measuring motor %i feedback metrics for %s\n", motor, get_feedback_controller_name(identifier))

	if (hardware_command_result result = motorHardware.start_measuring_pid_metrics(response, motor, identifier, setValue, desiredAmplitude);
		result != hardware_command_result::good)
	{
		parse_command_error("Failed to start measuring motor feedback metrics", result, response);

		return false;
	}
	return true;
}

bool robot_controller::stop_measuring_pid_metrics(uint8_t motor)
{
	device_response response;

	LOG_DATA("Stopping motor %i from measuring feedback parameters\n", motor)

	if (hardware_command_result result = motorHardware.stop_measuring_pid_metrics(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed to stop motor metrics test", result, response);

		return false;
	}
	return true;
}

bool robot_controller::get_pid_metrics(uint8_t motor, pid_performance_metrics_packed &metrics)
{
	device_response response;

	LOG_DATA("Getting motor %i's measured feedback metrics\n", motor)

	if (hardware_command_result result = motorHardware.get_pid_metrics(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed to get motors measured feedback metrics", result, response);

		return false;
	}
	// return response.read_motor_args(metrics);
}

// Incomplete
bool robot_controller::get_available_motor_peripherals(uint8_t motor, uint8_t &available)
{
	device_response response;

	LOG_DATA("Getting motor %i available parameters\n", motor)

	if (hardware_command_result result = motorHardware.get_available_motor_peripherals(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed to get motor's available parameters", result, response);

		return false;
	}
	// return response.read_motor_args(available);
}

// THis function is incorrect
bool robot_controller::get_motor_peripherals_state(uint8_t motor, uint8_t state)
{
	device_response response;

	LOG_DATA("Getting motor %i peripheral state\n", motor)

	if (hardware_command_result result = motorHardware.get_motor_peripherals_state(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed to get motor's peripheral state", result, response);

		return false;
	}

	// return response.read_motor_args(state);
}

bool robot_controller::set_motor_light_state(uint8_t motor, bool enableLowerLight, bool enableUpperLight)
{
	device_response response;

	LOG_DATA("Setting motor %i's light state\n", motor)

	if (hardware_command_result result = motorHardware.set_motor_light_state(response, motor, enableLowerLight, enableUpperLight); result != hardware_command_result::good)
	{
		parse_command_error("Failed setting motor's light state", result, response);

		return false;
	}

	return true;
}

bool robot_controller::motor_keep_alive(uint8_t motor)
{
	device_response response;

	LOG_DATA("Sending keepalive to motor %i\n", motor)

	if (hardware_command_result result = motorHardware.motor_keep_alive(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed to send keepalive to motor", result, response);

		return false;
	}
	return true;
}

bool robot_controller::get_motor_communication_timeout_config(uint8_t motor, motor_timeout_config &config)
{
	device_response response;

	LOG_DATA("Getting motor %i's communication timeout config\n", motor)

	if (hardware_command_result result = motorHardware.get_motor_communication_timeout_config(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed to get motor's communication timeout config", result, response);

		return false;
	}

	return true;
	//  response.read_motor_args(config, loger);
}

bool robot_controller::set_motor_communications_timeout_config(uint8_t motor, motor_timeout_behavior_t behavior, uint16_t periodMS)
{
	device_response response;

	LOG_DATA("Setting motor %i's communication timeout config\n", motor)

	if (hardware_command_result result = motorHardware.set_motor_communications_timeout_config(response, motor, behavior, periodMS); result != hardware_command_result::good)
	{
		parse_command_error("Failed to set motor's communication timeout config", result, response);

		return false;
	}
	return true;
}

bool robot_controller::save_settings(uint8_t motor)
{
	device_response response;

	LOG_DATA("Saving motor %i's current configuration\n", motor)

	if (hardware_command_result result = motorHardware.save_settings(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed to save motor's current configuration", result, response);

		return false;
	}
	return true;
}

bool robot_controller::load_settings(uint8_t motor, bool forceDefault)
{
	device_response response;

	LOG_DATA("Loading motor %i's stored configuration\n", motor)

	if (hardware_command_result result = motorHardware.load_settings(response, motor, forceDefault); result != hardware_command_result::good)
	{
		parse_command_error("Failed to load motor's stored configuration", result, response);

		return false;
	}
	return true;
}

bool robot_controller::clear_settings(uint8_t motor)
{
	device_response response;

	LOG_DATA("Clearing motor %i's stored configuration\n", motor)

	if (hardware_command_result result = motorHardware.clear_settings(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Failed to Clear motor's stored configuration", result, response);

		return false;
	}
	return true;
}

bool robot_controller::shutdown_motor(uint8_t motor)
{
	device_response response;

	LOG_DATA("Shutting down motor %i\n", motor)

	if (hardware_command_result result = motorHardware.shutdown_motor(response, motor); result != hardware_command_result::good)
	{
		parse_command_error("Shutting down motor %i", result, response);

		return false;
	}
	return true;
}