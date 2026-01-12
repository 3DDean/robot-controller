#include <chrono>
#include <stdio.h>
#include <sys/types.h>

#include "libusb.hpp"
#include <libusb-1.0/libusb.h>
#include <robot_hardware.hpp>
#include <thread>
#include <utility>
#include <vector>

#include "gamepad.h"
#include "log.hpp"
#include <iostream>

struct vec3
{
	float x, y, z;
};

struct imu
{
	vec3 accelerometer;
	vec3 gyroscope;
};

// Initially taken from here https://github.com/libusb/libusb/discussions/1531
void iso_packet_handle_transfer_callback(struct libusb_transfer *transfer)
{
	if (transfer->status != LIBUSB_TRANSFER_COMPLETED)
	{
		fprintf(stderr, "Error: transfer status %d\n", transfer->status);
		// libusb_free_transfer(transfer);
		// // do_exit = 3;
		// return;
	}
	else
	{
		imu *data = (imu *)transfer->buffer;

		// counter++;
		// printf("Transfer %d completed, length:%u bytes\n", counter, transfer->length);
		std::cout << "Imu Measurement {"
				  << data->accelerometer.x << ", " << data->accelerometer.y << ", " << data->accelerometer.z << "}, {"
				  << data->gyroscope.x << ", " << data->gyroscope.y << ", " << data->gyroscope.z << "}\n";
	}

	int rc = libusb_submit_transfer(transfer);
	if (rc < 0)
	{
		fprintf(stderr, "Error re-submitting iso transfer: %s\n", libusb_strerror(rc));
		// do_exit = 4;
		libusb_free_transfer(transfer);

		return;
	}
}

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

#define MOTOR_COUNT 2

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

				std::cout << "\tMotor " << i << ": " << get_response_state_string(motorResult) << ", ";

				get_motor_result_details(0, response.args[i], argsDetails, end);
				std::cout << "\n";
			}
		}
		else
		{
			LOG_DATA(" %s", get_response_state_string(response.state));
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
			LOG_DATA(" on motor %i,%s", direct->motor, get_response_state_string(direct->state));
		}
		break;
	}

	default:
		break;
	}

	LOG_DATA("\n");
}

struct robot_controller
{
	robot_controller()
	{
	}

	/*
		Motion driver initialization end states
			Motion driver ready
			Motion driver error
				Recoverable
				Unrecoverable

	*/
	using hardware_command_result = motor_hardware::command_result;
	bool clear_error()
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
	bool initialize_motion(usb_device_list &deviceList)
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

	bool is_good()
	{
		return motorHardware.is_good();
	}

	bool arm_motion()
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

	bool disarm_motion()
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

	bool set_motion_velocity(float linear, float rotational)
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

	bool keep_motion_alive()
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

	bool enable_direct_motor_commands()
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

	bool disable_direct_motor_commands()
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

	bool arm_motor(uint8_t motor)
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

	bool disarm_motor(uint8_t motor)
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

	bool get_motor_state(uint8_t motor, motor_state_packed &state)
	{
		device_response response;

		LOG_DATA("Getting motor state %i\n", motor)

		if (hardware_command_result result = motorHardware.get_motor_state(response, motor); result != hardware_command_result::good)
		{
			parse_command_error("Failed to get motor state", result, response);

			return false;
		}
		return response.read_motor_args(state);
	}

	bool get_motor_control_config(uint8_t motor, motion_config_packed &config)
	{
		device_response response;

		LOG_DATA("Getting motor control config %i\n", motor)

		if (hardware_command_result result = motorHardware.get_motor_control_config(response, motor); result != hardware_command_result::good)
		{
			parse_command_error("Failed to get motor control config", result, response);

			return false;
		}
		return response.read_motor_args(config);
	}

	bool set_motor_modulation_method(uint8_t motor, modulation_method_t method)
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

	bool set_motor_motion_method(uint8_t motor, motion_method_t method)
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

	bool set_motor_motion_target(uint8_t motor, float target)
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
	bool get_motor_error(uint8_t motor)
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

	bool get_motor_pid_parameters(uint8_t motor, feedback_controller_enum_t identifier,
								  set_feedback_controller_parameters &parameters)
	{
		device_response response;

		LOG_DATA("Getting motor feedback parameters %i for %s\n", motor, get_feedback_controller_name(identifier))

		if (hardware_command_result result = motorHardware.get_motor_pid_parameters(response, motor, identifier); result != hardware_command_result::good)
		{
			parse_command_error("Failed to get motor feedback parameters", result, response);

			return false;
		}
		return response.read_motor_args(parameters);
	}

	bool set_motor_pid_parameters(uint8_t motor, feedback_controller_enum_t identifier,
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

	bool start_measuring_pid_metrics(uint8_t motor, feedback_controller_enum_t identifier, float setValue,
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

	bool stop_measuring_pid_metrics(uint8_t motor)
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

	bool get_pid_metrics(uint8_t motor, pid_performance_metrics_packed &metrics)
	{
		device_response response;

		LOG_DATA("Getting motor %i's measured feedback metrics\n", motor)

		if (hardware_command_result result = motorHardware.get_pid_metrics(response, motor); result != hardware_command_result::good)
		{
			parse_command_error("Failed to get motors measured feedback metrics", result, response);

			return false;
		}
		return response.read_motor_args(metrics);
	}

	// Incomplete
	bool get_available_motor_peripherals(uint8_t motor, uint8_t &available)
	{
		device_response response;

		LOG_DATA("Getting motor %i available parameters\n", motor)

		if (hardware_command_result result = motorHardware.get_available_motor_peripherals(response, motor); result != hardware_command_result::good)
		{
			parse_command_error("Failed to get motor's available parameters", result, response);

			return false;
		}
		return response.read_motor_args(available);
	}

	// THis function is incorrect
	bool get_motor_peripherals_state(uint8_t motor, uint8_t state)
	{
		device_response response;

		LOG_DATA("Getting motor %i peripheral state\n", motor)

		if (hardware_command_result result = motorHardware.get_motor_peripherals_state(response, motor); result != hardware_command_result::good)
		{
			parse_command_error("Failed to get motor's peripheral state", result, response);

			return false;
		}

		return response.read_motor_args(state);
	}

	bool set_motor_light_state(uint8_t motor, bool enableLowerLight, bool enableUpperLight)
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

	bool motor_keep_alive(uint8_t motor)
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

	bool get_motor_communication_timeout_config(uint8_t motor, motor_timeout_config &config)
	{
		device_response response;

		LOG_DATA("Getting motor %i's communication timeout config\n", motor)

		if (hardware_command_result result = motorHardware.get_motor_communication_timeout_config(response, motor); result != hardware_command_result::good)
		{
			parse_command_error("Failed to get motor's communication timeout config", result, response);

			return false;
		}

		return response.read_motor_args(config);
	}

	bool set_motor_communications_timeout_config(uint8_t motor, motor_timeout_behavior_t behavior, uint16_t periodMS)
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

	bool save_settings(uint8_t motor)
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

	bool load_settings(uint8_t motor, bool forceDefault)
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

	bool clear_settings(uint8_t motor)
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

	bool shutdown_motor(uint8_t motor)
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

  private:
	motor_hardware motorHardware;
};

const char *get_bool_string(uint8_t value)
{
	if (value)
	{
		return "true";
	}
	return "false";
}

void print_feedback_paremeters(uint8_t controller, feedback_controller_parameters &parameters)
{
	std::cout << get_feedback_controller_name(controller) << " paremeters\n"
			  << "\tproportionalGain " << parameters.proportionalGain << "\n"
			  << "\tintegratorGain " << parameters.integratorGain << "\n"
			  << "\tdifferentiatorGain " << parameters.differentiatorGain << "\n"

			  << "\tlowPassFilterTimeConstant " << parameters.lowPassFilterTimeConstant << "\n"

			  << "\trampLimit " << parameters.rampLimit << "\n"

			  << "\toutputLimit " << parameters.outputLimit.min << ", " << parameters.outputLimit.max << "\n"
			  << "\tintegratorLimit " << parameters.integratorLimit.min << ", " << parameters.integratorLimit.max << "\n";
}

void print_feedback_metrics(uint8_t controller, pid_performance_metrics_packed &metrics)
{
	std::cout << "Measured metrics for" << get_feedback_controller_name(controller) << "\n"
			  << "\tisOvershooting " << get_bool_string(metrics.isOvershooting) << "\n"
			  << "\twasInBounds " << get_bool_string(metrics.wasInBounds) << "\n"

			  //   << "\tstartTime " << metrics.startTime << "\n"
			  << "\tsettleTime " << metrics.settleTime << "\n"
			  << "\triseTime " << metrics.riseTime << "\n"

			  << "\tdesiredAmplitude " << metrics.desiredAmplitude << "\n"

			  << "\tpeakTime " << metrics.peakTime - metrics.startTime << "\n"
			  << "\tpeak " << metrics.peak << "\n"

			  << "\tlastAbsError " << metrics.lastAbsError << "\n"
			  << "\tlastValue " << metrics.lastValue << "\n"
			  << "\toutput " << metrics.output << "\n"

			  << "\tstartValue " << metrics.startValue << "\n";
}

bool test_load_save(robot_controller &robot, uint8_t motor)
{
	if (!robot.enable_direct_motor_commands())
	{
		LOG_DATA("Failed to enabled motor passthrough\n");
		return false;
	}

	// if (!robot.clear_settings(motor))
	// {
	// 	LOG_DATA("Failed to clear settings\n");
	// 	return false;
	// }

	uint8_t feedbackController = 1;
	set_feedback_controller_parameters feedbackParameters = {
		.targetController = feedbackController,

		.parameters = {
			.proportionalGain = 0,
			.integratorGain = 0,
			.differentiatorGain = 0,

			.lowPassFilterTimeConstant = 0,

			.rampLimit = 0,

			.outputLimit = {
				.min = -0,
				.max = 0,
			},
			.integratorLimit = {
				.min = -0,
				.max = 0,
			},
		}};

	if (!robot.set_motor_pid_parameters(motor, feedbackController, feedbackParameters.parameters))
	{
		LOG_DATA("Failed to set pid parameters\n");
		return false;
	}

	set_feedback_controller_parameters feedbackParameters2;
	if (!robot.get_motor_pid_parameters(motor, feedbackController, feedbackParameters2))
	{
		LOG_DATA("Failed to get pid parameters\n");
		return false;
	}

	print_feedback_paremeters(feedbackController, feedbackParameters2.parameters);

	if (!robot.save_settings(motor))
	{
		LOG_DATA("Failed to set pid parameters\n");
		return false;
	}

	if (!robot.load_settings(motor, false))
	{
		LOG_DATA("Failed to get pid parameters\n");
		return false;
	}

	// set_feedback_controller_parameters feedbackParameters2;
	if (!robot.get_motor_pid_parameters(motor, feedbackController, feedbackParameters2))
	{
		LOG_DATA("Failed to get pid parameters\n");
		return false;
	}

	print_feedback_paremeters(feedbackController, feedbackParameters2.parameters);

	// if (feedbackParameters.parameters.proportionalGain != feedbackParameters2.parameters.proportionalGain)
	// 	LOG_DATA("Saved parameter missmatch proportionalGain %f, %f", feedbackParameters.parameters.proportionalGain, feedbackParameters2.parameters.proportionalGain);
	// if (feedbackParameters.parameters.integratorGain != feedbackParameters2.parameters.integratorGain)
	// 	LOG_DATA("Saved parameter missmatch integratorGain %f, %f", feedbackParameters.parameters.integratorGain, feedbackParameters2.parameters.integratorGain);
	// if (feedbackParameters.parameters.differentiatorGain != feedbackParameters2.parameters.differentiatorGain)
	// 	LOG_DATA("Saved parameter missmatch differentiatorGain %f, %f", feedbackParameters.parameters.differentiatorGain, feedbackParameters2.parameters.differentiatorGain);

	// if (feedbackParameters.parameters.lowPassFilterTimeConstant != feedbackParameters2.parameters.lowPassFilterTimeConstant)
	// 	LOG_DATA("Saved parameter missmatch lowPassFilterTimeConstant %f, %f", feedbackParameters.parameters.lowPassFilterTimeConstant, feedbackParameters2.parameters.lowPassFilterTimeConstant);

	// if (feedbackParameters.parameters.rampLimit != feedbackParameters2.parameters.rampLimit)
	// 	LOG_DATA("Saved parameter missmatch rampLimit %f, %f", feedbackParameters.parameters.rampLimit, feedbackParameters2.parameters.rampLimit);

	// if (feedbackParameters.parameters.outputLimit.min != feedbackParameters2.parameters.outputLimit.min)
	// 	LOG_DATA("Saved parameter missmatch min %f, %f", feedbackParameters.parameters.outputLimit.min, feedbackParameters2.parameters.outputLimit.min);
	// if (feedbackParameters.parameters.outputLimit.max != feedbackParameters2.parameters.outputLimit.max)
	// 	LOG_DATA("Saved parameter missmatch max %f, %f", feedbackParameters.parameters.outputLimit.max, feedbackParameters2.parameters.outputLimit.max);

	// if (feedbackParameters.parameters.integratorLimit.min != feedbackParameters2.parameters.integratorLimit.min)
	// 	LOG_DATA("Saved parameter missmatch min %f, %f", feedbackParameters.parameters.integratorLimit.min, feedbackParameters2.parameters.integratorLimit.min);
	// if (feedbackParameters.parameters.integratorLimit.max != feedbackParameters2.parameters.integratorLimit.max)
	// 	LOG_DATA("Saved parameter missmatch max %f, %f", feedbackParameters.parameters.integratorLimit.max, feedbackParameters2.parameters.integratorLimit.max);

	if (!robot.disable_direct_motor_commands())
	{
		LOG_DATA("Failed to disable motor passthrough\n");
		return false;
	}
}

bool test_pid(robot_controller &robot, uint8_t motor)
{
	if (!robot.enable_direct_motor_commands())
	{
		LOG_DATA("Failed to enabled motor passthrough\n");
		return false;
	}

	uint8_t feedbackController = 1;
	set_feedback_controller_parameters feedbackParameters = {
		.targetController = feedbackController,
		.parameters = {
			.proportionalGain = 1,
			.integratorGain = 200,
			.differentiatorGain = 0,

			.lowPassFilterTimeConstant = 1,

			.rampLimit = 30,

			.outputLimit = {
				.min = -36,
				.max = 36,
			},
			.integratorLimit = {
				.min = -25,
				.max = 25,
			},
		}};

	if (!robot.set_motor_pid_parameters(motor, feedbackController, feedbackParameters.parameters))
	{
		LOG_DATA("Failed to set pid parameters\n");
		return false;
	}

	if (!robot.get_motor_pid_parameters(motor, feedbackController, feedbackParameters))
	{
		LOG_DATA("Failed to get pid parameters\n");
		return false;
	}

	feedback_controller_parameters *arguments = &feedbackParameters.parameters;

	print_feedback_paremeters(feedbackController, feedbackParameters.parameters);

	if (!robot.start_measuring_pid_metrics(motor, feedbackController, -0.5, 0.1))
	{
		LOG_DATA("Failed to start feedback controller test\n");
		return false;
	}

	std::this_thread::sleep_for(std::chrono::milliseconds(90));

	pid_performance_metrics_packed metrics;

	for (std::size_t i = 0; i < 100; i++)
	{
		if (!robot.get_pid_metrics(motor, metrics))
		{
			LOG_DATA("Failed to get feedback controller metrics\n");
			return false;
		}
		print_feedback_metrics(feedbackController, metrics);
	}

	if (!robot.stop_measuring_pid_metrics(motor))
	{
		LOG_DATA("Failed to stop feedback controller test\n");
		return false;
	}

	if (!robot.disable_direct_motor_commands())
	{
		LOG_DATA("Failed to disable motor passthrough\n");
		return false;
	}
	std::this_thread::sleep_for(std::chrono::milliseconds(1500));
	return true;
}

void test_robot_linear_motion(robot_controller &robot, float linearTarget, int increments, float rotationAmount, int64_t timePerIncrement)
{
	LOG_DATA("Starting linear test\n");
	if (!robot.set_motion_velocity(0, 0))
	{
		LOG_DATA("Failed to clear velocity\n");
		return;
	}

	if (!robot.arm_motion())
		return;

	float increment = linearTarget / (float)increments;

	for (std::size_t i = 0; i < increments; i++)
	{
		if (!robot.set_motion_velocity(increment * i, rotationAmount))
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(250));
			LOG_DATA("Linear test failed\n");
			return;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(timePerIncrement));
	}

	for (std::size_t i = 0; i < increments; i++)
	{
		if (!robot.set_motion_velocity(linearTarget - increment * i, rotationAmount))
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(250));
			LOG_DATA("Linear test failed\n");
			return;
		}
		std::this_thread::sleep_for(std::chrono::milliseconds(timePerIncrement));
	}

	if (!robot.disarm_motion())
	{
		LOG_DATA("Failed to disarm motor\n");
		return;
	}
	std::this_thread::sleep_for(std::chrono::milliseconds(1000));
}

void test_robot_passthrough(robot_controller &robot)
{
	robot.enable_direct_motor_commands();

	for (size_t i = 0; i < 10; i++)
	{
		uint8_t motor = i & 1 << 2;
		if (motor)
			motor = 1;

		robot.set_motor_light_state(motor, i & 1, i & 1 << 1);

		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}

	robot.disable_direct_motor_commands();
}

enum input_actions
{
	set_forward_direction,
	set_rotational_direction,
	set_throttle,

	toggle_headlights,
	toggle_horn,
	toggle_break,
};

struct robot_driver
{
	robot_driver(robot_controller &robot)
		: robot(robot), isArmed(false)
	{
		throttleMax = 10;
	}
	bool isArmed;

	bool arm_motion()
	{
		if (!robot.arm_motion())
		{
			LOG_DATA("Failed to arm motion");
			isArmed = true;
			return false;
		}
		lastCommand = std::chrono::system_clock::now() + std::chrono::milliseconds(100);
		return true;
	}

	bool disarm_motion()
	{
		if (!robot.disarm_motion())
		{
			LOG_DATA("Failed to disarm motion");
			return false;
		}
		lastCommand = std::chrono::system_clock::now() + std::chrono::milliseconds(100);
		isArmed = false;
		return false;
	}

	robot_controller &robot;

	std::chrono::_V2::system_clock::time_point lastCommand;

	float linearDirection;
	float rotationalDirection;
	float throttle;
	float throttleMax;
	void process_event_inputs()
	{
		input_action event;

		bool updatedVelocity = false;

		while (pop_action(&event))
		{
			switch (event.id)
			{
			case set_forward_direction:
				linearDirection = event.axisValue;
				updatedVelocity = true;
				break;

			case set_rotational_direction:
				rotationalDirection = event.axisValue;
				updatedVelocity = true;
				break;

			case set_throttle:
				throttle = event.axisValue;
				updatedVelocity = true;
				break;

			case toggle_headlights:
				break;
			case toggle_horn:
				break;
			case toggle_break:
				break;
			}
		}

		if (updatedVelocity)
		{
			float power = throttle * throttleMax;

			if (power > 1.0f)
			{
				if (!isArmed)
				{
					arm_motion();
				}
			}
			else
			{
				if (isArmed)
				{
					disarm_motion();
				}
			}

			LOG_DATA("linearDirection %f, rotaional %f, Throttle %f\n", linearDirection, rotationalDirection, throttle);

			if (!robot.set_motion_velocity(linearDirection * power, rotationalDirection * power))
			{
				LOG_DATA("Failed to set velocity");
			}
			else
			{
				lastCommand = std::chrono::system_clock::now() + std::chrono::milliseconds(100);
			}
		}
		if (lastCommand < std::chrono::system_clock::now())
		{

			if (robot.keep_motion_alive())
			{
				lastCommand = std::chrono::system_clock::now() + std::chrono::milliseconds(100);
			}
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(1000 / 20));
	}
};

// TODO figure out how to detect if controller has been disconnected

int main(void)
{
	int controllerID = open_controller();

	axis_mapping movementMapping[] =
		{
			{thumb_right_axis_y, set_forward_direction, true},
			{thumb_right_axis_x, set_rotational_direction, true},
			{trigger_right_button, set_throttle, false}};

	configure_gamepad_axis(controllerID, movementMapping, sizeof(movementMapping) / sizeof(axis_mapping));

	usb_library usbLibrary; // Initialize the library
	usb_context usbContext = usbLibrary.get_context();
	bool doRun = true;

	robot_controller robot;
	int loops = 0;
	robot_driver driver(robot);

	while (doRun)
	{
		LOG_DATA("\nLoop count %i\n", loops++);

		if (!robot.is_good())
		{
			bool motorInitialized = false;
			do
			{
				usb_device_list deviceList = usbContext.get_device_list();

				motorInitialized = robot.initialize_motion(deviceList);

				std::this_thread::sleep_for(std::chrono::milliseconds(100));
			} while (!motorInitialized);
		}
		else
		{
			if (controllerID == -1)
			{
				controllerID = open_controller();
				if (controllerID == -1)
					std::this_thread::sleep_for(std::chrono::milliseconds(10));
				continue;
			}

			if (int result = poll_events(controllerID); result < 0)
			{
				LOG_DATA("Failed to poll input device\n")
				controllerID = -1;
				continue;
			}

			driver.process_event_inputs();
		}
	}

	/* Odometry processing
	const size_t count = 16;

	imu idomBuffer[count];
	deviceHandle.schedule_iso_packets(0x83, (uint8_t *)idomBuffer, sizeof(idomBuffer[0]), count, iso_packet_handle_transfer_callback, nullptr);

	for (size_t i = 0; i < 150; i++)
	{
		int rc = usbContext.handle_events();
		if (rc != LIBUSB_SUCCESS)
		{
		}

		std::this_thread::sleep_for(std::chrono::milliseconds(100));
	}
	*/
	// }
	// else

	return 0;
}
