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
#include "robot_controller.hpp"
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
	return true;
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

	void process_event_inputs(input_device &device)
	{
		input_action event;

		bool updatedVelocity = false;

		while (device.pop_action(event))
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
	std::array<input_map, 3> inputMap =
		{
			input_map{thumb_right_axis_y, set_forward_direction, true},
			input_map{thumb_right_axis_x, set_rotational_direction, true},
			input_map{trigger_right_button, set_throttle, false}};

	input_device_finder inputFinder(inputMap);
	input_device inputDevice;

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
			if (!inputDevice.is_good())
			{
				inputDevice = inputFinder.search_directory();

				if (!inputDevice.is_good())
					std::this_thread::sleep_for(std::chrono::milliseconds(10));
				continue;
			}

			inputDevice.poll_events();
			if (!inputDevice.is_good())
			{
				LOG_DATA("Failed to poll input device\n")
				continue;
			}

			driver.process_event_inputs(inputDevice);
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
