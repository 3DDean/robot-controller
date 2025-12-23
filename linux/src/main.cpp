#include <chrono>
#include <stdio.h>
#include <sys/types.h>

#include "libusb.hpp"
#include <libusb-1.0/libusb.h>
#include <robot_hardware.hpp>
#include <thread>
#include <utility>
#include <vector>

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
	return std::move(usb_device_handle());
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

	bool clear_error()
	{
		device_response response;
		LOG_DATA("clearing motion driver error\n");
		if (!motorHardware.get_motion_driver_error(response))
		{
			if (!motorHardware.is_good())
				return false;
		}
		else if (response.state == command_ok)
		{
			get_motion_driver_command_response_string(GET_MOTION_DRIVER_ERROR, response.args);
		}
		else if (response.state != command_failed_no_error_to_get)
		{
			LOG_DATA("Failed to clear motion error %i\n", response.state);

			return false;
		}

		if (!motorHardware.clear_motion_driver_error(response))
		{
			if (!motorHardware.is_good())
				return false;
		}
		else if (response.state != command_ok && response.state != command_failed_no_error_to_clear)
		{
			LOG_DATA("Failed to clear motion error %i\n", response.state);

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
			if (!motorHardware.disable_motor_command_passthrough(response))
			{
				// I think this is incorrect as technically speaking we don't know
				// if the command actually when through
				if (!motorHardware.is_good())
				{
					LOG_DATA("Failed to disable motor passthrough %i\n", response.state);
					return false;
				}
			}
			else if (response.state != command_ok)
			{
				LOG_DATA("Failed to disable motor passthrough %i\n", response.state);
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

			if (!motorHardware.initialize_motion_driver(response, false))
			{
				if (!motorHardware.is_good())
					return false;
			}
			else if (response.state != command_ok)
			{
				if (response.state == command_failed_motor_already_initialized)
					return true;

				LOG_DATA("Failed to motor initialization\n");

				return false;
			}

			do
			{
				std::this_thread::sleep_for(std::chrono::milliseconds(100));
				if (!motorHardware.get_motion_driver_state(response))
				{
					if (!motorHardware.is_good())
						return false;
				}
				else if (response.state == command_ok)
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
				else
				{
					LOG_DATA("Failed get state %i\n", response.state);
				}

				if (commandAttempts++ == maxGetStatusAttempts)
				{
					LOG_DATA("Initiation timed out %i\n", response.state);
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
		if (!motorHardware.arm_motion(response))
		{
			if (!motorHardware.is_good())
				return false;
		}
		else if (response.state == command_ok)
		{
			return true;
		}
		else
		{
			if (response.state == command_failed_incorrect_motion_mode)
			{
				motorHardware = motor_hardware();
			}
			if (response.state == command_failed_motion_driver_motor_error)
			{
				get_motion_driver_command_response_string(ARM_MOTION_DRIVER, (uint8_t *)&response);
				// clear_error();
				return false;
			}

			LOG_DATA("Failed to arm motor %i\n", response.state);
		}
		return false;
	}

	bool disarm_motion()
	{
		device_response response;

		LOG_DATA("Disarming motor\n");
		if (!motorHardware.disarm_motion(response))
		{
			if (!motorHardware.is_good())
				return false;
		}
		else if (response.state == command_ok)
		{
			return true;
		}
		else
		{
			LOG_DATA("Failed to disarm motor %i\n", response.state);
		}

		return false;
	}

	bool set_motion_velocity(float linear, float rotational)
	{
		device_response response;

		LOG_DATA("Setting Velocity %f, %f\n", linear, rotational);

		if (!motorHardware.set_motion_velocity(response, linear, rotational))
		{
			if (!motorHardware.is_good())
				return false;
		}
		else if (response.state == command_ok)
		{
			return true;
		}
		else
		{
			LOG_DATA("Failed to set velocity %i\n", response.state);
			get_motion_driver_command_response_string(SET_VELOCITY_TARGET_MOTION_DRIVER, (uint8_t *)&response);
		}

		return false;
	}

	bool enable_direct_motor_commands()
	{
		device_response response;

		LOG_DATA("Enabling motor passthrough\n")

		if (!motorHardware.enable_direct_motor_commands(response))
		{
			LOG_DATA("Failed to enable motor passthrough due to a communication error\n");
			if (!motorHardware.is_good())
				return false;
		}
		else if (response.state == command_ok)
		{
			return true;
		}
		else
		{
			LOG_DATA("Failed to enable motor command passthrough %i\n", response.state);
			get_motion_driver_command_response_string(SET_VELOCITY_TARGET_MOTION_DRIVER, (uint8_t *)&response);
		}

		return false;
	}

	bool disable_direct_motor_commands()
	{
		device_response response;

		LOG_DATA("Disable motor passthrough\n")

		if (!motorHardware.disable_direct_motor_commands(response))
		{
			LOG_DATA("Failed to disable motor passthrough due to a communication error\n");
			if (!motorHardware.is_good())
				return false;
		}
		else if (response.state == command_ok)
		{
			return true;
		}
		else
		{
			LOG_DATA("Failed to disable motor command passthrough %i\n", response.state);
			get_motion_driver_command_response_string(SET_VELOCITY_TARGET_MOTION_DRIVER, (uint8_t *)&response);
		}

		return false;
	}

	bool set_motor_light_state(uint8_t motor, bool enableLowerLight, bool enableUpperLight)
	{
		device_response response;

		LOG_DATA("Setting light state\n")

		if (!motorHardware.set_motor_light_state(response, motor, enableLowerLight, enableUpperLight))
		{
			if (!motorHardware.is_good())
				return false;
		}
		else if (response.state == command_ok)
		{
			return true;
		}
		else
		{
			LOG_DATA("Failed setting light state %i\n", response.state);
			get_motion_driver_command_response_string(SET_VELOCITY_TARGET_MOTION_DRIVER, (uint8_t *)&response);
		}

		return false;
	}

  private:
	motor_hardware motorHardware;
};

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
		if(motor)
			motor = 1;

		robot.set_motor_light_state(motor, i & 1, i & 1 << 1);

		std::this_thread::sleep_for(std::chrono::milliseconds(250));
	}

	robot.disable_direct_motor_commands();
}

int main(void)
{
	usb_library usbLibrary; // Initialize the library
	usb_context usbContext = usbLibrary.get_context();
	bool doRun = true;

	robot_controller robot;
	int loops = 0;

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
			test_robot_passthrough(robot);
			int modifier = rand() % 20;
			test_robot_linear_motion(robot, 3, 10 + modifier, 0, 50);
			std::this_thread::sleep_for(std::chrono::milliseconds(1000));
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
