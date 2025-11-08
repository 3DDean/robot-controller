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

int main(void)
{
	usb_library usbLibrary; // Initialize the library
	usbLibrary.set_debug(LIBUSB_LOG_LEVEL_INFO);

	usb_context usbContext = usbLibrary.get_context(); // Get the context object so you can work on the thing

	usb_device_handle deviceHandle;
	for (usb_device device : usbContext.get_device_list())
	{
		struct libusb_device_descriptor descriptor = device.get_device_descriptor();

		if (descriptor.idVendor == 0x3DDE)
		{
			deviceHandle = device.open();
		}
	}

	if (deviceHandle.is_good())
	{
		motor_hardware motorHardware(std::move(deviceHandle));

		// if (int result = motorHardware.set_motor_heartbeat_config(3, 150, 50); result != 0)
		// {
		// 	std::cout << "Failed to set motor heartbeat " << result << "\n";
		// }
		// else
		// {
		// 	std::cout << "Successfully set motor heartbeat\n";
		// }

		// if(int result = motorHardware.set_motor_timeout_config(0,	250); result != 0)
		// {
		// 	std::cout << "Failed to set motor timeout " << result << "\n";
		// }
		// else
		// {
		// 	std::cout << "Successfully set motor timeout\n";
		// }

		// if (int result = motorHardware.set_motion_control_method(velocity_motor_control_motion_control_method); result != 0)
		// {
		// 	std::cout << "Failed to set motion control method " << result << "\n";
		// }
		// else
		// {
		// 	std::cout << "Successfully set motion control mode\n";
		// }
		for(std::size_t i = 0; i < 3; i++)
		{
		
		
		// std::this_thread::sleep_for(std::chrono::milliseconds(100));
		// if (int result = motorHardware.set_velocity(0, 0); result != 0)
		// {
		// // 	std::cout << "Failed to set velocity " << result << "\n";
		// // }
		// // else
		// // {
		// // 	std::cout << "Successfully set velocity\n";
		// }

		motorHardware.get_motion_driver_error();
		motorHardware.clear_motion_driver_error();
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		motorHardware.initialize_motor(false);
		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		motorHardware.get_motion_driver_error();

		std::this_thread::sleep_for(std::chrono::milliseconds(100));
		if (int result = motorHardware.arm_motor(); result != 0)
		{
		// 	std::cout << "Failed to arm motor " << result << "\n";
		// }
		// else
		// {
		// 	std::cout << "Successfully armed motor\n";
		}

		float linearSpeed = 5;
		float rotationalSpeed = 3;

		// Low frequencys cause a sudden motor kick, idk why
		uint8_t frequency = 20;
		// Stupid keep alive
		for (size_t i = 0; i < (2000 / frequency); i++)
		{
			if (int result = motorHardware.set_velocity(linearSpeed, rotationalSpeed); result != 0)
			{
			// 	std::cout << "Failed to set velocity " << result << "\n";
			// }
			// else
			// {
			// 	std::cout << "Successfully set velocity\n";
			}
			std::this_thread::sleep_for(std::chrono::milliseconds(frequency));
		}

		if (int result = motorHardware.disarm_motor(); result != 0)
		{
		// 	std::cout << "Failed to disarm motor " << result << "\n";
		// }
		// else
		// {
		// 	std::cout << "Successfully disarmed motor\n";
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
	}
	else
		std::cout << "Failed to find compatable device\n";

	std::this_thread::sleep_for(std::chrono::milliseconds(1000));

	return 0;
}
