#include <chrono>
#include <stdio.h>
#include <sys/types.h>

#include "libusb.hpp"
#include <libusb-1.0/libusb.h>
#include <thread>
#include <utility>
#include <vector>

#include "log.hpp"

#include "robot_control_node.hpp"
#include "robot_motor_node.hpp"
#include <iostream>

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

// TODO figure out how to detect if controller has been disconnected

int main(int argc, char *argv[])
{
	rclcpp::init(argc, argv);
	rclcpp::spin(std::make_shared<robot_motor_node>(0));
	rclcpp::shutdown();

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
