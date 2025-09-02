#include <chrono>
#include <stdio.h>
#include <sys/types.h>

#include "libusb.hpp"
#include <libusb-1.0/libusb.h>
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
		unsigned char *buffer = new unsigned char[64];

		for (size_t i = 0; i < 64; i++)
		{
			buffer[i] = i;
		}

		deviceHandle.reset();
		deviceHandle.set_auto_detach_kernel_driver(1);

		// Calling device configuration breaks things
		//  deviceHandle.set_configuration(0);
		deviceHandle.claim_interface(0);

		usb_transfer transfer(0);
		int transfered = 0;

		uint8_t requestType = LIBUSB_ENDPOINT_OUT | LIBUSB_ENDPOINT_TRANSFER_TYPE_CONTROL | LIBUSB_REQUEST_TYPE_CLASS;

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

		deviceHandle.release_interface(0);
		delete[] buffer;
	}
	else
		std::cout << "Failed to find compatable device\n";

	std::this_thread::sleep_for(std::chrono::milliseconds(1000));

	return 0;
}
