#include <chrono>
#include <stdio.h>
#include <sys/types.h>

#include "libusb.hpp"
#include <libusb-1.0/libusb.h>
#include <thread>
#include <utility>
#include <vector>

#include <iostream>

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

	uint8_t testPacket[]={
		'/',
		0,
		5,
		1,2,3,4,5, 10, 14
	};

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

		uint8_t requestType2 = 0x00100001B;

		for (size_t i = 0; i < 15; i++)
		{
			std::cout << "Starting transfer\n";
			deviceHandle.interrupt_transfer(0x02, testPacket, 
				
				sizeof(testPacket), &transfered, 100);
		}

		//
		// // deviceHandle.bulk_transfer(0x02, buffer, 8, &transfered, 100);
		// deviceHandle.bulk_transfer(0x02, buffer, 8, &transfered, 100);

		// deviceHandle.bulk_transfer(0x82, buffer, 64, &transfered, 100);
		deviceHandle.release_interface(0);
		delete[] buffer;
	}
	else
		std::cout << "Failed to find compatable device\n";

	std::this_thread::sleep_for(std::chrono::milliseconds(1000));

	return 0;
}
