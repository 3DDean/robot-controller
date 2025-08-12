/*
 * libusb example program to list devices on the bus
 * Copyright (C) 2007 Daniel Drake <dsd@gentoo.org>
 *
 * This library is free software; you can redistribute it and/or
 * modify it under the terms of the GNU Lesser General Public
 * License as published by the Free Software Foundation; either
 * version 2.1 of the License, or (at your option) any later version.
 *
 * This library is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 * Lesser General Public License for more details.
 *
 * You should have received a copy of the GNU Lesser General Public
 * License along with this library; if not, write to the Free Software
 * Foundation, Inc., 51 Franklin Street, Fifth Floor, Boston, MA 02110-1301 USA
 */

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
		deviceHandle.control_transfer(requestType, 0x22, 0x1b, 0, nullptr, 0, 100);

		for (size_t i = 0; i < 15; i++)
		{
			std::cout << "Starting transfer\n";
			deviceHandle.interrupt_transfer(0x01, buffer, 8, &transfered, 100);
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
