#pragma once

#include "libusb.hpp"

#include <rclcpp/logger.hpp>
#include <rclcpp/node.hpp>

struct robot_usb_communications
{
	robot_usb_communications(rclcpp::Node &node);

	int send(void *data, uint32_t size, unsigned int timeout);

	int receive(void *data, uint32_t size, unsigned int timeout);

	bool is_good();

	bool attempt_open();

  private:
	usb_device_handle open_device(usb_device_list &deviceList);

	enum class result_op
	{
		return_transferred,
		clear_halt,
		process_timeout_error,
		return_error
	};

	void destroy_device();

	result_op process_result(libusb_error libusbResult);

	int bulk_transfer(unsigned char endpoint, void *data, uint32_t size, unsigned int timeout);

	static const unsigned char commandEndpoint = 0x1;
	static const unsigned char responseEndpoint = 0x81;

	uint32_t failureCount;
	uint32_t maxTimeoutCount;
	uint32_t timeoutCount;

	usb_library usbLibrary;
	usb_context usbContext;

	int fileDescriptor;
	usb_device_handle deviceHandle;
	rclcpp::Logger logger;
};