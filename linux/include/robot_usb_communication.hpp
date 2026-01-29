#pragma once

#include "libusb.hpp"
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>

struct robot_usb_communications
{
	robot_usb_communications(rclcpp::Node &node)
		: logger(node.get_logger()),
		  usbContext(usbLibrary.get_context()),
		  maxTimeoutCount(10)
	{
		RCLCPP_WARN(logger, "Starting usb communications");
	}

	int send(void *data, uint32_t size, unsigned int timeout)
	{
		RCLCPP_DEBUG(logger, "Sending command");
		return bulk_transfer(commandEndpoint, data, size, timeout);
	}

	int receive(void *data, uint32_t size, unsigned int timeout)
	{
		RCLCPP_DEBUG(logger, "Receving response");
		return bulk_transfer(responseEndpoint, data, size, timeout);
	}

	bool is_good()
	{
		return deviceHandle.is_good();
	}

	bool attempt_open()
	{
		// if(fileDescriptor != -1)
		// 	close(fileDescriptor);

		// fileDescriptor= open("/dev/robot_controller", O_RDWR);
		// if(fileDescriptor < 0){
		// 	fileDescriptor = -1;
		// 	RCLCPP_WARN(logger, "Failed to find target device, : %i", errno);
		// 	return false;
		// }
		// deviceHandle = usbContext.open_device(fileDescriptor);

		usb_device_list deviceList = usbContext.get_device_list();
		deviceHandle = open_device(deviceList);

		if (deviceHandle.is_good())
		{
			deviceHandle.reset();

			deviceHandle.claim_interface(0);
		}
		return is_good();
	}

  private:
	usb_device_handle open_device(usb_device_list &deviceList)
	{
		RCLCPP_DEBUG(logger, "Searching for device");

		for (usb_device device : deviceList)
		{
			struct libusb_device_descriptor descriptor = device.get_device_descriptor();

			if (descriptor.idVendor == 0x3DDE)
			{
				RCLCPP_DEBUG(logger, "Device found %i", descriptor.iSerialNumber);
				failureCount = 0;
				return std::move(device.open());
			}
		}

		if (failureCount++ == 0)
		{
			RCLCPP_WARN(logger, "Failed to find target device");
		}
		return std::move(usb_device_handle());
	}

	enum class result_op
	{
		return_transferred,
		clear_halt,
		process_timeout_error,
		return_error
	};

	void destroy_device()
	{
		RCLCPP_DEBUG(logger, "Clearing usb device");

		if (deviceHandle.is_good())
		{
			deviceHandle.release_interface(0);
		}
		timeoutCount = 0;
		deviceHandle = usb_device_handle();
	}

	result_op process_result(libusb_error libusbResult)
	{
		switch (libusbResult)
		{
		case LIBUSB_SUCCESS:
			timeoutCount = 0;
			return result_op::return_transferred;
		case LIBUSB_ERROR_TIMEOUT:
			if (timeoutCount++ > maxTimeoutCount)
			{
				RCLCPP_WARN(logger, "Repeat timeout detected, attempting to reconnect");
				destroy_device();
			}
			return result_op::return_error;
		case LIBUSB_ERROR_PIPE:
			RCLCPP_WARN(logger, "Device halt");
			return result_op::clear_halt;

		case LIBUSB_ERROR_BUSY:
			RCLCPP_WARN(logger, "Device busy");
			return result_op::return_error;

			// RCLCPP_WARN(logger, "", );
		case LIBUSB_ERROR_INTERRUPTED:
			RCLCPP_WARN(logger, "Device interrupted");

			return result_op::return_error;
		case LIBUSB_ERROR_ACCESS:
		case LIBUSB_ERROR_INVALID_PARAM:
			RCLCPP_ERROR(logger, "Fatal communication error '%s', '%s'", libusb_error_name(libusbResult), libusb_strerror(libusbResult));
			exit(-2);
			return result_op::return_error;
		default:
			RCLCPP_ERROR(logger, "Communication error '%s', '%s'", libusb_error_name(libusbResult), libusb_strerror(libusbResult));
			destroy_device();

			return result_op::return_error;
		}
	}

	int bulk_transfer(unsigned char endpoint, void *data, uint32_t size, unsigned int timeout)
	{
		int transferredBytes = 0;
		result_op result = process_result(deviceHandle.bulk_transfer(endpoint, (unsigned char *)data, size, &transferredBytes, timeout));

		switch (result)
		{
		case result_op::return_transferred:
			return transferredBytes;
		case result_op::clear_halt:
			deviceHandle.clear_halt(endpoint);
		case result_op::return_error:
		default:
			return -1;
		}
	}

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