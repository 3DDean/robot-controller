#pragma once
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>

#include "robot_command.hpp"
#include "robot_hardware/motion_interface.h"
#include "robot_usb_communication.hpp"

struct robot_communication_handler
{
	robot_communication_handler(rclcpp::Node &node)
		: communicationsDevice(node)
	{
	}

	bool is_good()
	{
		return communicationsDevice.is_good();
	}

	bool attempt_open()
	{
		return communicationsDevice.attempt_open();
	}

	template <typename CommandT>
	bool send_command(CommandT command, device_response &response, int32_t timeout, rclcpp::Logger logger);

	void report_error(uint32_t commandID, device_response &response, rclcpp::Logger logger);

  private:
	void report_motor_error_detail(uint8_t motorResult, uint8_t *&args, uint8_t *end, rclcpp::Logger logger);

	void report_motor_errors(device_response &response, rclcpp::Logger logger);

	robot_usb_communications communicationsDevice;
};

template <typename CommandT>
bool robot_communication_handler::send_command(CommandT command, device_response &response, int32_t timeout, rclcpp::Logger logger)
{
	int bytesTransferred = 0;
	if (bytesTransferred = communicationsDevice.send(&command, sizeof(command), timeout); bytesTransferred <= 0)
	{
		RCLCPP_WARN(logger, "Failed to send command %i, error code %i", get_command_id(command), bytesTransferred);
		return false;
	}

	if (bytesTransferred != sizeof(command))
	{
		RCLCPP_WARN(logger, "Command send incomplete. Sent %i out of %li", bytesTransferred, sizeof(command));
		return false;
	}

	if (bytesTransferred = communicationsDevice.receive(&response, sizeof(response), timeout); bytesTransferred <= 0)
	{
		RCLCPP_WARN(logger, "Failed to receive command response for %i, error code %i", get_command_id(command), bytesTransferred);
		return false;
	}

	if (response.state != command_ok &&
		response.state != command_failed_no_error_to_get &&
		response.state != command_failed_no_error_to_clear)
	{
		report_error(get_command_id(command), response, logger);
		return false;
	}

	return true;
}
