#include "robot_communication_handler.hpp"
#include "interfaces/motor_firmware.hpp"
#include "interfaces/pico_robot_controller.hpp"
#include "robot_hardware/motion_interface.h"
#include "robot_hardware/motor_interface.h"

void robot_communication_handler::report_motor_error_detail(uint8_t motorResult, uint8_t *&args, uint8_t *end, rclcpp::Logger logger)
{
	switch (motorResult)
	{
	case command_failed_motor_response_read_would_overflow: {
		uint8_t *packetSize = read_detail<uint8_t>(args, end);
		if (packetSize)
		{
			RCLCPP_WARN(logger, "\t\tReceived Size %i", *packetSize);
		}
		else
		{
			RCLCPP_WARN(logger, "\t\tFailed to read details");
		}
		break;
	}
	case command_failed_data_corruption: {
		motor_command_corruption_details *details = read_detail<motor_command_corruption_details>(args, end);
		if (details)
		{
			RCLCPP_DEBUG(logger, "\t\tComputed checksum %i, Received Checksum %i",
						 (uint32_t)details->calculatedChecksum, (uint32_t)details->receivedChecksum);
		}
		else
		{
			RCLCPP_WARN(logger, "\t\tFailed to read details");
		}

		break;
	}

	// This one is a pass through and should probably return stuff like args
	case command_failed_execution_state_not_ok: {
		motor_command_execution_state_details *details = read_detail<motor_command_execution_state_details>(args, end);
		if (details)
		{
			std::string commandNameString;
			std::string responseNameString;

			const char *commandName = get_native_motor_command_name(details->commandId);
			const char *responseName = get_motor_result_state_name(details->state);

			if (!commandName)
			{
				commandNameString = std::to_string(details->commandId);
				commandName = commandNameString.c_str();
			}

			if (!responseName)
			{
				responseNameString = std::to_string(details->state);
				responseName = responseNameString.c_str();
			}
			RCLCPP_WARN(logger, "\t\tCommand %s, State: %s", commandName, responseName);

			report_motor_error_detail(details->commandId, args, end, logger);
		}
		else
		{
			RCLCPP_WARN(logger, "\t\tFailed to read details");
		}
		break;
	}
	}
}

void robot_communication_handler::report_motor_errors(device_response &response, rclcpp::Logger logger)
{
	uint8_t *argsDetails = response.args + MOTOR_COUNT;
	uint8_t *end = response.args + response.argSize;

	for (size_t i = 0; i < MOTOR_COUNT; i++)
	{
		uint8_t motorResult = response.args[i];
		std::string motorStateString;
		const char *motorState = get_robot_response_state_string(motorResult);

		if (!motorState)
		{
			motorStateString = std::to_string(motorResult);
			motorState = motorStateString.c_str();
		}
		RCLCPP_WARN(logger, "\tMotor %i state %s", (uint32_t)i, motorState);
		report_motor_error_detail(motorResult, argsDetails, end, logger);
	}
}

void robot_communication_handler::report_error(uint32_t commandID, device_response &response, rclcpp::Logger logger)
{
	std::string commandNameString;
	std::string responseNameString;

	const char *commandName = get_robot_command_name_string(commandID);
	const char *responseName = get_robot_response_state_string(response.state);

	if (!commandName)
	{
		commandNameString = std::to_string(commandID);
		commandName = commandNameString.c_str();
	}

	if (!responseName)
	{
		responseNameString = std::to_string(commandID);
		responseName = responseNameString.c_str();
	}

	RCLCPP_WARN(logger, "Command %s failed with a %s state", commandName, responseName);

	switch (response.state)
	{
	case command_failed_missing_header: {
		header_missing_details_t missingHeaderDetails;
		if (response.read_args(missingHeaderDetails, logger))
		{
			RCLCPP_DEBUG(logger, "\tDevice Received %i, but it should be at least %i",
						 missingHeaderDetails.receivedSize, missingHeaderDetails.requiredSize);
		}
		break;
	}
	case command_failed_invalid_identifier: {
		invalid_command_identifier_details_t invalidIdentifierDetails;
		if (response.read_args(invalidIdentifierDetails, logger))
		{
			RCLCPP_DEBUG(logger, "\tDevice Received command %i and claims it's invalid", invalidIdentifierDetails.identifier);
		}
	}

	case command_failed_motion_driver_motor_error:
		report_motor_errors(response, logger);
		return;
	}
}