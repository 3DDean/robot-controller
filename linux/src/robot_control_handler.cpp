#include "robot_control_handler.hpp"
#include "robot_hardware/motion_interface.h"

robot_control_handler::robot_control_handler(rclcpp::Node &node)
	: communicationsDevice(node),
	  logger(node.get_logger()),
	  statusPeriod(get_period(60)),
	  failedOpenDelay(100),
	  statusFailureDelay(20),
	  genericCommandErrorDelay(20),
	  initializationDelay(20),
	  targetMotionState((motion_driver_state_t){
		  .isArmed = false,
		  .disarmReason = 0,
		  .state = motion_driver_ready}),
	  velocityTarget((velocity_target){
		  .linear = {.x = 0, .y = 0, .z = 0},
		  .rotational = {.x = 0, .y = 0, .z = 0}}),
	  orientationTarget((orientation_target_t){
		  .position = {.x = 0, .y = 0, .z = 0},
		  .rotation = {.x = 0, .y = 0, .z = 0, .w = 0}}),
	  controllerCommandTimeoutTime(std::chrono::_V2::system_clock::now()),
	  communicationTimeoutPeriod(250)
{
	RCLCPP_DEBUG(logger, "Starting robot controller");
}

void robot_control_handler::schedule_next_update(const uint32_t timeMS)
{
	nextStatus = std::chrono::_V2::system_clock::now() + std::chrono::milliseconds(timeMS);
}

// This loop
void robot_control_handler::update()
{
	std::unique_lock lock(commandMutex);
	hasCommand.wait_until(lock, nextStatus);

	{
		std::chrono::_V2::system_clock::time_point commandTimeoutTime = controllerCommandTimeoutTime;
		if (commandTimeoutTime < std::chrono::_V2::system_clock::now())
		{
			set_motion_target(
				(velocity_target){
					.linear = {.x = 0, .y = 0, .z = 0},
					.rotational = {.x = 0, .y = 0, .z = 0}});
		}
	}

	if (!communicationsDevice.is_good())
	{
		RCLCPP_DEBUG(logger, "Attempting to open device");
		if (!communicationsDevice.attempt_open())
		{
			schedule_next_update(failedOpenDelay);
			return;
		}
	}

	uint32_t commandTimeout = 50;
	uint32_t errorHandlingTimeout = 500;

	motion_driver_state_t motionState;
	if (!get_motion_state(motionState, commandTimeout))
	{
		schedule_next_update(statusFailureDelay);
		return;
	}

	motion_driver_state_t targetMotionStateValue = targetMotionState;

	if (motionState != targetMotionStateValue)
	{
		if (motionState.state != targetMotionStateValue.state)
		{
			switch (motionState.state)
			{
			case motion_driver_awaiting_initializing:
			case motion_driver_initializing: {
				schedule_next_update(initializationDelay);
				return;
			}

			case motion_driver_ready:
				break;
			case motion_driver_failure:
				if (!handle_motion_error(errorHandlingTimeout))
				{
					schedule_next_update(genericCommandErrorDelay);
					return;
				}
				// Get and attempt to clear error
				break;
			case motion_driver_motor_timeout:
				// Do nothing, but this could allow for the motion driver to do the thing
				RCLCPP_WARN(logger, "Motor timeout error");
				return;

			case motion_driver_motor_passthrough_enabled:
				if (!disable_direct_motor_command(commandTimeout))
				{
					schedule_next_update(genericCommandErrorDelay);
					return;
				}

				// Disable motion driver passthrough
				break;

			default:
				break;
			}
		}

		if (motionState.isArmed != targetMotionStateValue.isArmed)
		{
			set_motion_driver_output_state(targetMotionStateValue.isArmed, commandTimeout);
		}
	}

	velocity_target deviceVelocityTarget;
	if (!get_velocity_target(deviceVelocityTarget, commandTimeout))
	{
		schedule_next_update(genericCommandErrorDelay);
		return;
	}

	velocity_target velocityTargetValue = velocityTarget;

	// Technically speaking this only works for the differential driver
	if (deviceVelocityTarget.linear.x != velocityTargetValue.linear.x ||
		deviceVelocityTarget.rotational.z != velocityTargetValue.rotational.z)
	{
		if (!set_velocity_target(velocityTargetValue, commandTimeout))
		{
			schedule_next_update(genericCommandErrorDelay);
			return;
		}
	}

	if (nextStatus < std::chrono::_V2::system_clock::now())
		nextStatus += statusPeriod;
}

void robot_control_handler::notify()
{
	controllerCommandTimeoutTime = std::chrono::_V2::system_clock::now() + communicationTimeoutPeriod;

	hasCommand.notify_one();
}

void robot_control_handler::set_motion_output_state(bool enabled)
{
	{
		std::unique_lock lock = targetMotionState.lock();
		targetMotionState.obj.isArmed = enabled;
	}
}

void robot_control_handler::set_light_state(bool enable)
{
}

void robot_control_handler::set_horn_state(bool enable)
{
}

void robot_control_handler::set_motion_target(velocity_target target)
{
	velocityTarget = target;
}

void robot_control_handler::set_orientation_target(orientation_target target)
{
	orientationTarget = target;
}

bool robot_control_handler::open_communications()
{
	if (!communicationsDevice.attempt_open())
		return false;
	return true;
}

void robot_control_handler::report_motor_error_detail(uint8_t motorResult, uint8_t *&args, uint8_t *end)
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

			report_motor_error_detail(details->commandId, args, end);
		}
		else
		{
			RCLCPP_WARN(logger, "\t\tFailed to read details");
		}
		break;
	}
	}
}

void robot_control_handler::report_motor_errors(device_response &response)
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
		report_motor_error_detail(motorResult, argsDetails, end);
	}
}

void robot_control_handler::report_error(uint32_t commandID, device_response &response)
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
		report_motor_errors(response);
		return;
	}
}

bool robot_control_handler::get_motion_state(motion_driver_state_t &deviceState, uint32_t timeout)
{
	controller_command<> command(GET_MOTION_DRIVER_STATE);

	if (!send_command(command, deviceState, timeout))
	{
		return false;
	}

	return true;
}

bool robot_control_handler::get_velocity_target(velocity_target &velocityTarget, uint32_t timeout)
{
	controller_command<> command(GET_VELOCITY_TARGET_MOTION_DRIVER);

	if (!send_command(command, velocityTarget, timeout))
	{
		return false;
	}

	return true;
}

bool robot_control_handler::set_velocity_target(velocity_target &velocityTarget, uint32_t timeout)
{
	controller_command command(SET_VELOCITY_TARGET_MOTION_DRIVER, velocityTarget);

	if (!send_command(command, timeout))
	{
		return false;
	}

	return true;
}
bool robot_control_handler::set_motion_driver_output_state(bool enabled, uint32_t timeout)
{
	if (enabled == armed_motion_driver)
		return send_command(controller_command<>(ARM_MOTION_DRIVER), timeout);

	return send_command(controller_command<>(DISARM_MOTION_DRIVER), timeout);
}

bool robot_control_handler::disable_direct_motor_command(uint32_t timeout)
{
	return send_command(controller_command<>(DISABLE_MOTOR_COMMAND_PASSTHROUGH), timeout);
}

bool robot_control_handler::handle_motion_error(uint32_t timeout)
{
	device_response response;
	if (!send_command_common(controller_command<>(GET_MOTION_DRIVER_ERROR), response, timeout))
		return false;

	report_error(0, *(device_response *)&response.args);

	// Check args
	if (!send_command_common(controller_command<>(CLEAR_MOTION_DRIVER_ERROR), response, timeout))
		return false;

	if (!send_command_common(controller_command<>(REINITIALIZE_MOTOR_MOTION_DRIVER), response, timeout))
		return false;

	return true;
}