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
	if (!communicationsDevice.send_command(controller_command<>(GET_MOTION_DRIVER_ERROR), response, timeout, logger))
		return false;

	communicationsDevice.report_error(0, *(device_response *)&response.args, logger);

	// Check args
	if (!communicationsDevice.send_command(controller_command<>(CLEAR_MOTION_DRIVER_ERROR), response, timeout, logger))
		return false;

	if (!communicationsDevice.send_command(controller_command<>(REINITIALIZE_MOTOR_MOTION_DRIVER), response, timeout, logger))
		return false;

	return true;
}