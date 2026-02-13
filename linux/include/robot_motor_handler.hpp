#pragma once
#include "interfaces/motor_firmware.hpp"
#include "motor_command.hpp"

#include "robot_hardware/motion_interface.h"
#include "robot_hardware/motor_interface.h"

#include "robot_communication_handler.hpp"
#include "robot_usb_communication.hpp"

// This should be implemented as a pointer i
struct robot_motor_handler
{
	robot_motor_handler(rclcpp::Node &node, uint8_t motorID)
		: communicationsDevice(node),
		  logger(node.get_logger()),
		  motorID(motorID)

	{}

	/**
	 * @brief A command that does nothing expect prevent a communication timeout in the motor
	 *
	 * @return true Command processed without issue and response is available
	 * @return false
	 */
	bool keep_alive();

	/**
	 * @brief Get the motor communication timeout config for a motor
	 *
	 * @return command_result Details about the command execution
	 */
	bool get_communication_timeout_config(communication_timeout_config_packed &config);

	/**
	 * @brief Set communications timeout config for a specific motor
	 *
	 * @param behavior How the motor should behave when it times out
	 * @param periodMS How long to wait in milliseconds before motor declares a timeout
	 * @return command_result Details about the command execution
	 */
	bool set_communications_timeout_config(timeout_behavior_enum_t behavior, uint16_t periodMS);

	/**
	 * @brief Shutdown the motor
	 *
	 * @return command_result
	 */
	bool shutdown_motor();

	/**
	 * @brief Enable power to a motor
	 *
	 * @return command_result Details about the command execution
	 */
	bool arm();

	/**
	 * @brief Disable power to a motor
	 *
	 * @return command_result Details about the command execution
	 */
	bool disarm();

	/**
	 * @brief Get the state of the motor
	 *
	 * @return command_result Details about the command execution
	 */
	bool get_state(motor_state_packed &state);

	/**
	 * @brief Get the motion and modulation methods used to control motors movement
	 *
	 * @return command_result Details about the command execution
	 */
	bool get_control_config(motion_control_config &motionConfig);

	/**
	 * @brief Set the modulation method used to energize motor coils
	 *
	 * @param method Modulation method to use
	 * @return command_result Details about the command execution
	 */
	bool set_modulation_method(motor_control_modulation_method_t method);

	/**
	 * @brief Set the motion method the motor uses to control it's rotation
	 *
	 * @param method Motion method to use
	 * @return command_result Details about the command execution
	 */
	bool set_motion_method(motor_control_motion_control_method_t method);
	/**
	 * @brief Set the motion target the motor will attempt to reach
	 *
	 * @param target This can be interpreted as current, position, or velocity depending on motion method
	 * @return command_result Details about the command execution
	 */
	bool set_motion_target(float target);

	/**
	 * @brief Get any errors the motor might have
	 *
	 * Error codes:
	 *
	 * @return command_result Details about the command execution
	 */
	bool get_motor_error();

	/**
	 * @brief Get the pid parameters for a motor's feedback controller
	 *
	 *
	 * @return command_result Details about the command execution
	 */
	bool get_pid_parameters(
		feedback_controller_enum_t identifier,
		set_feedback_controller_parameters &parameters);

	/**
	 * @brief Set the pid parameters the motor will use for a feedback controller
	 *
	 * Result codes: Standard Results, invalid_enum
	 *
	 * @param identifier Identitier for target feedback controller
	 * @param parameters Pid parameters
	 * @return command_result Details about the command execution
	 */
	bool set_pid_parameters(
		feedback_controller_enum_t identifier,
		feedback_controller_parameters parameters);

	/**
	 * @brief Start measuring the performance for a feedback controller
	 *
	 * Error codes: invalid enum
	 *
	 * @param identifier Identifier for the target motor
	 * @param setValue Set value for the metrics test
	 * @param desiredAmplitude How close the actual value should be to stop measuring rise time
	 * @return command_result Details about the command execution
	 */
	bool start_measuring_pid_metrics(
		feedback_controller_enum_t identifier,
		float setValue,
		float desiredAmplitude);

	/**
	 * @brief Stop measuring the performance of a feedback controller
	 *
	 * @return command_result Details about the command execution
	 */
	bool stop_measuring_pid_metrics();

	/**
	 * @brief Get measured feedback metrics for a feedback controller
	 *
	 * @return command_result Details about the command execution
	 */
	bool get_pid_metrics(pid_performance_metrics_packed &metrics);

	/**
	 * @brief Get the constant for a low pass filter
	 *
	 * @param identifier Identifier for low pass filter
	 * @param constant Current constant for the selected filter
	 * @return command_result Details about the command execution
	 */
	bool get_low_pass_filter(low_pass_filter_enum_t identifier, float &constant);

	/**
	 * @brief Set the low pass filter constant for a constant
	 *
	 * @param identifier Identifier for low pass filter
	 * @param constant New constant value for the selected filter
	 * @return command_result Details about the command execution
	 */
	bool set_low_pass_filter(low_pass_filter_enum_t identifier, float constant);

	/**
	 * @brief Lock persistent settings storage on motor preventing them from being altered
	 *
	 * @return command_result Details about the command execution
	 */
	bool lock_persistent_settings();

	/**
	 * @brief Unlock persistent settings storage on motor allowing them them to be altered
	 *
	 * @return command_result Details about the command execution
	 */
	bool unlock_persistent_settings();

	/**
	 * @brief Save motor's current settings allowing them to persist between power cycles
	 *
	 * @return command_result Indicates whether command executed successfully
	 */
	bool save_settings();

	/**
	 * @brief Loads settings stored on persistent storage
	 *
	 * @param forceDefault Have device load default as if no settings are present in persistent storage
	 * @return command_result
	 */
	bool load_settings(bool forceDefault);

	/**
	 * @brief Clear settings stored on persistent storage
	 *
	 * @return command_result
	 */
	bool clear_persistent_settings();

	/**
	 * @brief Have the motor turn on or off it's lights if it has any
	 *
	 * @param enableLowerLight State of the upper light
	 * @param enableUpperLight State of the lower light
	 * @return command_result Details about the command execution
	 */
	bool set_light_state(
		bool enableLowerLight,
		bool enableUpperLight, uint8_t indicatorLight);

	/**
	 * @brief Have the motor turn on or off it's lights if it has any
	 *
	 * @param indicatorLightUsage Set the usage of the indicator light
	 * @return command_result Details about the command execution
	 */
	bool set_indicator_light_usage(indicator_light_usage_enum_t indicatorLightUsage);

  private:
	// template<
	template <typename... CommandArgsT, typename... ResponseArgsT>
	bool send_motor_command(const motor_command<CommandArgsT...> command,
							direct_motor_command_response<ResponseArgsT...> &motorResponse, int32_t timeout)
	{
		device_response response;

		if(!communicationsDevice.is_good())
		{
			if(!communicationsDevice.attempt_open())
			{
			
				RCLCPP_WARN(logger, "Failed to open communication device");
				return false;
			}
				
			if(!communicationsDevice.send_command(controller_command<>(ENABLE_MOTOR_COMMAND_PASSTHROUGH), response, timeout, logger)){
				RCLCPP_WARN(logger, "Failed to enable motion passthrough");

				return false;

			}
		}

		if (!communicationsDevice.send_command(command, response, timeout, logger))
		{
			return false;
		}

		// TODO figure out how to have this handle incomplete reads
		if (!response.read_args(motorResponse, logger))
		{
			// TODO attempt read

			// With this one
			return false;
		}

		// Check motor id received
		if (motorResponse.motor != get<0>(command.commandData.args))
		{
			RCLCPP_WARN(logger, "Motor command mismatch sent %i, received %i", motorResponse.motor, get<0>(command.commandData.args));
			return false;
		}

		if (motorResponse.state != 0)
		{
			RCLCPP_WARN(logger, "Motor command returned error code %i", motorResponse.state);
			// TODO
			return false;
		}

		return true;
	}

	template <typename... ArgsT>
	bool send_command(const motor_command<ArgsT...> command, int32_t timeout);

	template <typename ResponseT, typename... ArgsT>
	bool send_command(const motor_command<ArgsT...> command, ResponseT &responseObject, int32_t timeout);

	uint8_t motorID;
	robot_communication_handler &communicationsDevice;
	rclcpp::Logger logger;
};

template <typename... ArgsT>
bool robot_motor_handler::send_command(motor_command<ArgsT...> command, int32_t timeout)
{
	using direct_response = direct_motor_command_response<>;

	// TODO implement reading of direct motor command
	direct_response response;
	// direct_response motorResponse;

	if (!send_motor_command(command, response, timeout))
	{
		return false;
	}

	return true;
}

template <typename ResponseT, typename... ArgsT>
bool robot_motor_handler::send_command(motor_command<ArgsT...> command, ResponseT &responseObject, int32_t timeout)
{
	using direct_response = direct_motor_command_response<ResponseT>;

	direct_response response;

	if (!send_motor_command(command, response, timeout))
	{
		return false;
	}
	responseObject = response.args;
	return true;
}