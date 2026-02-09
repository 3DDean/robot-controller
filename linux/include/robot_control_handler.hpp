#pragma once

#include <chrono>
#include <string>

#include "libusb.hpp"
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>

#include "concurrent_variable.hpp"
#include "interfaces/motor_firmware.hpp"
#include "interfaces/pico_robot_controller.hpp"
#include "robot_command.hpp"
#include "robot_hardware/motion_interface.h"
#include "robot_usb_communication.hpp"
#include <condition_variable>
#include "robot_communication_handler.hpp"

struct vec3
{
	float x, y, z;
};

struct imu
{
	vec3 accelerometer;
	vec3 gyroscope;
};

/*
	The way hardware initialization should work is that it should be based off of the robot state

*/

struct quaternion
{
	float x;
	float y;
	float z;
	float w;
};

struct velocity_target
{
	vec3 linear;
	vec3 rotational;
};

// struct orientation_target
// {
// 	vec3 translation;
// 	quaternion rotation;
// };

// struct motion_controller_state
// {
// 	bool motionArmed;
// 	bool motorPassthroughEnabled;

// 	bool lightState;
// 	bool hornState;
// 	bool breakState;

// 	velocity_target velocityTarget;
// 	orientation_target orientationTarget;
// };

inline bool operator==(const motion_driver_state_t state1, const motion_driver_state_t state2)
{
	if (state1.isArmed != state2.isArmed)
		return false;

	// Skip disarm reason member as that is just a member meant for debug/informational purposes

	if (state1.state != state2.state)
		return false;

	return true;
}

inline bool operator!=(const motion_driver_state_t state1, const motion_driver_state_t state2)
{
	return !(state1 == state2);
}

struct motion_controller_config
{
	bool isOrientable;
};

// Number of motors for the motor driver

struct robot_control_handler
{
	using communication_time_point =
		std::chrono::time_point<std::chrono::_V2::system_clock, std::chrono::milliseconds>;

	constexpr uint32_t get_period(uint32_t hertz) const
	{
		return hertz / 1000;
	}

	robot_control_handler(rclcpp::Node &node);

	void schedule_next_update(const uint32_t timeMS);

	/**
	 * @brief Send updates to device
	 *
	 */
	void update();

	/**
	 * @brief Set the device's motion target
	 *
	 * @param target
	 */
	void set_motion_target(velocity_target target);

	/**
	 * @brief Set the device's orientation target, if applicable
	 *
	 * @param target
	 */
	void set_orientation_target(orientation_target target);

	/**
	 * @brief Set the device's motion output state
	 *
	 * @param enabled Target state
	 */
	void set_motion_output_state(bool enabled);

	/**
	 * @brief Set the device's light state
	 *
	 * @param enable Target state
	 */
	void set_light_state(bool enable);

	/**
	 * @brief Set the device's horn state object
	 *
	 * @param enable Target state
	 */
	void set_horn_state(bool enable);

	/**
	 * @brief Notify processing thread so it can start processing
	 *
	 */
	void notify();

  private:

	template <typename... ArgsT>
	bool send_command(controller_command<ArgsT...> command, int32_t timeout);

	template <typename ResponseT, typename... ArgsT>
	bool send_command(controller_command<ArgsT...> command, ResponseT &responseObject, int32_t timeout);

	bool open_communications();

	bool get_motion_state(motion_driver_state_t &deviceState, uint32_t timeout);

	bool get_velocity_target(velocity_target &velocityTarget, uint32_t timeout);

	bool set_velocity_target(velocity_target &velocityTarget, uint32_t timeout);

	bool set_motion_driver_output_state(bool enabled, uint32_t timeout);

	bool disable_direct_motor_command(uint32_t timeout);

	bool handle_motion_error(uint32_t timeout);

	std::condition_variable hasCommand;
	std::mutex commandMutex;

	uint32_t failedOpenDelay;
	uint32_t statusFailureDelay;
	uint32_t genericCommandErrorDelay;
	uint32_t initializationDelay;

	std::chrono::milliseconds statusPeriod;
	std::chrono::_V2::system_clock::time_point nextStatus;

	robot_communication_handler communicationsDevice;
	concurrent_variable<motion_driver_state_t> targetMotionState;

	concurrent_variable<velocity_target> velocityTarget;
	concurrent_variable<orientation_target_t> orientationTarget;

	// This is for controlling timeouts from the controlling device
	concurrent_variable<std::chrono::_V2::system_clock::time_point> controllerCommandTimeoutTime;
	std::chrono::milliseconds communicationTimeoutPeriod;

	rclcpp::Logger logger;
};


template <typename... ArgsT>
bool robot_control_handler::send_command(controller_command<ArgsT...> command, int32_t timeout)
{
	device_response response;

	if (!communicationsDevice.send_command(command, response, timeout, logger))
	{
		return false;
	}

	return true;
}

template <typename ResponseT, typename... ArgsT>
bool robot_control_handler::send_command(controller_command<ArgsT...> command, ResponseT &responseObject, int32_t timeout)
{
	device_response response;

	if (!communicationsDevice.send_command(command, response, timeout, logger))
	{
		return false;
	}

	return response.read_args(responseObject, logger);
}