#pragma once

#include <memory>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>

#include "robot_control_handler.hpp"
#include "robot_control_interfaces/msg/set_device_state.hpp"
#include "robot_control_interfaces/srv/set_state.hpp"
#include "robot_usb_communication.hpp"

// This should just be a wrapper for ros2
struct robot_control_node : public rclcpp::Node
{
	robot_control_node();

	~robot_control_node();

  private:
	using set_state_interface = robot_control_interfaces::srv::SetState;
	using set_device_state_message = robot_control_interfaces::msg::SetDeviceState;

	void set_motion_target(const geometry_msgs::msg::Twist &msg);
	void set_device_state(const set_device_state_message &msg);

	void set_motion_state(const std::shared_ptr<set_state_interface::Request> request,
						  std::shared_ptr<set_state_interface::Response> response);

	std::atomic<bool> doRun;
	robot_control_handler robotController;
	std::shared_ptr<std::thread> communicationsThread;

	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr motionTargetSubscription;
	rclcpp::Subscription<set_device_state_message>::SharedPtr deviceStateSubscription;

	rclcpp::Service<set_state_interface>::SharedPtr setMotionEnableService;
};