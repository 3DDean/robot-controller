#pragma once

#include <memory>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>

#include "robot_usb_communication.hpp"
#include "robot_control_handler.hpp"

// This should just be a wrapper for ros2
struct robot_control_node : public rclcpp::Node
{
	robot_control_node();

	~robot_control_node();

  private:
	void set_motion_target(const geometry_msgs::msg::Twist &msg);

	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr motionTargetSubscription;
	std::atomic<bool> doRun;
	robot_control_handler robotController;
	std::shared_ptr<std::thread> communicationsThread;
};