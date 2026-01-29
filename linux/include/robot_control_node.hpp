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
	robot_control_node()
		: Node("robot_control_node"),
		  robotController(*this)
	{
		doRun = true;
		RCLCPP_WARN(this->get_logger(), "Starting node");
		communicationsThread = std::make_shared<std::thread>(
			[this]()
			{
				RCLCPP_WARN(this->get_logger(), "Starting loop");

				while (doRun)
				{
					this->robotController.update();
				}
			});

		// motionTargetSubscription = this->create_subscription<geometry_msgs::msg::Twist>(
		// 	"motion_target", 10, std::bind(&robot_control_node::set_motion_target, this, _1));
	}

	~robot_control_node()
	{
		doRun = false;
		communicationsThread->join();
	}

  private:
	void set_motion_target(const geometry_msgs::msg::Twist &msg)
	{
	}

	rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr motionTargetSubscription;
	std::atomic<bool> doRun;
	robot_control_handler robotController;
	std::shared_ptr<std::thread> communicationsThread;
};