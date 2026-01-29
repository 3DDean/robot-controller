#include "robot_control_node.hpp"

robot_control_node::robot_control_node()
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

	motionTargetSubscription = this->create_subscription<geometry_msgs::msg::Twist>(
		"motion_target", 10, std::bind(&robot_control_node::set_motion_target, this, std::placeholders::_1));
}

robot_control_node::~robot_control_node()
{
	doRun = false;
	communicationsThread->join();
}

void robot_control_node::set_motion_target(const geometry_msgs::msg::Twist &msg)
{
	velocity_target target{
		.linear{
			.x = msg.linear.x,
			.y = msg.linear.y,
			.z = msg.linear.z
		},
		.rotational {
			.x = msg.angular.x,
			.y = msg.angular.y,
			.z = msg.angular.z
		}
	};

	robotController.set_motion_target(target);
}