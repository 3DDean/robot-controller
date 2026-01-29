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

	// motionTargetSubscription = this->create_subscription<geometry_msgs::msg::Twist>(
	// 	"motion_target", 10, std::bind(&robot_control_node::set_motion_target, this, _1));
}

robot_control_node::~robot_control_node()
{
	doRun = false;
	communicationsThread->join();
}

void robot_control_node::set_motion_target(const geometry_msgs::msg::Twist &msg)
{
}