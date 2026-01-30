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

	setMotionEnableService =
		this->create_service<set_state_interface>("set_motion_state",
												  std::bind(&robot_control_node::set_motion_state, this, std::placeholders::_1, std::placeholders::_2));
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
			.x = static_cast<float>(msg.linear.x),
			.y = static_cast<float>(msg.linear.y),
			.z = static_cast<float>(msg.linear.z),
		},
		.rotational {
			.x = static_cast<float>(msg.angular.x),
			.y = static_cast<float>(msg.angular.y),
			.z = static_cast<float>(msg.angular.z),
		}
	};

	robotController.set_motion_target(target);
}

void robot_control_node::set_motion_state(const std::shared_ptr<set_state_interface::Request> request,
										  std::shared_ptr<set_state_interface::Response> response)
{
	robotController.set_motion_output_state(request->state ? 1 : 0);
	response->result = true;
}
