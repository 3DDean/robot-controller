#include "robot_motor_node.hpp"

robot_motor_node::robot_motor_node(uint8_t targetMotor)
	: Node("robot_motor_node"),
	  handler(*this, targetMotor)
{
	using namespace std::placeholders;

	this->action_server = create_action_server<run_action>("run_motor");
}

void robot_motor_node::execute(
	const std::shared_ptr<rclcpp_action::ServerGoalHandle<run_motor_action>> goalHandle,
	std::unique_lock<std::mutex> locked)
{
	RCLCPP_INFO(this->get_logger(), "Executing goal");
	rclcpp::Rate loop_rate(15);
	const auto goal = goalHandle->get_goal();

	auto feedback = std::make_shared<run_motor_action::Feedback>();

	// Why does this have only status code
	auto result = std::make_shared<run_motor_action::Result>();

	if (!handler.set_motion_method(goal->mode))
	{
		result->result_code = -1;
		goalHandle->abort(result);

		RCLCPP_WARN(this->get_logger(), "Failed to set motion method");
		return;
	}

	if (!handler.set_motion_target(goal->setpoint))
	{
		result->result_code = -1;
		goalHandle->abort(result);

		RCLCPP_INFO(this->get_logger(), "Failed to set motion target");
		return;
	}

	if (!handler.arm())
	{
		result->result_code = -1;
		goalHandle->abort(result);

		RCLCPP_INFO(this->get_logger(), "Failed to set arm motor");
		return;
	}

	while (commandFinishTime > std::chrono::_V2::system_clock::now() && rclcpp::ok())
	{
		if (goalHandle->is_canceling())
		{
			result->result_code = 0;

			goalHandle->canceled(result);
			RCLCPP_INFO(this->get_logger(), "Goal canceled");
			return;
		}

		motor_state_packed motorState;
		if (!handler.get_state(motorState))
		{
			RCLCPP_INFO(this->get_logger(), "Failed to set motion target");
		}

		if (motorState.isArmed == disarmed_motor_control_state)
		{
			result->result_code = -1;
			goalHandle->abort(result);

			RCLCPP_INFO(this->get_logger(), "Failed to set arm motor");
			return;
		}
		else
		{
			RCLCPP_INFO(this->get_logger(), "Motor voltage %f, current %f, odometry %i", motorState.voltage, motorState.current, motorState.odometry);
		}

		feedback->status_code = 0;
		goalHandle->publish_feedback(feedback);

		loop_rate.sleep();
	}

	// Check if goal is done
	if (rclcpp::ok())
	{
		result->result_code = 0;
		goalHandle->succeed(result);
		RCLCPP_INFO(this->get_logger(), "Goal succeeded");
	}
}