#include "robot_motor_node.hpp"

robot_motor_node::robot_motor_node(uint8_t targetMotor)
	: Node("robot_motor_node"),
	  handler(*this, targetMotor)
{
	using namespace std::placeholders;

	this->action_server = create_action_server<run_action>("run_motor");

	setFeedbackParametersService = this->create_service<set_feedback_parameters_service>(
		"set_feedback_parameters",
		std::bind(&robot_motor_node::set_feedback_parameters, this, std::placeholders::_1, std::placeholders::_2));

	getFeedbackParametersService = this->create_service<get_feedback_parameters_service>(
		"get_feedback_parameters",
		std::bind(&robot_motor_node::get_feedback_parameters, this, std::placeholders::_1, std::placeholders::_2));
}

void robot_motor_node::set_feedback_parameters(
	const std::shared_ptr<set_feedback_parameters_service::Request> request,
	std::shared_ptr<set_feedback_parameters_service::Response> response)
{
	std::unique_lock lock(actionLock, std::try_to_lock);
	if (!lock)
	{
		response->result = -2;
		return;
	}

	feedback_controller_parameters parameters{
		.proportionalGain = request->parameters.proportional_gain,
		.integratorGain = request->parameters.integrator_gain,
		.differentiatorGain = request->parameters.differentiator_gain,

		.lowPassFilterTimeConstant = request->parameters.low_pass_filter_time_constant,

		.rampLimit = request->parameters.ramp_limit,

		.outputLimit = (limit_packed){
			.min = request->parameters.output_limit.min,
			.max = request->parameters.output_limit.max,
		},
		.integratorLimit = (limit_packed){
			.min = request->parameters.integrator_limit.min,
			.max = request->parameters.integrator_limit.max,
		}};

	if (!handler.set_pid_parameters(request->target_controller, parameters))
	{
		RCLCPP_INFO(this->get_logger(), "Failed to set pid parameters");
		response->result = -1;
		return;
	}
	response->result = 0;
}

void robot_motor_node::get_feedback_parameters(
	const std::shared_ptr<get_feedback_parameters_service::Request> request,
	std::shared_ptr<get_feedback_parameters_service::Response> response)
{
	std::unique_lock lock(actionLock, std::try_to_lock);
	if (!lock)
	{
		response->result = -2;
		return;
	}

	set_feedback_controller_parameters feedbackParameters;
	if (!handler.get_pid_parameters(request->target_controller, feedbackParameters))
	{
		response->result = -1;

		RCLCPP_INFO(this->get_logger(), "Failed to get pid parameters");
		return;
	}

	response->result = 0;

	response->parameters.proportional_gain = feedbackParameters.parameters.proportionalGain;
	response->parameters.integrator_gain = feedbackParameters.parameters.integratorGain;
	response->parameters.differentiator_gain = feedbackParameters.parameters.differentiatorGain;

	response->parameters.low_pass_filter_time_constant = feedbackParameters.parameters.lowPassFilterTimeConstant;

	response->parameters.ramp_limit = feedbackParameters.parameters.rampLimit;

	response->parameters.output_limit.min = feedbackParameters.parameters.outputLimit.min;
	response->parameters.output_limit.max = feedbackParameters.parameters.outputLimit.max;

	response->parameters.integrator_limit.min = feedbackParameters.parameters.integratorLimit.min;
	response->parameters.integrator_limit.max = feedbackParameters.parameters.integratorLimit.max;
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
