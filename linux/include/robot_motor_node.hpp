#pragma once

#include <memory>

#include <geometry_msgs/msg/twist.hpp>
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>

#include "rclcpp_action/rclcpp_action.hpp"
#include "robot_control_handler.hpp"
#include "robot_control_interfaces/action/run_motor.hpp"
#include "robot_control_interfaces/msg/set_device_state.hpp"
#include "robot_control_interfaces/srv/get_feedback_parameters.hpp"
#include "robot_control_interfaces/srv/set_feedback_parameters.hpp"
#include "robot_control_interfaces/srv/set_state.hpp"
#include "robot_motor_handler.hpp"
#include "robot_usb_communication.hpp"

#include <variant>

// template <typename T>
// struct motor_action_handler;

// template <>
// struct motor_action_handler<robot_control_interfaces::action::RunMotor>
// {
// 	motor_action_handler(robot_motor_handler &handler, rclcpp::Node &parent)
// 		: handler(handler),
// 		  parent(parent)
// 	//   lock(lock)
// 	{}

// 	void execute(
// 		const std::shared_ptr<rclcpp_action::ServerGoalHandle<
// 			robot_control_interfaces::action::RunMotor>>,
// 		std::unique_lock<std::mutex> lock)
// 	{
// 	}

// 	// std::unique_lock<std::mutex> lock;
// 	rclcpp::Node &parent;
// 	robot_motor_handler &handler;
// };

struct robot_motor_node : public rclcpp::Node
{
	template <typename ActionT>
	auto create_action_server(const char *name)
	{
		using namespace std::placeholders;

		using action_goal = rclcpp_action::ServerGoalHandle<ActionT>;

		return rclcpp_action::create_server<ActionT>(
			this,
			name,
			std::bind(&robot_motor_node::handle_goal<ActionT>, this, _1, _2),
			std::bind(&robot_motor_node::handle_cancel<action_goal>, this, _1),
			std::bind(&robot_motor_node::handle_accepted<ActionT>, this, _1));
	}

	// TODO figure out how to get this im
	robot_motor_node(uint8_t targetMotor);

  private:
	using run_action = robot_control_interfaces::action::RunMotor;
	using set_feedback_parameters_service = robot_control_interfaces::srv::SetFeedbackParameters;
	using get_feedback_parameters_service = robot_control_interfaces::srv::GetFeedbackParameters;

	template <typename T>
	rclcpp_action::GoalResponse handle_goal(const rclcpp_action::GoalUUID &uuid,
											std::shared_ptr<const typename T::Goal> goal)
	{
		(void)uuid;
		if (actionLock.try_lock())
		{
			commandFinishTime = std::chrono::_V2::system_clock::now() + std::chrono::milliseconds(goal->duration);

			return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
		}
		// RCLCPP_INFO(this->get_logger(), "Received goal request with order %d", goal->order);

		return rclcpp_action::GoalResponse::REJECT;
	}

	template <typename T>
	rclcpp_action::CancelResponse handle_cancel(
		const std::shared_ptr<T> goal_handle)
	{
		// Nothing special needs to happen here
		RCLCPP_INFO(this->get_logger(), "Received request to cancel goal");
		(void)goal_handle;
		return rclcpp_action::CancelResponse::ACCEPT;
	}

	template <typename T>
	void handle_accepted(const std::shared_ptr<rclcpp_action::ServerGoalHandle<T>> goal_handle)
	{
		using server_goal_handler_type = rclcpp_action::ServerGoalHandle<T>;

		// using motion_action_handler_type = motor_action_handler<T>;
		std::unique_lock lock{actionLock, std::adopt_lock};

		using namespace std::placeholders;
		// currentActionData = motion_action_handler_type(handler, *this);
		// motion_action_handler_type &actionRef = std::get<motion_action_handler_type>(currentActionData);
		// this needs to return quickly to avoid blocking the executor, so spin up a new thread
		std::thread{
			std::bind(&robot_motor_node::execute, this, _1, _2), goal_handle, std::move(lock)}
			.detach();
	}

	void set_feedback_parameters(
		const std::shared_ptr<set_feedback_parameters_service::Request> request,
		std::shared_ptr<set_feedback_parameters_service::Response> response);

	void get_feedback_parameters(
		const std::shared_ptr<get_feedback_parameters_service::Request> request,
		std::shared_ptr<get_feedback_parameters_service::Response> response);

	using run_motor_action = robot_control_interfaces::action::RunMotor;

	// rclcpp_action
	void execute(
		const std::shared_ptr<rclcpp_action::ServerGoalHandle<run_motor_action>> goalHandle,
		std::unique_lock<std::mutex> locked);

	std::chrono::_V2::system_clock::time_point commandFinishTime;

	robot_motor_handler handler;

	std::mutex actionLock;

	rclcpp_action::Server<run_action>::SharedPtr action_server;
	rclcpp::Service<set_feedback_parameters_service>::SharedPtr setFeedbackParametersService;
	rclcpp::Service<get_feedback_parameters_service>::SharedPtr getFeedbackParametersService;

	// std::variant<std::monostate, motor_action_handler<run_action>> currentActionData;
};