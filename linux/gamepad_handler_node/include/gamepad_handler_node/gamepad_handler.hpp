#pragma once
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joy.hpp>

#include "robot_control_interfaces/msg/set_device_state.hpp"
#include <rclcpp/rclcpp.hpp>

enum gamepad_button_enum
{
	gamepad_a = 0,	   // (CROSS)
	gamepad_b = 1,	   // (CIRCLE)
	gamepad_x = 2,	   // (SQUARE)
	gamepad_y = 3,	   // (TRIANGLE)
	gamepad_back = 4,  // (SELECT)
	gamepad_guide = 5, // (Middle/Manufacturer Button)
	gamepad_start = 6,
	gamepad_left_stick = 7,
	gamepad_right_stick = 8,
	gamepad_left_shoulder = 9,
	gamepad_right_shoulder = 10,
	gamepad_dpad_up = 11,
	gamepad_dpad_down = 12,
	gamepad_dpad_left = 13,
	gamepad_dpad_right = 14,
	gamepad_misc1 = 15,	   // (Depends on the controller manufacturer, but is usually at a similar location on the controller as back/start)
	gamepad_paddle1 = 16,  // (Upper left, facing the back of the controller if present)
	gamepad_paddle2 = 17,  // (Upper right, facing the back of the controller if present)
	gamepad_paddle3 = 18,  // (Lower left, facing the back of the controller if present)
	gamepad_paddle4 = 19,  // (Lower right, facing the back of the controller if present)
	gamepad_touchpad = 20, // (If present. Button status only)
};

enum gamepad_axis_enum
{
	gamepad_left_x = 0,
	gamepad_left_y = 1,
	gamepad_right_x = 2,
	gamepad_right_y = 3,
	gamepad_trigger_left = 4,
	gamepad_trigger_right = 5,
};

class gamepad_handler_node : public rclcpp::Node
{
	using joy_message = sensor_msgs::msg::Joy;
	using twist_message = geometry_msgs::msg::Twist;
	using set_device_state_message = robot_control_interfaces::msg::SetDeviceState;

  public:
	gamepad_handler_node()
		: Node("gamepad_handler_node"),
		  inputMap{
			  .throttle = gamepad_trigger_right,
			  .rotation = gamepad_right_x,

			  .toggleHeadlights = gamepad_dpad_down,
			  .toggleMotionOutputEnable = gamepad_dpad_up,

			  .activateHorn = gamepad_a,

			  // Break could possibly be also assigned to an axis
			  .activateBreak = gamepad_right_shoulder,
		  }
	{
		joySubscriber = this->create_subscription<joy_message>(
			"joy", 10, std::bind(&gamepad_handler_node::joy_callback, this, std::placeholders::_1));

		// "motion_target"
		// twistPublisher =
		twistPublisher = this->create_publisher<twist_message>("motion_target", 10);

		motionStatePublisher = this->create_publisher<set_device_state_message>("motion_device_state", 10);
	}

  private:
	void joy_callback(const joy_message &msg)
	{

		parse_gamepad_message(msg);
		// Convert joy callback into twist callback
	}

	void process_axis_input()
	{
	}

	void parse_gamepad_message(const joy_message &msg)
	{
		auto processAxisInput = [msg](gamepad_axis_enum binding, float &destination)
		{
			try
			{
				float input = msg.axes.at(binding);
				bool hasChange = input != destination;
				destination = input;

				return hasChange;
			}
			catch (const std::out_of_range &ex)
			{
				// std::cerr << e.what() << '\n';
			}
			return false;
		};

		auto processButtonToggle = [msg](gamepad_button_enum binding, bool &destination, bool lastState)
		{
			try
			{
				int32_t input = msg.buttons.at(binding);
				if (lastState == 0 && input == 1)
				{
					destination = !destination;
					return true;
				}
			}
			catch (const std::out_of_range &ex)
			{
			}
			return false;
		};

		auto processButtonPress = [msg](gamepad_button_enum binding, bool &destination)
		{
			try
			{
				int32_t input = msg.buttons.at(binding);
				bool lastDestValue = destination;
				destination = input;

				return input ? true : false;
			}
			catch (const std::out_of_range &ex)
			{
				// std::cerr << e.what() << '\n';
			}
			return false;
		};

		bool hasThrottleUpdate = false;

		hasThrottleUpdate |= processAxisInput(inputMap.throttle, throttle);
		hasThrottleUpdate |= processAxisInput(inputMap.rotation, rotation);

		// IDK how to implement this
		bool motionOutputStateUpdate = processButtonToggle(inputMap.toggleMotionOutputEnable,
														   ArmState, lastArmStateInput);

		bool lightStateUpdate = processButtonToggle(inputMap.toggleHeadlights, lightState, lastLightStateInput);

		bool hornState = processButtonPress(inputMap.activateHorn, hornState);
		// button_input activateHorn;
		bool breakState = processButtonPress(inputMap.activateBreak, breakState);

		// Break could possibly be also assigned to an axis
		// button_input activateBreak;

		// msg.buttons.at(gamepad_dpad_down);

		// msg.axes.at(gamepad_trigger_right);
		// msg.axes.at(gamepad_right_x);
		if (breakState)
		{
			RCLCPP_WARN(this->get_logger(), "Breaking node");
			auto message = twist_message();

			message.linear = geometry_msgs::msg::Vector3();
			message.linear.x = throttle;

			message.angular = geometry_msgs::msg::Vector3();
			message.angular.x = rotation;

			twistPublisher->publish(message);
		}
		else if (hasThrottleUpdate)
		{
			RCLCPP_WARN(this->get_logger(), "Breaking node, Linear %f, Rotation %f", throttle, rotation);

			// twist_message message;
			auto message = twist_message();

			message.linear = geometry_msgs::msg::Vector3();
			message.linear.x = throttle * 5;

			message.angular = geometry_msgs::msg::Vector3();
			message.angular.z = rotation * 5;

			twistPublisher->publish(message);
		}

		// if(motionOutputStateUpdate)
		{
			// Call set motion state
			auto message = set_device_state_message();
			message.state = motionOutputStateUpdate | lightStateUpdate << 1 | hornState << 2;
			motionStatePublisher->publish(message);
		}
	}

	rclcpp::Subscription<joy_message>::SharedPtr joySubscriber;
	rclcpp::Publisher<twist_message>::SharedPtr twistPublisher;

	rclcpp::Publisher<set_device_state_message>::SharedPtr motionStatePublisher;
	// rclcpp::Publisher<set_device_state_message>::SharedPtr lightStatePublisher;
	// rclcpp::Publisher<set_device_state_message>::SharedPtr hornStatePublisher;
	// rclcpp::Publisher<set_device_state_message>::SharedPtr breakStatePublisher;

	float throttle;
	float rotation;

	bool lastArmStateInput;
	bool ArmState;

	bool lastLightStateInput;
	bool lightState;

	bool hornState;
	bool breakState;

	struct toggle_input
	{
		bool lastState;
	};

	struct input_mapping
	{
		using axis_input = gamepad_axis_enum;
		using button_input = gamepad_button_enum;

		axis_input throttle;
		axis_input rotation;

		button_input toggleHeadlights;
		button_input toggleMotionOutputEnable;

		button_input activateHorn;

		// Break could possibly be also assigned to an axis
		button_input activateBreak;
	};

	input_mapping inputMap;
	// Horn state
	// Light state
	// Arm state
	// TODO figure out axis mappings
};
