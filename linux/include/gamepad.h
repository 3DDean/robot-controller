#pragma once
#include "bitfeild.hpp"
#include "circular_buffer.hpp"
#include "log.hpp"
#include <cstdint>
#include <functional>
#include <iostream>
#include <linux/input.h>
#include <unordered_map>
#include <vector>

enum gamepad_input
{
	thumb_left_axis_x, // ABS_X
	thumb_left_axis_y, // ABS_Y

	thumb_right_axis_x,
	thumb_right_axis_y,

	trigger_left_press_axis, // ABS_
	trigger_right_press_axis,

	dpad_axis_x,
	dpad_axis_y,

	thumb_left_button,	// Thumb button
	thumb_right_button, // Thumb button

	bumper_left_button,
	bumper_right_button,

	trigger_left_button,
	trigger_right_button,

	a_button,
	b_button,
	x_button,
	y_button,
	start_button,
	select_button,
	mode_button,

	dpad_up_button,
	dpad_down_button,
	dpad_right_button,
	dpad_left_button,

	gamepad_input_count,
};

struct button_mapping
{
	gamepad_input code;
	uint32_t actionId;
};

struct axis_mapping
{
	gamepad_input code;
	uint32_t actionId;
	bool centerAlign;
};

struct input_map
{
	gamepad_input code;
	uint32_t actionId;
	bool centerAlign;
};

struct linux_input
{
	constexpr linux_input()
		: type(0), code(0) {}

	linux_input(const linux_input &) = default;
	linux_input(const uint16_t type, const uint16_t code)
		: type(type), code(code)
	{}

	bool operator==(const linux_input other) const
	{
		return type == other.type &&
			   code == other.code;
	}
	~linux_input() {}

	uint16_t type;
	uint16_t code;
};

namespace std
{
template <>
struct hash<linux_input>
{
	size_t operator()(const linux_input &input) const
	{
		return hasher(*(const uint32_t *)&input);
	}

	hash<uint32_t> hasher;
};
} // namespace std

int get_native_input_code(gamepad_input input, linux_input &native);

struct input_action
{
	uint32_t id;
	union {
		float axisValue;
		uint8_t buttonValue;
	};
};

struct axis_details
{
	axis_details() {}

	axis_details(uint32_t actionId,
				 float range,
				 float midpoint,
				 float deadzone)
		: actionId(actionId),
		  range(range),
		  midpoint(midpoint),
		  // This is called flat in input_absinfo
		  deadzone(deadzone)
	{
	}

	~axis_details(){};

	uint32_t actionId;
	float range;
	float midpoint;

	// This is called flat in input_absinfo
	float deadzone;

	input_action operator()(int value) const
	{
		return input_action{
			.id = actionId,
			.axisValue = ((float)value - midpoint) / range};
	}
};
bool pop_action(input_action *action);

struct input_device
{
	input_device();
	input_device(int fileDescriptor, std::vector<input_map> &);

	bool is_good();
	int poll_events();

	bool pop_action(input_action &action)
	{
		return buffer.pop(action);
	}

  private:
	int check_for_events();

	void close_descriptor();

	int fileDescriptor;

	std::unordered_map<linux_input, uint32_t> buttonMap;
	std::unordered_map<linux_input, axis_details> axisMap;
	circular_buffer<input_action> buffer;
};

struct input_device_finder
{
	input_device_finder(auto &&inputMapping)
		: required(inputMapping.size())
	{
		inputMap.reserve(inputMapping.size());
		int index = 0;
		for (auto &&action : inputMapping)
		{
			linux_input input;
			if (get_native_input_code(action.code, input) == -1)
			{
				LOG_DATA("Failed to find native input for: %i, %i", action.code, action.actionId);
			}
			else
			{
				if (auto [itt, didInsert] = inputOffset.try_emplace(input, index); !didInsert)
				{
					LOG_DATA("Duplicate input map detected");
				}
				else
				{
					required.set_bit(index);
					inputMap.push_back(action);
					index++;
				}
			}
		}
	}

	input_device search_directory();

  private:
	void get_supported_events(int fileDescriptor, bitfeild &support, uint16_t event, uint16_t max);

	bool check_support(int fileDescriptor);

	int get_event_offset(uint16_t event, uint16_t code) const
	{
		if (auto itt = inputOffset.find(linux_input(event, code)); itt != inputOffset.end())
		{
			return itt->second;
		}
		return -1;
	}

	std::vector<input_map> inputMap;
	std::unordered_map<linux_input, int32_t> inputOffset;
	bitfeild required;
};
