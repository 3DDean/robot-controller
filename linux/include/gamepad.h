#pragma once
#include <functional>
#include <cstdint>

void test_gamepad();

enum gamepad_inputs
{
	thumb_left_axis_x, //ABS_X
	thumb_left_axis_y,//ABS_Y

	thumb_right_axis_x,
	thumb_right_axis_y,
	
	trigger_left_press, //ABS_
	trigger_right_button,
	
	thumb_left_press,
	thumb_right_press,

	dpad_axis_x,
	dpad_axis_y
};

struct button_mapping
{
	gamepad_inputs code;
	uint32_t actionId;
};

struct axis_mapping
{
	gamepad_inputs code;
	uint32_t actionId;
	bool centerAlign;
};

// using axis_mapping = button_mapping;

int open_controller();

void configure_gamepad_axis(int fd, axis_mapping* mappings, uint32_t size);

void configure_gamepad_buttons(int fd, button_mapping* mappings, uint32_t size);

void poll_events(int fileDescriptor);


struct input_action
{
	uint32_t id;
	union
	{
		float axisValue;
		uint8_t buttonValue;
	};

};

bool pop_action(input_action* action);
