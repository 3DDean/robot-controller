// #include <stdint.h>
// #include "linux/input.h"
// #include "linux/input-event-codes.h"
// #
//
#include "gamepad.h"
#include <cmath>
#include <fcntl.h>
#include <linux/input.h>
#include <log.hpp>
#include <map>
#include <poll.h>
#include <robot_hardware.hpp>
#include <stdint.h>
#include <sys/ioctl.h> // For ioctl()
#include <unistd.h>
// typedef struct controller_absinfo_t
// {
// 	float value;
// 	float max;
// 	float min;
// 	float deadzone;
// } controller_absinfo_t;

// This gets taken from input_absinfo

// enum linux_gamepad_buttons
// {
// };

static const char *gamepad_button_names[BTN_THUMBR - BTN_GAMEPAD + 1] = {
	[BTN_A - BTN_GAMEPAD] = "BTN_GAMEPAD/BTN_SOUTH/BTN_A",
	[BTN_B -
		BTN_GAMEPAD] = "BTN_EAST/BTN_B",
	[BTN_C -
		BTN_GAMEPAD] = "BTN_C",
	[BTN_X -
		BTN_GAMEPAD] = "BTN_NORTH/BTN_X",
	[BTN_Y -
		BTN_GAMEPAD] = "BTN_WEST/BTN_Y",
	[BTN_Z -
		BTN_GAMEPAD] = "BTN_Z",
	[BTN_TL -
		BTN_GAMEPAD] = "BTN_TL",
	[BTN_TR -
		BTN_GAMEPAD] = "BTN_TR2",
	[BTN_TL2 -
		BTN_GAMEPAD] = "BTN_TL2",
	[BTN_TR2 -
		BTN_GAMEPAD] = "BTN_TR2",
	[BTN_SELECT -
		BTN_GAMEPAD] = "BTN_SELECT",
	[BTN_START -
		BTN_GAMEPAD] = "BTN_START",
	[BTN_MODE -
		BTN_GAMEPAD] = "BTN_MODE",
	[BTN_THUMBL -
		BTN_GAMEPAD] = "BTN_THUMBL",
	[BTN_THUMBR -
		BTN_GAMEPAD] = "BTN_THUMBR"};

static const char *gamepad_axis_names[ABS_HAT3Y - ABS_X + 1] = {
	[ABS_X] = "ABS_X",
	[ABS_Y] = "ABS_Y",
	[ABS_Z] = "ABS_Z",

	[ABS_RX] = "ABS_RX",
	[ABS_RY] = "ABS_RY",
	[ABS_RZ] = "ABS_RZ",

	[ABS_THROTTLE] = "ABS_THROTTLE",
	[ABS_RUDDER] = "ABS_RUDDER",
	[ABS_WHEEL] = "ABS_WHEEL",
	[ABS_GAS] = "ABS_GAS",
	[ABS_BRAKE] = "ABS_BRAKE",
	[0xb] = "",
	[0xc] = "",
	[0xd] = "",
	[0xe] = "",
	[0xf] = "",
	[ABS_HAT0X] = "ABS_HAT0X",
	[ABS_HAT0Y] = "ABS_HAT0Y",
	[ABS_HAT1X] = "ABS_HAT1X",
	[ABS_HAT1Y] = "ABS_HAT1Y",
	[ABS_HAT2X] = "ABS_HAT2X",
	[ABS_HAT2Y] = "ABS_HAT2Y",
	[0x16] = "",
	[0x17] = "",

};

struct axis_details
{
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

std::map<uint16_t, axis_details> axisInfo;
std::map<uint16_t, uint32_t> buttonInfo;

bool printAxisLimits = true;
axis_details get_absolute_limits(int fd, uint32_t code, bool centerAlign)
{
	struct input_absinfo absinfo = {0};
	if (ioctl(fd, EVIOCGABS(code), &absinfo) == -1)
		return axis_details{0};

	if (printAxisLimits)
		LOG_DATA("name: %s, value: %i, max: %i, min: %i, deadzone: %i\n",
				 gamepad_axis_names[code], absinfo.value, absinfo.maximum, absinfo.minimum, absinfo.flat);

	if (absinfo.maximum + absinfo.minimum == 0)
	{
		float range = (float)std::abs(absinfo.maximum);
		return axis_details{
			.range = range,
			.midpoint = 0,
		};
	}
	else
	{

		float range = (float)(absinfo.maximum + absinfo.minimum);
		float midPoint = centerAlign ? (range / 2.0f) : 0.0f;

		return axis_details{
			.range = range,
			.midpoint = midPoint,
		};
	}
}

const char *const get_axis_name(gamepad_inputs axis)
{
	switch (axis)
	{
	case thumb_left_axis_x:
		return "thumb_left_axis_x";
	case thumb_left_axis_y:
		return "thumb_left_axis_y";

	case thumb_right_axis_x:
		return "thumb_right_axis_x";
	case thumb_right_axis_y:
		return "thumb_right_axis_y";

	case trigger_left_press:
		return "trigger_left_press";
	case trigger_right_button:
		return "trigger_right_button";

	default:
		return "unrecognized axis";
	}
}

int get_native_axis_code(gamepad_inputs axis)
{
	switch (axis)
	{
	case thumb_left_axis_x:
		return ABS_X; // ABS_X
	case thumb_left_axis_y:
		return ABS_Y; // ABS_Y

	case thumb_right_axis_x:
		return ABS_RX;
	case thumb_right_axis_y:
		return ABS_RY;

	case trigger_left_press:
		return ABS_Z; // ABS_
	case trigger_right_button:
		return ABS_RZ;
	case dpad_axis_x:
		return ABS_HAT0X;
	case dpad_axis_y:
		return ABS_HAT0Y;

	default:
		return -1;
	}
}

int open_controller()
{
	return open("/dev/input/by-id/usb-Sony_Interactive_Entertainment_Wireless_Controller-if03-event-joystick", O_RDONLY | O_NONBLOCK);
	// return open("/dev/input/event13", O_RDONLY | O_NONBLOCK);
}

void get_gamepad_axis(int fd)
{
	const uint32_t maxAbsoluteAxis = std::ceil(ABS_MAX / 32.0f);
	uint32_t supported_axis[maxAbsoluteAxis];

	if (ioctl(fd, EVIOCGBIT(EV_ABS, ABS_MAX), supported_axis) == -1)
		return;

	for (uint32_t code = ABS_X; code < ABS_MAX + 1; ++code)
	{
		uint32_t idx = code / 32;
		uint32_t pos = code % 32;
		if (supported_axis[idx] & (1 << pos))
		{
			axis_details details = get_absolute_limits(fd, code, false);
			if (details.range)
			{
				axisInfo.emplace(code, details);
			}
		}
	}
}

void configure_gamepad_axis(int fd, axis_mapping *mappings, uint32_t size)
{
	for (std::size_t i = 0; i < size; i++)
	{
		axis_mapping &mapping = mappings[i];

		int code = get_native_axis_code(mapping.code);
		axis_details details = get_absolute_limits(fd, code, mapping.centerAlign);
		if (details.range)
		{
			details.actionId = mapping.actionId;
			axisInfo.emplace(code, details);
		}
		else
		{
			LOG_DATA("Failed to get axis %s", get_axis_name(mapping.code));
		}
	}
}

void configure_gamepad_buttons(int fd, button_mapping *mappings, uint32_t size)
{
	for (std::size_t i = 0; i < size; i++)
	{
	}
}

// void configure_gamepad(int fd)
// {
// 	struct input_absinfo absinfo = {

// 	};
// 	if (ioctl(fd, EVIOCSABS(ABS_X), &absinfo) == -1)
// 		continue;

// }

//  5 right trigger
// 2 left trigger

// https://ruby0x1.github.io/machinery_blog_archive/post/gamepad-implementation-on-linux/index.html
void test_gamepad()
{

	// int fd1 = open("/dev/input/by-id/usb-Sony_Interactive_Entertainment_Wireless_Controller-event-if03", O_RDONLY | O_NONBLOCK);

	// int fd3 = open("/dev/input/by-id/usb-Sony_Interactive_Entertainment_Wireless_Controller-if03-event-mouse", O_RDONLY | O_NONBLOCK);
	// int fd4 = open("/dev/input/by-id/usb-Sony_Interactive_Entertainment_Wireless_Controller-if03-joystick", O_RDONLY | O_NONBLOCK);
	// int fd5 = open("/dev/input/by-id/usb-Sony_Interactive_Entertainment_Wireless_Controller-if03-mouse", O_RDONLY | O_NONBLOCK);

	// std::ceil(KEY_CNT/32.0f)
	// uint32_t supported_led[4];

	// if (ioctl(fd2, EVIOCGBIT(EV_LED, LED_MAX), supported_led) >= 0)
	// {
	// 	for (uint32_t c = 0; c < FF_MAX + 1; ++c)
	// 	{
	// 		uint32_t idx = c / 32;
	// 		uint32_t pos = c % 32;
	// 		if (supported_led[idx] & (1 << pos))
	// 		{
	// 			LOG_DATA("name: %i\n", c);
	// 		}
	// 	}
	// }

	// uint32_t supported_force_feedback[4];
	// if (ioctl(fd2, EVIOCGBIT(EV_FF, FF_MAX), supported_force_feedback) >= 0)
	// {
	// 	for (uint32_t c = 0; c < FF_MAX + 1; ++c)
	// 	{
	// 		uint32_t idx = c / 32;
	// 		uint32_t pos = c % 32;
	// 		if (supported_force_feedback[idx] & (1 << pos))
	// 		{
	// 			LOG_DATA("name: %i\n", c);
	// 		}
	// 	}
	// }

	// uint32_t supported_keys[32];
	// if (ioctl(fd2, EVIOCGBIT(EV_KEY, KEY_MAX), supported_keys) >= 0)
	// {
	// 	for (uint32_t c = BTN_GAMEPAD; c < BTN_THUMBR + 1; ++c)
	// 	{
	// 		uint32_t idx = c / 32;
	// 		uint32_t pos = c % 32;
	// 		if (supported_keys[idx] & (1 << pos))
	// 		{
	// 			LOG_DATA("name: %s\n", gamepad_button_names[c - BTN_GAMEPAD]);
	// 		}
	// 	}
	// }
	// get_gamepad_axis(fd2);
}

// struct robot_control_settings
// {
// 	float forwardVelocity;
// 	float rotationalVelocity;
// };
#define ACTION_BUFFER_SIZE 8
#define ACTION_BUFFER_MASH (ACTION_BUFFER_SIZE - 1)
uint8_t actionHead;
uint8_t actionTail;
input_action actionBuffer[ACTION_BUFFER_SIZE];

bool pop_action(input_action *action)
{
	if (actionTail != actionHead)
	{
		*action = actionBuffer[actionHead++ & ACTION_BUFFER_MASH];
		return true;
	}
	return false;
}

void push_action_to_buffer(input_action action)
{
	actionBuffer[actionTail++ & ACTION_BUFFER_MASH] = action;
}

int poll_events(int fileDescriptor)
{
	struct input_event events[64];

	struct pollfd polledDescriptors[] =
		{
			{
				.fd = fileDescriptor,
				.events = POLLIN | POLLPRI,
				.revents = 0,
			}};

	const nfds_t fileDescriptorCount = sizeof(polledDescriptors) / sizeof(struct pollfd);

	int pollResult = poll(polledDescriptors, fileDescriptorCount, 0);
	if (pollResult < 0)
	{
		perror("Failed to poll input file");
		return -1;
	}

	if (pollResult == 0)
		return 0;

	// Poll errors
	if ((polledDescriptors[0].revents & (POLLERR | POLLHUP | POLLNVAL)) != 0)
	{
		if ((polledDescriptors[0].revents & POLLERR) != 0)
		{
			LOG_DATA("Poll error\n");
		}

		if ((polledDescriptors[0].revents & POLLHUP) != 0)
		{
			LOG_DATA("Stream socket connection closed\n");
		}

		if ((polledDescriptors[0].revents & POLLNVAL) != 0)
		{
			LOG_DATA("Invalid poll request\n");
		}

		int result = close(fileDescriptor);
		if (result == -1)
		{
			perror("Failed to close controller file descriptor");
		}
		return -1;
	}

	int32_t bytesRead = read(fileDescriptor, events, sizeof(events));
	if (bytesRead == -1)
	{
		int errorNumber = errno;

		perror("Failed to read controller file descriptor");
		std::cout << "Error number: " << errorNumber << "\n";

		int result = close(fileDescriptor);
		if (result == -1)
		{
			perror("Failed to close controller file descriptor");
		}
		return -1;
	}

	uint32_t eventCount = (uint32_t)(bytesRead / sizeof(struct input_event));

	for (uint32_t eventIndex = 0; eventIndex < eventCount; eventIndex++)
	{
		struct input_event *event = &events[eventIndex];

		if (event->type == EV_KEY)
		{
			// TM_LOG("key: %s value: %d\n", gamepad_button_names[ev->code - BTN_GAMEPAD], ev->value);
			// uint64_t tmid = button_map[ev->code - BTN_GAMEPAD];
			// tm_input_event_t btn_ev = {
			// 	.time = tm_os_api->time->now().opaque,
			// 	.source = &linux_gamepad_input_source,
			// 	.controller_id = gamepad->index,
			// 	.item_id = tmid,
			// 	.type = TM_INPUT_EVENT_TYPE_DATA_CHANGE,
			// 	.data.f.x = (float)ev->value,
			// };
			// gamepad_events[gamepad_events_n % LINUX_GAMEPAD_BUFFER_SIZE] = btn_ev;
		}
		else if (event->type == EV_ABS)
		{
			if (auto &&actionMapping = axisInfo.find(event->code); actionMapping != axisInfo.end())
			{
				push_action_to_buffer(actionMapping->second(event->value));
			}
		}
	}
	return 0;
}