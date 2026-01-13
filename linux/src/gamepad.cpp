#include "gamepad.h"
#include <cmath>
#include <dirent.h>
#include <fcntl.h>
#include <linux/input.h>
#include <log.hpp>
#include <map>
#include <poll.h>
#include <robot_hardware.hpp>
#include <stdint.h>
#include <sys/ioctl.h> // For ioctl()
#include <sys/types.h>
#include <unistd.h>

axis_details get_absolute_limits(int fd, uint32_t code, bool centerAlign)
{
	struct input_absinfo absinfo = {0};
	if (ioctl(fd, EVIOCGABS(code), &absinfo) == -1)
		return axis_details();

	if (absinfo.maximum + absinfo.minimum == 0)
	{
		float range = (float)std::abs(absinfo.maximum);
		return axis_details(0, range, 0, 0);
	}
	else
	{
		float range = (float)(absinfo.maximum + absinfo.minimum);
		float midPoint = centerAlign ? (range / 2.0f) : 0.0f;

		return axis_details(0, range, midPoint, 0);
	}
}

const char *const get_axis_name(gamepad_input axis)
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

	case trigger_left_button:
		return "trigger_left_press";
	case trigger_right_button:
		return "trigger_right_button";

	default:
		return "unrecognized axis";
	}
}

#define AXIS_INPUT(CODE) linux_input(EV_ABS, CODE)

#define BUTTON_INPUT(CODE) linux_input(EV_KEY, CODE)

const std::array<linux_input, gamepad_input_count> inputConversionTable =
	{
		AXIS_INPUT(ABS_X), // thumb_left_axis_x
		AXIS_INPUT(ABS_Y), // thumb_left_axis_y

		AXIS_INPUT(ABS_RX), // thumb_right_axis_x
		AXIS_INPUT(ABS_RY), // thumb_right_axis_y

		AXIS_INPUT(ABS_Z),	// trigger_left_press_axis
		AXIS_INPUT(ABS_RZ), // trigger_right_press_axis

		AXIS_INPUT(ABS_HAT0X), // dpad_axis_x
		AXIS_INPUT(ABS_HAT0Y), // dpad_axis_y

		BUTTON_INPUT(BTN_THUMBL), // thumb_left_button
		BUTTON_INPUT(BTN_THUMBR), // thumb_right_button

		BUTTON_INPUT(BTN_TL), // bumper_left_button
		BUTTON_INPUT(BTN_TR), // bumper_right_button

		BUTTON_INPUT(BTN_TL2), // trigger_left_button
		BUTTON_INPUT(BTN_TR2), // trigger_right_button

		BUTTON_INPUT(BTN_A), // a_button
		BUTTON_INPUT(BTN_B), // b_button
		BUTTON_INPUT(BTN_X), // x_button
		BUTTON_INPUT(BTN_Y), // y_button

		BUTTON_INPUT(BTN_START),  // start_button
		BUTTON_INPUT(BTN_SELECT), // select_button
		BUTTON_INPUT(BTN_MODE),	  // mode_button

		BUTTON_INPUT(BTN_DPAD_UP),	  // dpad_up_button
		BUTTON_INPUT(BTN_DPAD_DOWN),  // dpad_down_button
		BUTTON_INPUT(BTN_DPAD_RIGHT), // dpad_right_button
		BUTTON_INPUT(BTN_DPAD_LEFT),  // dpad_left_button
};

int get_native_input_code(gamepad_input input, linux_input &native)
{
	if (inputConversionTable.size() < input)
		return -1;

	native = inputConversionTable[input];
	return 1;
}

// https://ruby0x1.github.io/machinery_blog_archive/post/gamepad-implementation-on-linux/index.html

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

input_device::input_device()
	: fileDescriptor(-1),
	  buttonMap(),
	  axisMap()
{
}

input_device::input_device(int fileDescriptor, std::vector<input_map> &inputMap)
	: fileDescriptor(fileDescriptor),
	  buttonMap(),
	  axisMap()
{
	for (auto &&action : inputMap)
	{
		linux_input input;
		if (get_native_input_code(action.code, input) == -1)
		{
			std::cout << "Failed to find native index";
		}
		else
		{
			if (input.type == EV_KEY)
			{
				if (auto [itt, didInsert] = buttonMap.try_emplace(input, action.actionId); !didInsert)
				{
					LOG_DATA("Failed to insert key");
				}
			}
			else if (input.type == EV_ABS)
			{
				axis_details details =
					get_absolute_limits(fileDescriptor, input.code, false);

				if (details.range)
				{
					details.actionId = action.actionId;
					if (auto [itt, didInsert] =
							axisMap.try_emplace(input, details);
						!didInsert)
					{
						LOG_DATA("Failed to insert key");
					}
				}
			}
		}
	}
}

bool input_device::is_good()
{
	return fileDescriptor != -1;
}

void input_device::close_descriptor()
{
	int result = close(fileDescriptor);
	if (result == -1)
	{
		perror("Failed to close controller file descriptor");
	}
	fileDescriptor = -1;
}

int input_device::check_for_events()
{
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

		close_descriptor();

		return -1;
	}
	return 1;
}

void input_device_finder::get_supported_events(int fileDescriptor, bitfeild &support, uint16_t eventType, uint16_t max)
{
	bitfeild supportedEvents(max);

	if (ioctl(fileDescriptor, EVIOCGBIT(eventType, max), supportedEvents.data()) == -1)
		return;

	for (std::size_t code = 0; code < max; code++)
	{
		if (supportedEvents.get_bit(code))
		{
			int32_t supportIndex = get_event_offset(eventType, code);
			if (supportIndex != -1)
				support.set_bit(supportIndex);
		}
	}
}

bool input_device_finder::check_support(int fileDescriptor)
{
	bitfeild supportedEvents(required.size());

	get_supported_events(fileDescriptor, supportedEvents, EV_KEY, KEY_MAX);
	get_supported_events(fileDescriptor, supportedEvents, EV_ABS, ABS_MAX);

	return supportedEvents == required;
}

input_device input_device_finder::search_directory()
{
	char filePath[256] = "/dev/input";
	char *directoryEnd = filePath + strlen(filePath);

	DIR *inputDir = opendir(filePath);
	if (!inputDir)
	{
		perror("Failed to open directory /dev/input");
		return input_device();
	}
	*directoryEnd++ = '/';

	struct dirent *directoryEntry;
	int fileDescriptor;
	while (true)
	{
		errno = 0;
		directoryEntry = readdir(inputDir);

		if (!directoryEntry)
			break;

		strcpy(directoryEnd, directoryEntry->d_name);
		LOG_DATA("File name %s\n", directoryEntry->d_name)
		fileDescriptor = open(filePath, O_RDONLY | O_NONBLOCK);
		if (fileDescriptor == -1)
		{
			perror("Failed to open file");
			LOG_DATA("File in question %s\n", filePath);
			errno = 0;
		}
		else if (check_support(fileDescriptor))
		{
			break;
		}

		close(fileDescriptor);
	};

	if (errno)
	{
		perror("Failed to read entry in directory /dev/input");
		return input_device();
	}

	if (closedir(inputDir) == -1)
	{
		perror("Failed to close directory /dev/input");
		return input_device();
	}

	return input_device(fileDescriptor, inputMap);
}

int input_device::poll_events()
{
	struct input_event events[64];

	if (check_for_events() != 1)
		return -1;

	int32_t bytesRead = read(fileDescriptor, events, sizeof(events));
	if (bytesRead == -1)
	{
		perror("Failed to read controller file descriptor");
		close_descriptor();
		return -1;
	}

	const uint32_t eventCount = (uint32_t)(bytesRead / sizeof(struct input_event));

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
			if (auto &&actionMapping = axisMap.find(linux_input(EV_ABS, event->code)); actionMapping != axisMap.end())
			{
				push_action_to_buffer(actionMapping->second(event->value));
			}
		}
	}
	return eventCount;
}