#pragma once
#include "libusb.hpp"
#include <cstring>
#include "robot_hardware/interface.h"

#pragma pack(1)
template <typename... T>
struct motor_hardware_command;

template <>
struct motor_hardware_command<>
{
	motor_hardware_command(uint32_t commandID)
		: commandID(commandID)
	{
	}

	uint32_t commandID;
	uint32_t timestamp;
};

template <typename T>
struct motor_hardware_command<T>
{
	motor_hardware_command(uint32_t commandID, T data)
		: commandID(commandID),
		  data(data)
	{
	}

	uint32_t commandID;
	uint32_t timestamp;
	T data;
};

template <typename T>
motor_hardware_command(uint32_t, T) -> motor_hardware_command<T>;

#pragma pack()

struct command_response
{
	int transferred;
	int received;
	uint8_t buffer[64];
};

enum motor_hardware_result : int
{
	command_result_good = 0,
	command_transfer_failed = (uint8_t)-1,
	command_no_response_received = (uint8_t)-2
};

struct motor_hardware
{
	motor_hardware(usb_device_handle &&handle)
		: deviceHandle(std::move(handle))
	{
		deviceHandle.reset();
		// deviceHandle.set_auto_detach_kernel_driver(1);

		// Calling device configuration breaks things
		//  deviceHandle.set_configuration(0);
		deviceHandle.claim_interface(0);
	}

	int arm_motor()
	{
		command_response response = send_command(ARM_MOTION_DRIVER);

		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return command_no_response_received;
		return response.buffer[1];
	}

	int disarm_motor()
	{
		command_response response = send_command(DISARM_MOTION_DRIVER);
		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return command_no_response_received;

		return response.buffer[1];
	}

	int set_motion_control_method(uint8_t motionMethod)
	{
		command_response response = send_command(SET_MOTION_CONTROL_METHOD_COMMAND_USB, motionMethod);
		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return command_no_response_received;

		return response.buffer[1];
	}

	int set_modulation_method(uint8_t motionMethod)
	{
		command_response response = send_command(SET_MOTION_CONTROL_METHOD_COMMAND_USB, motionMethod);
		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return command_no_response_received;

		return response.buffer[1];
	}
 
	int set_velocity(float linear, float rotational)
	{
		command_response response = send_command(SET_VELOCITY_TARGET_MOTION_DRIVER, velocity_target_t{
																		   {linear, 0, 0},
																		   {0, 0, rotational}});

		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return (int)command_no_response_received;

		return response.buffer[1];
	}

	int set_motor_heartbeat_config(uint8_t retries, uint16_t periodMS, uint16_t timeoutMS)
	{
		command_response response = 
			send_command(SET_MOTOR_HEARTBEAT_CONFIG_USB, motor_heartbeat_config_packed{
				.retries = retries,
				.periodMS = periodMS,
				.timeoutMS = timeoutMS,
			});

		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return (int)command_no_response_received;

		return response.buffer[1];
	}

	int set_motor_timeout_config(motor_timeout_behavior_t behavior,	uint16_t periodMS)
	{
		command_response response = 
			send_command(SET_MOTOR_TIMEOUT_CONFIG_USB, motor_timeout_config{
				.behavior = behavior,
				.periodMS = periodMS,
			});

		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return (int)command_no_response_received;

		return response.buffer[1];
	}

	// TODO implement force option in pico firmware
	int initialize_motor(/*bool force*/)
	{
		command_response response =
			send_command(REINITIALIZE_MOTOR_MOTION_DRIVER /*, force*/);

		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return (int)command_no_response_received;

		return response.buffer[1];
	}

	int get_motion_driver_state()
	{
		command_response response =
			send_command(GET_MOTION_DRIVER_STATE);

		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return (int)command_no_response_received;

		return response.buffer[1];
	}

	int get_motion_driver_error()
	{
		command_response response =
			send_command(GET_MOTION_DRIVER_ERROR);

		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return (int)command_no_response_received;

		return response.buffer[1];
	}

	int clear_motion_driver_error()
	{
		command_response response =
			send_command(CLEAR_MOTION_DRIVER_ERROR);

		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return (int)command_no_response_received;

		return response.buffer[1];
	}

	template <typename... T>
	command_response send_command(uint32_t commandID, T... args)
	{
		motor_hardware_command<T...> command(commandID, args...);
		command_response response;
		std::memset(response.buffer, 0, sizeof(response.buffer));

		deviceHandle.bulk_transfer(0x01, (uint8_t *)&command, sizeof(command), &response.transferred, 50);
		if (response.transferred)
			deviceHandle.bulk_transfer(0x81, &(response.buffer[0]), sizeof(response.buffer), &response.received, 200);

		return std::move(response);
		// deviceHandle.bulk_transfer(0x01, );
	}
	// TODO implement other commands

	// template <typename T>
	// void send_command(void *command, uint32_t size)
	// {
	// 	// motor_hardware_command<velocity_target_t> command(command, args);

	// 	deviceHandle.bulk_transfer(0x01, command, size, &transferred, 100);
	// 	if (transferred == 0)
	// 	{
	// 		// Failed
	// 	}
	// }

	usb_device_handle deviceHandle;
};