#pragma once
#include "libusb.hpp"
#include <cstring>

/**
 * @brief COMMAND_IDENTIFIERS
 * 
 */
typedef enum command_identifier_enum
{
	ARM_MOTOR_COMMAND_USB = 0x20,
	DISARM_MOTOR_COMMAND_USB = 0x21,
	GET_MOTOR_STATE_COMMAND_USB = 0x22,
	SET_MOTION_CONTROL_METHOD_COMMAND_USB = 0x23,
	SET_MODULATION_METHOD_MOTOR_USB = 0x24,
	GET_MOTOR_CONTROL_CONFIG_USB = 0x25,

	SET_VELOCITY_COMMAND_USB = 0x26,
	GET_MOTOR_ERROR_COMMAND_USB = 0x27,
	GET_MOTOR_PID_PARAMETERS_COMMAND_USB = 0x28,
	SET_MOTOR_PID_PARAMETERS_COMMAND_USB = 0x29,
	START_MEASURING_PID_METRICS_COMMAND_USB = 0x2A,
	STOP_MEASURING_PID_METRICS_COMMAND_USB = 0x2B,
	GET_MEASURED_PID_METRICS_COMMAND_USB = 0x2C,

	NUMBER_OF_COMMAND_IDENTIFIERS
} command_identifier_t;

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

typedef struct vec3f
{
	float x;
	float y;
	float z;
} vec3f_t;

typedef struct set_velocity_params
{
	vec3f_t linearVelocity;
	vec3f_t rotationalVelocity;
} set_velocity_params_t;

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

/**
 * @brief Enum for motor motion control method
 *
 */
typedef enum
{
	torque_motor_control_motion_control_method = 0,
	angle_motor_control_motion_control_method = 1,
	velocity_motor_control_motion_control_method = 2,
} motor_control_motion_control_method_enum;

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
		command_response response = send_command(ARM_MOTOR_COMMAND_USB);

		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return command_no_response_received;
		return response.buffer[4];
	}

	int disarm_motor()
	{
		command_response response = send_command(DISARM_MOTOR_COMMAND_USB);
		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return command_no_response_received;

		return response.buffer[4];
	}

	int set_motion_control_method(uint8_t motionMethod)
	{
		command_response response = send_command(SET_MOTION_CONTROL_METHOD_COMMAND_USB, motionMethod);
		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return command_no_response_received;

		return response.buffer[4];
	}

	int set_modulation_method(uint8_t motionMethod)
	{
		command_response response = send_command(SET_MOTION_CONTROL_METHOD_COMMAND_USB, motionMethod);
		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return command_no_response_received;

		return response.buffer[4];
	}

	int set_velocity(float linear, float rotational)
	{
		command_response response = send_command(SET_VELOCITY_COMMAND_USB, set_velocity_params_t{
																		   {linear, 0, 0},
																		   {0, 0, rotational}});

		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return (int)command_no_response_received;

		return response.buffer[4];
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
	// 	// motor_hardware_command<set_velocity_params_t> command(command, args);

	// 	deviceHandle.bulk_transfer(0x01, command, size, &transferred, 100);
	// 	if (transferred == 0)
	// 	{
	// 		// Failed
	// 	}
	// }

	usb_device_handle deviceHandle;
};