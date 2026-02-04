#pragma once
#include "packed_utils.hpp"
#include <cstddef>
#include <cstdint>
#include <rclcpp/logger.hpp>
#include <rclcpp/rclcpp.hpp>

#pragma pack(1)

template <typename... ArgsT>
struct controller_command
{
	controller_command(uint32_t commandID, ArgsT... args)
		: commandID(commandID),
		  args(args...)
	{
		// Make sure we don't have issues with structure padding
		static_assert(get_packed_size<ArgsT...>() == sizeof(packed_tuple<ArgsT...>));
	}

	uint32_t commandID;
	uint32_t timestamp;
	packed_tuple<ArgsT...> args;
};

template <>
struct controller_command<>
{
	controller_command(uint32_t commandID)
		: commandID(commandID)
	{
	}

	uint32_t commandID;
	uint32_t timestamp;
};

// This should probably be temporary, but you know what they say about temporary solutions that work
struct direct_motor_command_response
{
	uint8_t motor;

	uint8_t command;
	uint8_t state;
	uint8_t ArgSize;
	uint8_t args[];
};

struct device_response
{
	uint8_t command;
	uint8_t state;
	uint8_t argSize;
	uint8_t args[64 - 3];

	template <typename T>
	bool read_args(T &arg, rclcpp::Logger &logger)
	{
		if (argSize != sizeof(T))
		{
			RCLCPP_WARN(logger, "Incorrect arg size for command %i, Received %i, Expected %i", command, argSize, (uint32_t)sizeof(T));
			return false;
		}
		arg = *(T *)args;
		return true;
	}

	template <typename T>
	bool read_motor_args(T &arg, rclcpp::Logger &logger)
	{
		const uint32_t totalSize = sizeof(T) + sizeof(direct_motor_command_response);
		if (argSize != totalSize)
		{

			RCLCPP_WARN(logger, "Incorrect arg size for direct command, Received %i, Expected %i", argSize, (uint32_t)totalSize);
			return false;
		}

		direct_motor_command_response *directResponse = (direct_motor_command_response *)args;

		arg = *(T *)directResponse->args;
		return true;
	}
};

#pragma pack()

template <typename T>
T *read_detail(uint8_t *&args, const uint8_t *end)
{
	uint8_t *temp = args + sizeof(T);
	if (temp <= end)
	{
		T *result = (T *)args;
		args = temp;
		return result;
	}
	return NULL;
}