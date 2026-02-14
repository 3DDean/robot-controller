#pragma once
#include "interfaces/motor_firmware.hpp"
#include "robot_command.hpp"
#include "robot_hardware/motor_interface.h"
#include <stdint.h>

#pragma pack(1)

template <typename... ArgsT>
struct motor_arg_size
{
	static constexpr uint8_t size = (sizeof(ArgsT) + ...);
};

template <>
struct motor_arg_size<>
{
	static constexpr uint8_t size = 0;
};

/**
 * @brief Structure for motor command using a passthrough command
 *
 * @tparam ArgsT
 */
template <typename... ArgsT>
struct motor_passthrough_command
{
	//
	motor_passthrough_command(
		uint8_t motorID,
		motor_control_command_enum motorCmd,
		const ArgsT... args)
		: commandData(MOTOR_PASSTHROUGH_COMMAND, motorID),
		  cmdArgs(PACKET_SYNCWORD,
				  sizeof(motor_command_identifier_t) + motor_arg_size<ArgsT...>::size,
				  motorCmd, convert_to_motor_native(args)...),
		  checksum(0)
	{
		checksum = compute_crc_checksum((uint8_t *)&cmdArgs, sizeof(cmdArgs));
		// For constexpr checksums
		//  Source - https://stackoverflow.com/a/74137713
		//  Posted by user17732522, modified by community. See post 'Timeline' for change history
		//  Retrieved 2026-02-07, License - CC BY-SA 4.0

		// auto object_representation = std::bit_cast<std::array<std::byte, sizeof(T)>>(value);
	}

	using motor_syncword = uint8_t;
	controller_command<uint8_t> commandData;
	packed_tuple<motor_syncword, uint8_t, motor_command_identifier_t, typename motor_native_conversion<ArgsT>::type...> cmdArgs;

	uint16_t checksum;
};

template <typename... ArgsT>
struct direct_motor_command_response;

// This should probably be temporary, but you know what they say about temporary solutions that work
template <typename T>
struct direct_motor_command_response<T>
{
	uint8_t motor;

	uint8_t command;
	uint8_t state;
	uint8_t ArgSize;
	T args;
};

template <>
struct direct_motor_command_response<>
{
	uint8_t motor;

	uint8_t command;
	uint8_t state;
	uint8_t ArgSize;
};

#pragma pack()

template <typename... ArgsT>
inline uint32_t get_command_id(motor_passthrough_command<ArgsT...> object)
{
	return object.commandData.commandID;
}

template <typename... ArgsT>
using motor_command = motor_passthrough_command<ArgsT...>;

template <typename... ArgsT>
motor_passthrough_command(motor_control_command_enum, ArgsT...) -> motor_passthrough_command<ArgsT...>;
