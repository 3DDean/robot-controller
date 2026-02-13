#pragma once
#include "checksum.h"
#include "fixed_point.hpp"
#include "packed_utils.hpp"
#include "robot_hardware/motion_interface.h"
#include "robot_hardware/motor_interface.h"
#include <cstdint>

#pragma pack(1)

struct limit_fixed_point
{
	fixed_point min;
	fixed_point max;
};

struct feedback_controller_parameters_fixed_point
{
	fixed_point proportionalGain;
	fixed_point integratorGain;
	fixed_point differentiatorGain;

	fixed_point lowPassFilterTimeConstant;

	fixed_point rampLimit;

	limit_fixed_point outputLimit;
	limit_fixed_point integratorLimit;
};

template <typename T>
struct motor_native_conversion
{
	using type = T;
	static constexpr inline T apply(T arg) { return arg; }
};

template <typename T>
static inline constexpr auto convert_to_motor_native(T &args)
{
	return motor_native_conversion<std::decay_t<T>>::apply(args);
}

template <>
struct motor_native_conversion<float>
{
	using type = fixed_point;

	static constexpr inline fixed_point apply(float arg) { return float_to_fixed(arg); }
};

template <>
struct motor_native_conversion<limit_packed>
{
	using type = limit_fixed_point;
	static constexpr inline limit_fixed_point apply(limit_packed arg)
	{
		return limit_fixed_point{
			.min = convert_to_motor_native(arg.min),
			.max = convert_to_motor_native(arg.max)};
	}
};

template <>
struct motor_native_conversion<feedback_controller_parameters>
{
	using type = feedback_controller_parameters_fixed_point;

	static constexpr inline type apply(feedback_controller_parameters arg)
	{
		return feedback_controller_parameters_fixed_point{
			.proportionalGain = convert_to_motor_native(arg.proportionalGain),
			.integratorGain = convert_to_motor_native(arg.integratorGain),
			.differentiatorGain = convert_to_motor_native(arg.differentiatorGain),

			.lowPassFilterTimeConstant = convert_to_motor_native(arg.lowPassFilterTimeConstant),

			.rampLimit = convert_to_motor_native(arg.rampLimit),

			.outputLimit = convert_to_motor_native(arg.outputLimit),
			.integratorLimit = convert_to_motor_native(arg.integratorLimit),
		};
	}
};

template <typename... ArgsT>
struct motor_command_passthrough
{
	motor_command_passthrough(uint8_t command, ArgsT... argsParam)
		: syncword('/'),
		  argSize(sizeof(args) + 1),
		  command(command),
		  args(convert_to_motor_native(argsParam)...)
	{
		// Make sure we don't have issues with structure padding
		static_assert(get_packed_size<ArgsT...>() == sizeof(packed_tuple<ArgsT...>));

		checksum = compute_crc_checksum(&syncword, sizeof(args) + 3);
	}

	uint8_t syncword;
	uint8_t argSize;
	uint8_t command;
	packed_tuple<typename motor_native_conversion<ArgsT>::type...> args;

	uint16_t checksum;
};

template <>
struct motor_command_passthrough<>
{
	motor_command_passthrough(uint8_t command)
		: syncword('/'),
		  argSize(1),
		  command(command)
	{
		checksum = compute_crc_checksum(&syncword, 3);
	}

	uint8_t syncword;
	uint8_t argSize;
	uint8_t command;

	uint16_t checksum;
};

#pragma pack()

enum motor_hardware_result : int
{
	command_result_good = 0,
	command_transfer_failed = (uint8_t)-1,
	command_no_response_received = (uint8_t)-2
};

const char *get_native_motor_command_name(uint8_t command);

const char *get_motor_result_state_name(uint8_t state);

const char *get_feedback_controller_name(uint8_t feedbackController);

#define PERSISTENT_OPERATION_RESULT_OFFSET 1

/**
 * @brief Enum defining results for interacting with persistent storage
 *
 */
enum persistent_operation_result
{
	persistent_operation_successful = 0,
	persistent_operation_failed_to_erase = 1 << PERSISTENT_OPERATION_RESULT_OFFSET,
	persistent_operation_failed_to_write = 2 << PERSISTENT_OPERATION_RESULT_OFFSET,
};

enum persistent_operation_error_reason
{
	persistent_operation_hardware_error = 0,
	persistent_operation_value_error = 1,
};

typedef uint8_t persistent_operation_result_t;

#define PERSISTENT_OPERATION_RESULT_MASK (0x3 << PERSISTENT_OPERATION_RESULT_OFFSET)

template <typename T>
T *read_detail(uint8_t *&args, uint8_t *end)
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

struct motor_command_corruption_details
{
	uint16_t calculatedChecksum;
	uint16_t receivedChecksum;
};

struct motor_command_response_mismatch_details
{
	uint8_t sentCommand;
	uint8_t receivedCommand;
};

struct motor_command_execution_state_details
{
	uint8_t commandId;
	uint8_t state;
};
