#pragma pack(1)
#include "checksum.h"
#include "fixed_point.hpp"
#include "packed_utils.hpp"
#include "robot_hardware/interface.h"
#include <cstdint>

template <typename... ArgsT>
struct motor_hardware_command
{
	motor_hardware_command(uint32_t commandID, ArgsT... args)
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
struct motor_hardware_command<>
{
	motor_hardware_command(uint32_t commandID)
		: commandID(commandID)
	{
	}

	uint32_t commandID;
	uint32_t timestamp;
};

template <typename... ArgsT>
motor_hardware_command(uint32_t, ArgsT...) -> motor_hardware_command<ArgsT...>;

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
	return motor_native_conversion<T>::apply(args);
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

#define COMMAND_GROUP_OFFSET 5
#define COMMAND_GROUP_MASK	 0xe0

#define COMMAND_IDENTIFIER_OFFSET 0
#define COMMAND_IDENTIFIER_MASK	  0x1F

#define SYSTEM_COMMAND_GROUP		0 << COMMAND_GROUP_OFFSET
#define COMMUNICATION_COMMAND_GROUP 1 << COMMAND_GROUP_OFFSET
#define MOTOR_COMMAND_GROUP			2 << COMMAND_GROUP_OFFSET
#define PERIPHERAL_COMMAND_GROUP	3 << COMMAND_GROUP_OFFSET
#define UNKNOWN_COMMAND_GROUP		7 << COMMAND_GROUP_OFFSET

typedef enum command_group_enum
{
	system_command_group = SYSTEM_COMMAND_GROUP,
	communication_command_group = COMMUNICATION_COMMAND_GROUP,
	motor_command_group = MOTOR_COMMAND_GROUP,
	peripheral_command_group = PERIPHERAL_COMMAND_GROUP,
	unknown_command_group = UNKNOWN_COMMAND_GROUP,
} command_group_enum;

enum native_motor_commands
{
	arm_motor_motor_control_command = 0 | motor_command_group,
	disarm_motor_motor_control_command = 1 | motor_command_group,
	get_motor_status_motor_control_command = 2 | motor_command_group,
	get_motor_control_config_motor_control_command = 3 | motor_command_group,

	set_modulation_method_motor_control_command = 4 | motor_command_group,
	set_motion_method_motor_control_command = 5 | motor_command_group,

	set_motion_target_motor_control_command = 6 | motor_command_group,

	get_motor_error_motor_control_command = 7 | motor_command_group,

	get_motor_pid_parameters_motor_control_command = 8 | motor_command_group,
	set_motor_pid_parameters_motor_control_command = 9 | motor_command_group,

	start_measuring_pid_metrics_motor_control_command = 10 | motor_command_group,
	stop_measuring_pid_metrics_motor_control_command = 11 | motor_command_group,
	get_pid_metrics_motor_control_command = 12 | motor_command_group,

	get_low_pass_filter_parameters = 13 | motor_command_group,
	set_low_pass_filter_parameters = 14 | motor_command_group,

	save_motor_parameters = 15 | motor_command_group,
	load_motor_parameters = 16 | motor_command_group,
	clear_motor_parameters = 17 | motor_command_group,

	get_available_peripherals_command = 0 | peripheral_command_group,
	get_peripherals_state_command = 1 | peripheral_command_group,
	set_light_state_command = 2 | peripheral_command_group,

	keep_communications_alive_command = 0 | communication_command_group,
	get_communications_timeout_config_command = 1 | communication_command_group,
	set_communications_timeout_config_command = 2 | communication_command_group,

	shutdown_system_command = 3 | communication_command_group
};

typedef enum command_response_enum
{
	command_parse_error = ((uint8_t)-1),
	command_response_buffer_full = ((uint8_t)-2),
	command_receive_buffer_full = ((uint8_t)-3),
	command_unrecognized_group_error = ((uint8_t)-4),
	command_checksum_error = ((uint8_t)-5),
	command_timeout_error = ((uint8_t)-6),
	command_unknown_internal_error = ((uint8_t)-7),
	command_unknown_error = ((uint8_t)-8),
	command_arguments_received_less_then_required = ((uint8_t)-9),
	command_unknown_target = ((uint8_t)-10),
	command_invalid_parameter = ((uint8_t)-11),
	command_safety_check_failed = ((uint8_t)-12),
	command_unrecognized_command_identifier = ((uint8_t)-13),
	command_persistent_operation_failed = ((uint8_t)-14),
} command_response_enum;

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