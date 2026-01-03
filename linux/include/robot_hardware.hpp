#pragma once
#include "checksum.h"
#include "libusb.hpp"
#include "robot_hardware/interface.h"
#include <cassert>
#include <cstring>
#include <fixed_point.hpp>
#include <iostream>
#include <packed_utils.hpp>
#include <sstream>

// TODO add processing for motor persistent operations result
// TODO add enums for motors low pass filter
// TODO add functions for locking/unlocking motor's persistent settings

#pragma pack(1)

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

inline const char *get_response_state_string(uint8_t state)
{
	switch (state)
	{
	case command_ok:
		return "command_ok";
	case command_failed_buffer_allocation_failed:
		return "buffer_allocation_failed";
	case command_failed_command_already_buffered:
		return "command_already_buffered";
	case command_failed_command_already_queued:
		return "command_already_queued";
	case command_failed_incorrect_motion_mode:
		return "incorrect_motion_mode";
	case command_response_failed_missing_state:
		return "command_response_failed_missing_state";
	case command_failed_missing_header:
		return "missing_header";
	case command_failed_invalid_identifier:
		return "invalid_identifier";
	case command_failed_incorrect_packet_size:
		return "incorrect_packet_size";

	// Indicates a mismatch between
	case command_failed_command_id_mismatch:
		return "command_id_mismatch";
	case command_failed_data_corruption:
		return "data_corruption";
	case command_failed_execution_state_not_ok:
		return "execution_state_not_ok";

	case command_failed_timeout:
		return "timeout";
	case command_failed_not_implemented:
		return "not_implemented";
	case command_failed_unknown_command:
		return "unknown_command";
	case command_failed_result_not_set:
		return "result_not_set";

	case command_failed_motor_response_read_would_overflow:
		return "motor_response_read_would_overflow";
	case command_failed_invalid_motor_identifier:
		return "invalid_motor_identifier";

	case command_failed_capability_missing:
		return "capability_missing";
	case command_failed_motion_driver_parameter_not_found:
		return "motion_driver_parameter_not_found";

	case command_failed_failed_to_allocate_command_group_response:
		return "failed_to_allocate_command_group_response";
	case command_failed_failed_to_reserve_callback_slot:
		return "failed_to_reserve_callback_slot";
	case command_failed_to_reserve_result_buffer:
		return "to_reserve_result_buffer";

	case command_failed_motion_driver_motor_error:
		return "motion_driver_motor_error";
	case command_failed_no_error_to_get:
		return "no_error_to_get";
	case command_failed_no_error_to_clear:
		return "no_error_to_clear";
	case command_failed_previous_error_not_cleared:
		return "previous_error_not_cleared";
	case command_failed_motor_already_initialized:
		return "motor_already_initialized";
	case command_failed_timeout_no_syncword:
		return "command_failed_timeout_no_syncword";
	case command_failed_motor_responded_unknown_command:
		return "command_failed_motor_responded_unknown_command";
	case command_failed_motor_checksum_check_failed:
		return "command_failed_motor_checksum_check_failed";
	case command_failed_incorrect_passthrough_mode:
		return "command_failed_incorrect_passthrough_mode";

	case command_failed_passthrough_missing_syncword:
		return "command_failed_passthrough_missing_syncword";
	case command_failed_passthrough_size_incorrect:
		return "command_failed_passthrough_size_incorrect";
	case command_failed_argument_missing:
		return "command_failed_argument_missing";
	case command_failed_result_would_overflow:
		return "command_failed_result_would_overflow";
	default:
		return "unknown state";
	}
}

inline const char *get_command_string(uint8_t command)
{
	switch (command)
	{
	case ARM_MOTION_DRIVER:
		return "ARM_MOTION_DRIVER";
	case DISARM_MOTION_DRIVER:
		return "DISARM_MOTION_DRIVER";

	case SET_VELOCITY_TARGET_MOTION_DRIVER:
		return "SET_VELOCITY_TARGET_MOTION_DRIVER";
	case GET_VELOCITY_TARGET_MOTION_DRIVER:
		return "GET_VELOCITY_TARGET_MOTION_DRIVER";
	case SET_ORIENTATION_TARGET_MOTION_DRIVER:
		return "SET_ORIENTATION_TARGET_MOTION_DRIVER";
	case GET_ORIENTATION_TARGET_MOTION_DRIVER:
		return "GET_ORIENTATION_TARGET_MOTION_DRIVER";

	case SET_MOTION_DRIVER_PARAMETER:
		return "SET_MOTION_DRIVER_PARAMETER";
	case GET_MOTION_DRIVER_PARAMETER:
		return "GET_MOTION_DRIVER_PARAMETER";

	case SET_MOTION_DRIVER_TIMEOUT_CONFIG:
		return "SET_MOTION_DRIVER_TIMEOUT_CONFIG";
	case GET_MOTION_DRIVER_TIMEOUT_CONFIG:
		return "GET_MOTION_DRIVER_TIMEOUT_CONFIG";

	case REINITIALIZE_MOTOR_MOTION_DRIVER:
		return "REINITIALIZE_MOTOR_MOTION_DRIVER";
	case GET_MOTION_DRIVER_ERROR:
		return "GET_MOTION_DRIVER_ERROR";
	case CLEAR_MOTION_DRIVER_ERROR:
		return "CLEAR_MOTION_DRIVER_ERROR";
	case GET_MOTION_DRIVER_STATE:
		return "GET_MOTION_DRIVER_STATE";

	default:
		return "unknown command id";
	}
}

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

inline const char *get_native_motor_command_name(uint8_t command)
{
	switch (command)
	{
	case arm_motor_motor_control_command:
		return "arm_motor";
	case disarm_motor_motor_control_command:
		return "disarm_motor";
	case get_motor_status_motor_control_command:
		return "get_motor_status";
	case get_motor_control_config_motor_control_command:
		return "get_motor_control_config";

	case set_modulation_method_motor_control_command:
		return "set_modulation_method";
	case set_motion_method_motor_control_command:
		return "set_motion_method";

	case set_motion_target_motor_control_command:
		return "set_motion_target";

	case get_motor_error_motor_control_command:
		return "get_motor_error";

	case get_motor_pid_parameters_motor_control_command:
		return "get_motor_pid_parameters";
	case set_motor_pid_parameters_motor_control_command:
		return "set_motor_pid_parameters";

	case start_measuring_pid_metrics_motor_control_command:
		return "start_measuring_pid_metrics";
	case stop_measuring_pid_metrics_motor_control_command:
		return "stop_measuring_pid_metrics";
	case get_pid_metrics_motor_control_command:
		return "get_pid_metrics";

	case get_available_peripherals_command:
		return "get_available_peripherals";
	case get_peripherals_state_command:
		return "get_peripherals_state";
	case set_light_state_command:
		return "set_light_state";

	case keep_communications_alive_command:
		return "keep_communications_alive";
	case get_communications_timeout_config_command:
		return "get_communications_timeout_config";
	case set_communications_timeout_config_command:
		return "set_communications_timeout_config";
	default:
		return NULL;
	}
}

inline const char *get_motor_result_state_name(uint8_t state)
{
	switch (state)
	{
	case command_parse_error:
		return "parse_error";
	case command_response_buffer_full:
		return "response_buffer_full";
	case command_receive_buffer_full:
		return "receive_buffer_full";
	case command_unrecognized_group_error:
		return "unrecognized_group_error";
	case command_checksum_error:
		return "checksum_error";
	case command_timeout_error:
		return "timeout_error";
	case command_unknown_internal_error:
		return "unknown_internal_error";
	case command_unknown_error:
		return "unknown_error";
	case command_arguments_received_less_then_required:
		return "arguments_received_less_then_required";
	case command_unknown_target:
		return "unknown_target";
	case command_invalid_parameter:
		return "invalid_parameter";
	case command_safety_check_failed:
		return "safety_check_failed";
	case command_unrecognized_command_identifier:
		return "unrecognized_command_identifier";
	case command_persistent_operation_failed:
		return "command_persistent_operation_failed";
	default:
		return "unknown state";
	}
}

inline const char *get_feedback_controller_name(uint8_t feedbackController)
{
	switch (feedbackController)
	{
	case 0:
		return "direct current feedback controller";
	case 1:
		return "quadrature current feedback controller";
	case 2:
		return "velocity feedback controller";
	case 3:
		return "angle feedback controller";
	default:
		return "unknown feedback controller";
	}
}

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

inline std::string get_motor_result_details(uint8_t command, uint8_t state, uint8_t *&args, uint8_t *end)
{
	std::stringstream output;

	if (state != command_ok)
	{
		switch (state)
		{
		case command_failed_motor_response_read_would_overflow: {
			uint8_t *packetSize = read_detail<uint8_t>(args, end);
			if (packetSize)
			{
				output << "Received Size " << (uint32_t)*packetSize;
			}
		}
		break;
		case command_failed_data_corruption: {
			motor_command_corruption_details *details = read_detail<motor_command_corruption_details>(args, end);
			if (details)
			{
				output << "Computed: " << (uint32_t)details->calculatedChecksum
					   << ", Received: " << (uint32_t)details->receivedChecksum;
			}
			break;
		}
		case command_failed_command_id_mismatch: {
			motor_command_response_mismatch_details *details = read_detail<motor_command_response_mismatch_details>(args, end);
			if (details)
			{
				const char *sendCommandStr = get_native_motor_command_name(details->sentCommand);
				const char *rxCommandStr = get_native_motor_command_name(details->receivedCommand);

				output << "Tx: ";
				if (sendCommandStr)
				{
					output << sendCommandStr;
				}
				else
				{
					output << (uint32_t)details->sentCommand;
				}
				output << ", Rx: ";
				if (rxCommandStr)
				{
					output << rxCommandStr;
				}
				else
				{
					output << (uint32_t)details->receivedCommand;
				}
				// output << "\n";
			}
		}
		break;

		// This one is a pass through and should probably return stuff like args
		case command_failed_execution_state_not_ok: {
			motor_command_execution_state_details *details = read_detail<motor_command_execution_state_details>(args, end);
			if (details)
			{
				output << "Command: " << get_native_motor_command_name(details->commandId) << ", ";
				output << "State: " << get_motor_result_state_name(details->state);
			}
		}
		break;

		default:
			break;
		}
	}

	return output.str();
}

inline void get_motion_driver_command_response_string(uint32_t command, uint8_t buffer[])
{
	const uint32_t MOTOR_COUNT = 2;
	// uint8_t command = buffer[0];
	uint8_t state = buffer[1];
	uint8_t argsSize = buffer[2];

	uint8_t *resultsStart = &buffer[3];

	uint8_t *detailsStart = resultsStart + MOTOR_COUNT;
	uint8_t *bufferEnd = &buffer[64];

	// assert(command & 0xE0 == motion_driver_command);

	const char *commandStr = get_command_string(command);
	const char *stateStr = get_response_state_string(state);
	std::cout << "Command ";
	if (state == command_ok)
		std::cout << "Succeeded";
	else
		std::cout << "Failed";

	std::cout << ": " << commandStr;

	if (state == command_ok)
	{
		std::cout << "\n\n";

		return;
	}

	if (state != command_failed_motion_driver_motor_error)
	{
		std::cout << ", State: " << stateStr;
	}
	std::cout << "\n";

	if (state == command_failed_motion_driver_motor_error)
	{
		for (size_t i = 0; i < 2; i++)
		{
			uint8_t result = resultsStart[i];

			std::cout << "\tMotor " << i << ": " << get_response_state_string(result) << ", ";
			std::cout << get_motor_result_details(command, result, detailsStart, bufferEnd) << "\n";
		}
	}
	else
	{
	}
	std::cout << "\n";
}

#define LOG_DATA(...) printf(__VA_ARGS__);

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
	bool read_args(T &arg)
	{
		if (argSize != sizeof(T))
		{
			LOG_DATA("Incorrect arg size, Received %i, Expected %i", argSize, (uint32_t)sizeof(T))
			return false;
		}
		arg = *(T *)args;
		return true;
	}

	template <typename T>
	bool read_motor_args(T &arg)
	{
		const uint32_t totalSize = sizeof(T) + sizeof(direct_motor_command_response);
		if (argSize != totalSize)
		{
			LOG_DATA("Incorrect arg size for direct command, Received %i, Expected %i", argSize, (uint32_t)totalSize)
			return false;
		}

		direct_motor_command_response *directResponse = (direct_motor_command_response *)args;

		arg = *(T *)directResponse->args;
		return true;
	}
};

/**
 * @brief Manages motor hardware
 *
 */
struct motor_hardware
{
	enum class command_result
	{
		good,
		communication_error,
		fatal_communication_error,
		state_error,
		// Only used for an error with a direct motor command
		motor_state_error,
	};

	motor_hardware();

	motor_hardware(usb_device_handle &&handle);

	bool is_good();
	// TODO add imu sensor readings
	// TODO Add commands setting motion_control_command_timeout_congfig

	/**
	 * @brief Have the motion driver to start controlling motion
	 *
	 * @param response Response data
	 * @return command_result Details about the command execution
	 */
	command_result arm_motion(
		device_response &response);

	/**
	 * @brief Have the motion driver to stop controlling motion
	 *
	 * @param response Response data
	 * @return command_result Details about the command execution
	 */
	command_result disarm_motion(
		device_response &response);

	/**
	 * @brief Have the motion driver attempt to maintain desired rotational and linear velocity
	 *
	 * @param response Response Data
	 * @param linear Forward linear velocity
	 * @param rotational Rotational velocity
	 * @return command_result Details about the command execution
	 */
	command_result set_motion_velocity(
		device_response &response,
		float linear,
		float rotational);

	/**
	 * @brief Set's how the robot controller should handle the status heartbeats
	 *
	 * @param response Response Data
	 * @param retries How many times the controller should retry a heartbeat on an error result
	 * @param periodMS Determines how long to wait between heartbeats
	 * @param timeoutMS How long to wait before timing out when a motor hasn't sent a response packet
	 * @return command_result Details about the command execution
	 */
	command_result set_motor_heartbeat_config(
		device_response &response,
		uint8_t retries,
		uint16_t periodMS,
		uint16_t timeoutMS);

	// This one probably shouldn't
	/**
	 * @brief Have the motion driver set how the motors will handle timeouts
	 *
	 * @param response Response Data
	 * @param behavior How the motor should behave on timeout
	 * @param periodMS How long to wait before trigging a timeout
	 * @return command_result Details about the command execution
	 */
	command_result set_motor_timeout_config(
		device_response &response,
		motor_timeout_behavior_t behavior,
		uint16_t periodMS);

	/**
	 * @brief Have the robot controller initialize it's motion driver
	 *
	 * @param response Response data
	 * @param force Whether the initialization process should be force
	 * @return command_result Details about the command execution
	 */
	command_result initialize_motion_driver(
		device_response &response,
		bool force);

	/**
	 * @brief Get the motion driver state
	 *
	 * @param response Response data
	 * @return command_result Details about the command execution
	 */
	command_result get_motion_driver_state(
		device_response &response);

	/**
	 * @brief Get the error details of the motion driver if it has any
	 *
	 * @param response Response data
	 * @return command_result Details about the command execution
	 */
	command_result get_motion_driver_error(
		device_response &response);

	/**
	 * @brief Clear any errors the motion driver might have
	 *
	 * @param response
	 * @return command_result Details about the command execution
	 */
	command_result clear_motion_driver_error(device_response &response);

	/**
	 * @brief Send a do nothing command so the motion driver doesn't timeout
	 * 
	 * @param response 
	 * @return command_result 
	 */
	command_result keep_motion_alive(device_response &response);

	/**
	 * @brief Enables sending of commands directly to the motors, but disables the motion control driver
	 *
	 * @param response Response data
	 * @return command_result Details about the command execution
	 */
	command_result enable_direct_motor_commands(
		device_response &response);

	/**
	 * @brief  sending of commands directly to the motors, but disables the motion control driver
	 *
	 * @param response Response data
	 * @return command_result Details about the command execution
	 */
	command_result disable_direct_motor_commands(
		device_response &response);

	/**
	 * @brief Enable power to a motor
	 *
	 * @param response Response data
	 * @param motor Identifier for the target motor
	 * @return command_result Details about the command execution
	 */
	command_result arm_motor(
		device_response &response,
		uint8_t motor);

	/**
	 * @brief Disable power to a motor
	 *
	 * @param response No response args,
	 * @param motor Identifier for the target motor
	 * @return command_result Details about the command execution
	 */
	command_result disarm_motor(
		device_response &response,
		uint8_t motor);

	/**
	 * @brief Get the state of the motor
	 *
	 * @param response Response data, Args can be interpreted as motor_state struct
	 * @param motor Identifier for the target motor
	 * @return command_result Details about the command execution
	 */
	command_result get_motor_state(
		device_response &response,
		uint8_t motor);

	/**
	 * @brief Get the motion and modulation methods used to control motors movement
	 *
	 * @param response Responses args can be interpreted as motion_config_packed
	 * @param motor Identifier for the target motor
	 * @return command_result Details about the command execution
	 */
	command_result get_motor_control_config(
		device_response &response,
		uint8_t motor);

	/**
	 * @brief Set the modulation method used to energize motor coils
	 *
	 * @param response Response data, standard status codes + invalid enum, no return args
	 * @param motor Identifier for the target motor
	 * @param method Modulation method to use
	 * @return command_result Details about the command execution
	 */
	command_result set_motor_modulation_method(
		device_response &response,
		uint8_t motor,
		modulation_method_t method);

	/**
	 * @brief Set the motion method the motor uses to control it's rotation
	 *
	 * @param response Response data, standard status codes
	 * @param motor Identifier for the target motor
	 * @param method Motion method to use
	 * @return command_result Details about the command execution
	 */
	command_result set_motor_motion_method(
		device_response &response,
		uint8_t motor,
		motion_method_t method);

	/**
	 * @brief Set the motion target the motor will attempt to reach
	 *
	 * @param response Response data, standard status codes
	 * @param motor Identifier for the target motor
	 * @param target This can be interpreted as current, position, or velocity depending on motion method
	 * @return command_result Details about the command execution
	 */
	command_result set_motor_motion_target(
		device_response &response,
		uint8_t motor,
		float target);

	/**
	 * @brief Get any errors the motor might have
	 *
	 * Error codes:
	 *
	 * @param response Response data
	 * @param motor Identifier for the target motor
	 * @return command_result Details about the command execution
	 */
	command_result get_motor_error(
		device_response &response,
		uint8_t motor);

	/**
	 * @brief Get the pid parameters for a motor's feedback controller
	 *
	 * @param response Response data, Result args can be interpreted as feedback_controller_parameters
	 * @param motor Identifier for the target motor
	 *
	 * @return command_result Details about the command execution
	 */
	command_result get_motor_pid_parameters(
		device_response &response,
		uint8_t motor,
		feedback_controller_enum_t identifier);

	/**
	 * @brief Set the pid parameters the motor will use for a feedback controller
	 *
	 * Result codes: Standard Results, invalid_enum
	 *
	 * @param response Response data,
	 * @param motor Identifier for the target motor
	 * @param identifier Identitier for target feedback controller
	 * @param parameters Pid parameters
	 * @return command_result Details about the command execution
	 */
	command_result set_motor_pid_parameters(
		device_response &response,
		uint8_t motor,
		feedback_controller_enum_t identifier,
		feedback_controller_parameters parameters);

	/**
	 * @brief Start measuring the performance for a feedback controller
	 *
	 * Error codes: invalid enum
	 *
	 * @param response Response data,
	 * @param motor Identifier for the target motor
	 * @param identifier Identifier for the target motor
	 * @param setValue Set value for the metrics test
	 * @param desiredAmplitude How close the actual value should be to stop measuring rise time
	 * @return command_result Details about the command execution
	 */
	command_result start_measuring_pid_metrics(
		device_response &response,
		uint8_t motor,
		feedback_controller_enum_t identifier,
		float setValue,
		float desiredAmplitude);

	/**
	 * @brief Stop measuring the performance of a feedback controller
	 *
	 * @param response Response data,
	 * @param motor Identifier for the target motor
	 * @return command_result Details about the command execution
	 */
	command_result stop_measuring_pid_metrics(
		device_response &response,
		uint8_t motor);

	/**
	 * @brief Get measured feedback metrics for a feedback controller
	 *
	 * @param response Response data, Args can be interpreted as pid_performance_metrics_packed
	 * @param motor Identifier for the target motor
	 * @return command_result Details about the command execution
	 */
	command_result get_pid_metrics(
		device_response &response,
		uint8_t motor);

	/**
	 * @brief Get the available peripherals on a specific motor, This does not guarantee hardware is actually present, just the hardware can actually process it
	 *
	 * @param response Response data, Args are interpreted as a peripherals_available,
	 * @param motor Identifier for the target motor
	 * @return command_result Details about the command execution
	 */
	command_result get_available_motor_peripherals(
		device_response &response,
		uint8_t motor);

	/**
	 * @brief Get the peripherals state for a specific motor
	 *
	 * @param response Response data, Args are interpreted as light_state
	 * @param motor Identifier for the target motor
	 * @return command_result Details about the command execution
	 */
	command_result get_motor_peripherals_state(
		device_response &response,
		uint8_t motor);

	/**
	 * @brief Have the motor turn on or off it's lights if it has any
	 *
	 * @param response
	 * @param motor Identifier for the target motor
	 * @param enableLowerLight State of the upper light
	 * @param enableUpperLight State of the lower light
	 * @return command_result Details about the command execution
	 */
	command_result set_motor_light_state(
		device_response &response,
		uint8_t motor,
		bool enableLowerLight,
		bool enableUpperLight);

	/**
	 * @brief A command that does nothing expect prevent a communication timeout in the motor
	 *
	 * @param response Response data
	 * @param motor Identifier for the target motor
	 * @return true Command processed without issue and response is available
	 * @return false
	 */
	command_result motor_keep_alive(
		device_response &response,
		uint8_t motor);

	/**
	 * @brief Get the motor communication timeout config for a motor
	 *
	 * @param response Response data, communication_timeout_config_packed
	 * @param motor Identifier for the target motor
	 * @return command_result Details about the command execution
	 */
	command_result get_motor_communication_timeout_config(
		device_response &response,
		uint8_t motor);

	/**
	 * @brief Set communications timeout config for a specific motor
	 *
	 * @param response Response data,
	 * @param motor Identifier for the target motor
	 * @param behavior How the motor should behave when it times out
	 * @param periodMS How long to wait in milliseconds before motor declares a timeout
	 * @return command_result Details about the command execution
	 */
	command_result set_motor_communications_timeout_config(
		device_response &response,
		uint8_t motor,
		motor_timeout_behavior_t behavior,
		uint16_t periodMS);

	command_result get_low_pass_filter(device_response &response, uint8_t motor);

	command_result set_low_pass_filter(device_response &response, uint8_t motor);

	command_result save_settings(device_response &response, uint8_t motor);

	command_result load_settings(device_response &response, uint8_t motor, bool forceDefault);

	command_result clear_settings(device_response &response, uint8_t motor);

	command_result shutdown_motor(device_response &response, uint8_t motor);

  private:
	command_result process_libusb_result(libusb_error result);

	template <typename... ArgsT>
	command_result send_motor_passthrough_command(device_response &response, uint8_t motor, uint8_t nativeCommand, ArgsT... args)
	{
		command_result result = execute_command(response, MOTOR_PASSTHROUGH_COMMAND, motor, motor_command_passthrough<ArgsT...>(nativeCommand, args...));
		if (result != command_result::good)
			return result;

		direct_motor_command_response *directResponse = (direct_motor_command_response *)response.args;

		if (directResponse->motor != motor)
		{
			LOG_DATA("Direct motor command motor mismatch. Sent %i, Received%i\n", motor, directResponse->motor);
			return command_result::communication_error;
		}

		if (directResponse->state != command_ok)
		{
			// LOG_DATA("Direct motor command result error. Sent %s\n", get_motor_result_state_name(directResponse->directState));
			return command_result::motor_state_error;
		}

		return command_result::good;
	}

	/**
	 * @brief
	 *
	 * @param response
	 * @param commandID
	 * @param args
	 * @return command_result Details about the command execution
	 */
	template <typename... T>
	command_result execute_command(device_response &response, uint32_t commandID, T... args)
	{
		if (!is_good())
		{
			return command_result::fatal_communication_error;
		}

		if (command_result result = send_command_packet(commandID, args...); result != command_result::good)
		{
			if (communicationErrorCount++ < communicationErrorMax)
			{
				deviceHandle = usb_device_handle();
				LOG_DATA("Device timed out");
			}

			return result;
		}

		if (command_result result = read_result(response, 200); result != command_result::good)
		{
			if (communicationErrorCount++ < communicationErrorMax)
			{
				deviceHandle = usb_device_handle();
				LOG_DATA("Device timed out");
			}

			return result;
		}
		communicationErrorCount = 0;
		if (response.command != commandID)
		{
			LOG_DATA("Command response mismatch. Sent %i, Received%i\n", commandID, response.command);
			return command_result::communication_error;
		}

		if (response.state != command_ok)
		{
			return command_result::state_error;
		}

		return command_result::good;
	}

	template <typename... T>
	command_result send_command_packet(uint32_t commandID, T... args)
	{
		int transferredBytes = 0;
		motor_hardware_command<T...> command(commandID, args...);
		libusb_error transferResult = bulk_transfer(0x01, (uint8_t *)&command, sizeof(command), 50, transferredBytes);

		if (command_result result = process_libusb_result(transferResult); result != command_result::good)
		{
			LOG_DATA("Communications errored on command send\n");
			return result;
		}

		if (transferredBytes != sizeof(command))
		{
			LOG_DATA("Command transfer incomplete. Transferred %i, CommandSize %i\n", transferredBytes, (uint32_t)sizeof(command));
			return command_result::communication_error;
		}
		return command_result::good;
	}

	command_result read_result(device_response &response, unsigned int timeout);

	libusb_error bulk_transfer(unsigned char endpoint, uint8_t *data, size_t size, unsigned int timeout, int &transferredBytes);

	// TODO implement other commands

	// Consecutive errors
	uint32_t communicationErrorMax;
	uint32_t communicationErrorCount;
	usb_device_handle deviceHandle;
};