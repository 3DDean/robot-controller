#pragma once
#include "libusb.hpp"
#include "robot_hardware/interface.h"
#include <cassert>
#include <cstring>
#include <sstream>
#include <iostream>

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
	case command_failed_multi_motor_command_buffer_unavailble:
		return "multi_motor_command_buffer_unavailble";
	case command_response_failed_missing_state:
		return "command_response_failed_missing_state";
	case command_response_single_exceeds_max_size:
		return "command_response_single_exceeds_max_size";
	case command_failed_multi_motor_command_buffer_size_exceeds_allocated:
		return "multi_motor_command_buffer_size_exceeds_allocated";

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

	// case ARM_MOTOR_COMMAND_USB:
	// return "ARM_MOTOR_COMMAND_USB";
	// case DISARM_MOTOR_COMMAND_USB:
	// return "DISARM_MOTOR_COMMAND_USB";
	case GET_MOTOR_STATE_COMMAND_USB:
		return "GET_MOTOR_STATE_COMMAND_USB";
	case SET_MOTION_CONTROL_METHOD_COMMAND_USB:
		return "SET_MOTION_CONTROL_METHOD_COMMAND_USB";
	case SET_MODULATION_METHOD_MOTOR_USB:
		return "SET_MODULATION_METHOD_MOTOR_USB";
	case GET_MOTOR_CONTROL_CONFIG_USB:
		return "GET_MOTOR_CONTROL_CONFIG_USB";

	// case SET_VELOCITY_COMMAND_USB:
	// return "SET_VELOCITY_COMMAND_USB";
	case GET_MOTOR_ERROR_COMMAND_USB:
		return "GET_MOTOR_ERROR_COMMAND_USB";
	case GET_MOTOR_PID_PARAMETERS_COMMAND_USB:
		return "GET_MOTOR_PID_PARAMETERS_COMMAND_USB";
	case SET_MOTOR_PID_PARAMETERS_COMMAND_USB:
		return "SET_MOTOR_PID_PARAMETERS_COMMAND_USB";
	case START_MEASURING_PID_METRICS_COMMAND_USB:
		return "START_MEASURING_PID_METRICS_COMMAND_USB";
	case STOP_MEASURING_PID_METRICS_COMMAND_USB:
		return "STOP_MEASURING_PID_METRICS_COMMAND_USB";
	case GET_MEASURED_PID_METRICS_COMMAND_USB:
		return "GET_MEASURED_PID_METRICS_COMMAND_USB";

	case GET_MOTOR_HEARTBEAT_CONFIG_USB:
		return "GET_MOTOR_HEARTBEAT_CONFIG_USB";
	case SET_MOTOR_HEARTBEAT_CONFIG_USB:
		return "SET_MOTOR_HEARTBEAT_CONFIG_USB";

	case GET_MOTOR_TIMEOUT_CONFIG_USB:
		return "GET_MOTOR_TIMEOUT_CONFIG_USB";
	case SET_MOTOR_TIMEOUT_CONFIG_USB:
		return "SET_MOTOR_TIMEOUT_CONFIG_USB";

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

	get_available_peripherals_command = 0 | peripheral_command_group,
	get_peripherals_state_command = 1 | peripheral_command_group,
	set_light_state_command = 2 | peripheral_command_group,

	keep_communications_alive_command = 0 | communication_command_group,
	get_communications_timeout_config_command = 1 | communication_command_group,
	set_communications_timeout_config_command = 2 | communication_command_group,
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
	default:
		return "unknown command";
	}
}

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

struct motor_hardware
{
	motor_hardware(){
	}

	motor_hardware(usb_device_handle &&handle)
		: deviceHandle(std::move(handle))
	{
		// if()
		deviceHandle.reset();
		// deviceHandle.set_auto_detach_kernel_driver(1);

		// Calling device configuration breaks things
		//  deviceHandle.set_configuration(0);
		deviceHandle.claim_interface(0);
	}
	// motor_hardware&& operator=(usb_device_handle &&handle)
	// {
	// 	deviceHandle = std::move(handle);
	// 	return std::move(*this);
	// }

	int arm_motor()
	{
		command_response response = send_command(ARM_MOTION_DRIVER);

		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return command_no_response_received;

		int result = response.buffer[1];
		get_motion_driver_command_response_string(ARM_MOTION_DRIVER, response.buffer);

		return response.buffer[1];
	}

	int disarm_motor()
	{
		command_response response = send_command(DISARM_MOTION_DRIVER);
		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return command_no_response_received;

		int result = response.buffer[1];
		get_motion_driver_command_response_string(DISARM_MOTION_DRIVER, response.buffer);

		return response.buffer[1];
	}

	int set_motion_control_method(uint8_t motionMethod)
	{
		command_response response = send_command(SET_MOTION_CONTROL_METHOD_COMMAND_USB, motionMethod);
		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return command_no_response_received;

		int result = response.buffer[1];
		get_motion_driver_command_response_string(SET_MOTION_CONTROL_METHOD_COMMAND_USB, response.buffer);

		return response.buffer[1];
	}

	int set_modulation_method(uint8_t motionMethod)
	{
		command_response response = send_command(SET_MOTION_CONTROL_METHOD_COMMAND_USB, motionMethod);
		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return command_no_response_received;

		int result = response.buffer[1];
		get_motion_driver_command_response_string(SET_MOTION_CONTROL_METHOD_COMMAND_USB, response.buffer);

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

		int result = response.buffer[1];
		get_motion_driver_command_response_string(SET_VELOCITY_TARGET_MOTION_DRIVER, response.buffer);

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

		int result = response.buffer[1];
		get_motion_driver_command_response_string(SET_MOTOR_HEARTBEAT_CONFIG_USB, response.buffer);

		return response.buffer[1];
	}

	int set_motor_timeout_config(motor_timeout_behavior_t behavior, uint16_t periodMS)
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

		int result = response.buffer[1];
		get_motion_driver_command_response_string(SET_MOTOR_TIMEOUT_CONFIG_USB, response.buffer);

		return response.buffer[1];
	}

	// TODO implement force option in pico firmware
	int initialize_motion_driver(bool force)
	{
		command_response response =
			send_command(REINITIALIZE_MOTOR_MOTION_DRIVER, force);

		if (response.transferred == 0)
			return command_transfer_failed;

		if (response.received == 0)
			return (int)command_no_response_received;

		int result = response.buffer[1];
		get_motion_driver_command_response_string(REINITIALIZE_MOTOR_MOTION_DRIVER, response.buffer);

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

		int result = response.buffer[1];
		get_motion_driver_command_response_string(GET_MOTION_DRIVER_STATE, response.buffer);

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

		int result = response.buffer[1];
		get_motion_driver_command_response_string(GET_MOTION_DRIVER_ERROR, &response.buffer[3]);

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

		int result = response.buffer[1];
		get_motion_driver_command_response_string(CLEAR_MOTION_DRIVER_ERROR, response.buffer);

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

	bool is_good()
	{
		return deviceHandle.is_good();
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