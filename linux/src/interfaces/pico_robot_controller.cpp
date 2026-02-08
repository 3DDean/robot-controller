#include "interfaces/pico_robot_controller.hpp"
#include "robot_hardware/motion_interface.h"

const char *get_robot_command_name_string(uint8_t command)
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
		return nullptr;
	}
}

const char *get_robot_response_state_string(uint8_t state)
{
	switch (state)
	{
	case command_ok:
		return "command_ok";
	case command_failed_buffer_allocation_failed:
		return "buffer_allocation_failed";
	// case command_failed_command_already_buffered:
	// 	return "command_already_buffered";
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
		return nullptr;
	}
}
