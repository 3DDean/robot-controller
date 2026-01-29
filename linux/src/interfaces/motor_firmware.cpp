#include "interfaces/motor_firmware.hpp"

const char *get_native_motor_command_name(uint8_t command)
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

const char *get_motor_result_state_name(uint8_t state)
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

const char *get_feedback_controller_name(uint8_t feedbackController)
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
