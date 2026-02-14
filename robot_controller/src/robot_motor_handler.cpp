#include "robot_motor_handler.hpp"
#include "interfaces/motor_firmware.hpp"
#include "motor_command.hpp"

// #include "interfaces/motor_firmware.hpp"
int32_t timeout;
bool robot_motor_handler::arm()
{
	motor_command<> command(motorID, arm_motor_motor_control_command);
	// Possible errors command_safety_check_failed
	// return send_command(arm_motor_motor_control_command);
	return send_command(command, timeout);
}

bool robot_motor_handler::disarm()
{
	motor_command<> command(motorID, disarm_motor_motor_control_command);

	return send_command(command, timeout);
}

bool robot_motor_handler::get_state(motor_state_packed &state)
{
	motor_command<> command(motorID, get_motor_status_motor_control_command);

	return send_command(command, state, timeout);
}

bool robot_motor_handler::get_control_config(motion_control_config &motionConfig)
{
	motor_command<> command(motorID, get_motor_control_config_motor_control_command);

	return send_command(command, motionConfig, timeout);
}

bool robot_motor_handler::set_modulation_method(motor_control_modulation_method_t method)
{
	motor_command command(motorID, set_modulation_method_motor_control_command, method);

	return send_command(command, timeout);
}

bool robot_motor_handler::set_motion_method(motor_control_motion_control_method_t method)
{
	motor_command command(motorID, set_motion_method_motor_control_command, method);

	return send_command(command, timeout);
}

bool robot_motor_handler::set_motion_target(
	float target)
{
	motor_command command(motorID, set_motion_target_motor_control_command, target);

	return send_command(command, timeout);
}

bool robot_motor_handler::get_motor_error()
{
	motor_command<> command(motorID, get_motor_error_motor_control_command);

	return send_command(command, timeout);
}

bool robot_motor_handler::get_pid_parameters(feedback_controller_enum_t identifier,
											 set_feedback_controller_parameters &parameters)
{
	motor_command command(motorID, get_motor_pid_parameters_motor_control_command, identifier);

	return send_command(command, parameters, timeout);
}

bool robot_motor_handler::set_pid_parameters(
	feedback_controller_enum_t identifier, feedback_controller_parameters parameters)
{
	motor_command command(motorID, set_motor_pid_parameters_motor_control_command, identifier, parameters);

	return send_command(command, timeout);
}

bool robot_motor_handler::start_measuring_pid_metrics(
	feedback_controller_enum_t identifier, float setValue, float desiredAmplitude)
{
	motor_command command(motorID, start_measuring_pid_metrics_motor_control_command, identifier, setValue, desiredAmplitude);

	return send_command(command, timeout);
}

bool robot_motor_handler::stop_measuring_pid_metrics()
{
	motor_command<> command(motorID, stop_measuring_pid_metrics_motor_control_command);

	return send_command(command, timeout);
}

bool robot_motor_handler::get_pid_metrics(pid_performance_metrics_packed &metrics)
{
	motor_command<> command(motorID, get_pid_metrics_motor_control_command);

	return send_command(command, metrics, timeout);
}

bool robot_motor_handler::set_light_state(bool enableLowerLight, bool enableUpperLight, uint8_t indicatorLight)
{
	uint8_t lightState = (uint8_t)enableLowerLight | (enableUpperLight << 1) | ((indicatorLight & 3) << 1);

	motor_command command(motorID, set_light_state_command, lightState);

	return send_command(command, timeout);
}

bool robot_motor_handler::set_indicator_light_usage(indicator_light_usage_enum_t indicatorLightUsage)
{
	// uint8_t lightState = (uint8_t)enableLowerLight | (enableUpperLight << 1);

	motor_command command(motorID, set_indicator_light_usage_command, indicatorLightUsage);

	return send_command(command, timeout);
}

bool robot_motor_handler::keep_alive()
{
	motor_command<> command(motorID, keep_communications_alive_command);

	return send_command(command, timeout);
}

bool robot_motor_handler::get_communication_timeout_config(communication_timeout_config_packed &config)
{
	motor_command<> command(motorID, get_pid_metrics_motor_control_command);

	return send_command(command, config, timeout);
}

bool robot_motor_handler::set_communications_timeout_config(
	timeout_behavior_enum_t behavior, uint16_t periodMS)
{
	motor_command command(motorID, set_communications_timeout_config_command, behavior, periodMS);

	return send_command(command, timeout);
}

bool robot_motor_handler::get_low_pass_filter(low_pass_filter_enum_t identifier, float &constant)
{
	motor_command command(motorID, get_low_pass_filter_parameters, identifier);

	return send_command(command, constant, timeout);
}

bool robot_motor_handler::set_low_pass_filter(low_pass_filter_enum_t identifier, float constant)
{
	motor_command command(motorID, set_low_pass_filter_parameters, constant);

	return send_command(command, timeout);
}

bool robot_motor_handler::lock_persistent_settings()
{
	motor_command<> command(motorID, lock_persistent_settings_motor_control_command);

	return send_command(command, timeout);
}

bool robot_motor_handler::unlock_persistent_settings()
{
	motor_command<> command(motorID, unlock_persistent_settings_motor_control_command);

	return send_command(command, timeout);
}

bool robot_motor_handler::save_settings()
{
	motor_command<> command(motorID, save_motor_parameters);

	return send_command(command, timeout);
}

bool robot_motor_handler::load_settings(bool forceDefault)
{
	motor_command command(motorID, load_motor_parameters, (uint8_t)forceDefault);

	return send_command(command, timeout);
}

bool robot_motor_handler::clear_persistent_settings()
{
	motor_command<> command(motorID, clear_motor_parameters);

	return send_command(command, timeout);
}

bool robot_motor_handler::shutdown_motor()
{
	const motor_command<> command(motorID, shutdown_system_command);

	return send_command(command, timeout);
}
