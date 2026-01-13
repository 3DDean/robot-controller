#pragma once
#include <chrono>
#include <stdio.h>
#include <sys/types.h>

#include "libusb.hpp"
#include "robot_hardware.hpp"
#include <libusb-1.0/libusb.h>
#include <thread>
#include <utility>
#include <vector>

#include "gamepad.h"
#include "log.hpp"
#include <iostream>

#define MOTOR_COUNT 2

void parse_command_error(const char *const str, motor_hardware::command_result result, device_response &response);

usb_device_handle open_device(usb_device_list &deviceList);

struct robot_controller
{
	robot_controller()
	{
	}

	/*
		Motion driver initialization end states
			Motion driver ready
			Motion driver error
				Recoverable
				Unrecoverable
	*/

	using hardware_command_result = motor_hardware::command_result;
	bool clear_error();

	// TODO clean up error handlings
	// Results of this should be
	bool initialize_motion(usb_device_list &deviceList);

	bool is_good();

	bool arm_motion();

	bool disarm_motion();

	bool set_motion_velocity(float linear, float rotational);

	bool keep_motion_alive();

	bool enable_direct_motor_commands();

	bool disable_direct_motor_commands();

	bool arm_motor(uint8_t motor);

	bool disarm_motor(uint8_t motor);

	bool get_motor_state(uint8_t motor, motor_state_packed &state);

	bool get_motor_control_config(uint8_t motor, motion_config_packed &config);

	bool set_motor_modulation_method(uint8_t motor, modulation_method_t method);

	bool set_motor_motion_method(uint8_t motor, motion_method_t method);

	bool set_motor_motion_target(uint8_t motor, float target);

	// Incomplete,
	bool get_motor_error(uint8_t motor);

	bool get_motor_pid_parameters(uint8_t motor, feedback_controller_enum_t identifier,
								  set_feedback_controller_parameters &parameters);

	bool set_motor_pid_parameters(uint8_t motor, feedback_controller_enum_t identifier,
								  feedback_controller_parameters parameters);

	bool start_measuring_pid_metrics(uint8_t motor, feedback_controller_enum_t identifier, float setValue,
									 float desiredAmplitude);
								
	bool stop_measuring_pid_metrics(uint8_t motor);

	bool get_pid_metrics(uint8_t motor, pid_performance_metrics_packed &metrics);

	// Incomplete
	bool get_available_motor_peripherals(uint8_t motor, uint8_t &available);

	// THis function is incorrect
	bool get_motor_peripherals_state(uint8_t motor, uint8_t state);

	bool set_motor_light_state(uint8_t motor, bool enableLowerLight, bool enableUpperLight);

	bool motor_keep_alive(uint8_t motor);

	bool get_motor_communication_timeout_config(uint8_t motor, motor_timeout_config &config);

	bool set_motor_communications_timeout_config(uint8_t motor, motor_timeout_behavior_t behavior, uint16_t periodMS);

	bool save_settings(uint8_t motor);

	bool load_settings(uint8_t motor, bool forceDefault);

	bool clear_settings(uint8_t motor);

	bool shutdown_motor(uint8_t motor);

  private:
	motor_hardware motorHardware;
};