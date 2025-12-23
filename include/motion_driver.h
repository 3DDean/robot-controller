#ifndef MOTION_DRIVER_INCLUDE
#define MOTION_DRIVER_INCLUDE

#include "buffer.h"
#include "command.h"
#include "motor_driver.h"
#include "robot_hardware/interface.h"
#include <stddef.h>
#include <stdint.h>

typedef uint8_t motion_driver_parameter_t;
typedef uint8_t motion_driver_disarm_reason_t;

enum motion_diver_armed_enum
{
	armed_motion_driver,
	disarmed_motion_driver,
};

typedef uint8_t motion_driver_armed_t;

enum motion_driver_disarm_reason_enum
{
	motion_driver_not_disarmed = 0,
	command_issued_motion_driver_disarm,

	motor_error_motion_driver_disarm_,
	communication_timeout_motion_driver_disarm,
	configuration_change_motion_driver_disarmed,
	low_voltage_motion_driver_disarm,
	heartbeat_failure_motion_driver_disarm,

	command_error_motor_disarm,
	motor_disarm_command_failed_motion_disarm,
	motor_communication_initialization_motion_disarm,
};

typedef uint8_t motion_driver_disarm_reason_t;

// TODO move into robot_hardware/interface.h
struct set_orientation_parameters_packed
{
	vec3f_t linearPosition;
	vec3f_t rotationalPosition;
};

typedef struct set_orientation_parameters_packed orientation_target_t;

struct motion_driver_capabilities
{
	uint8_t hasOrientationControl;
	uint8_t hasVelocityControl;
};

typedef struct motion_driver_capabilities motion_driver_capabilities_t;

typedef uint8_t motion_driver_state_enum_t;

struct motion_driver
{
	int (*init)(void *, uint8_t *args, uint32_t argSize);
	int (*deinit)(void *);

	int (*arm)(void *, command_callback_data_t *);
	int (*disarm)(void *, motion_driver_disarm_reason_t, command_callback_data_t *);

	velocity_target_t (*get_velocity_target)(void *);
	int (*set_velocity_target)(void *, velocity_target_t, command_callback_data_t *);

	orientation_target_t (*get_orientation_target)(void *);
	int (*set_orientation_target)(void *, orientation_target_t, command_callback_data_t *);

	buffer_t (*get_parameter)(void *, motion_driver_parameter_t param);
	int (*set_parameter)(void *, motion_driver_parameter_t param, buffer_iterator_t *parameter);

	motion_driver_capabilities_t (*get_capabilities)();

	uint32_t (*get_error)(void *, command_result_buffer_t *error, uint32_t maxErrorSize);
	int (*clear_error)(void *);
	int (*start_motor_initialization)(void *, uint8_t doForce);

	// TODO figure out how to notify host system that motor is ready and armed
	motion_driver_state_enum_t (*get_state)(void *);

	command_timeout_config_t *(*get_command_timeout_config)(void *);
	motor_heartbeat_config_t *(*get_motor_heartbeat_config)(void *);
	motor_driver_t *(*get_motor)(void *driver, identifier_t identifier);

	int (*run_task)(void *);

	void *driverPrivate;
};

typedef struct motion_driver motion_driver_t;

enum motion_command
{
	arm_motion_controller,
	disarm_motion_controller,

	set_motion_controller_velocity_target,
	get_motion_controller_velocity_target,

	set_motion_controller_orientation_target,
	get_motion_controller_orientation_target,

	set_motion_controller_parameter,
	get_motion_controller_parameter,
};

int motion_driver_init(motion_driver_t *driver, uint8_t *args, uint32_t argSize);
int motion_driver_deinit(motion_driver_t *driver);

int motion_driver_arm(motion_driver_t *driver, command_callback_data_t *callbackData);
int motion_driver_disarm(motion_driver_t *driver, motion_driver_disarm_reason_t reason, command_callback_data_t *callbackData);

velocity_target_t motion_driver_get_velocity(motion_driver_t *driver);
int motion_driver_set_velocity(motion_driver_t *driver, velocity_target_t parameters, command_callback_data_t *callbackData);

orientation_target_t motion_driver_get_orientation(motion_driver_t *driver);
int motion_driver_set_orientation(motion_driver_t *driver, orientation_target_t parameters, command_callback_data_t *callbackData);

buffer_t motion_driver_get_parameter(motion_driver_t *driver, motion_driver_parameter_t identifier);
int motion_driver_set_parameter(motion_driver_t *driver, motion_driver_parameter_t identifier, buffer_iterator_t *paremeter);

int motion_driver_get_capabilities(motion_driver_t *driver, motion_driver_capabilities_t *capabilities);

int motion_driver_start_motor_initialization(motion_driver_t *driver, uint8_t force);
motion_driver_state_enum_t motion_driver_get_state(motion_driver_t *driver);
uint32_t motion_driver_get_error(motion_driver_t *driver, command_result_buffer_t *error, uint32_t maxErrorSize);
int motion_driver_clear_error(motion_driver_t *driver);

void motion_driver_set_command_timeout_config(motion_driver_t *, command_timeout_config_t *);
command_timeout_config_t *motion_driver_get_command_timeout_config(motion_driver_t *);

void motion_driver_set_motor_heartbeat_config(motion_driver_t *driver, motor_heartbeat_config_packed_t *config);
motor_heartbeat_config_packed_t motion_driver_get_motor_heartbeat_config(motion_driver_t *driver);

motor_driver_t *motion_driver_get_motor(motion_driver_t *driver, uint8_t identifier);

int motion_driver_run_task(motion_driver_t *driver);

int motion_driver_process_command(motion_driver_t *driver, identifier_t identifier, buffer_iterator_t *args, command_finished_callback, void *);

int motion_driver_motor_command_passthrough(motion_driver_t *driver, buffer_iterator_t *args, command_finished_callback, void *);
#endif