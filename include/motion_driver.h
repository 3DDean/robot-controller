#ifndef MOTION_DRIVER_INCLUDE
#define MOTION_DRIVER_INCLUDE

#include "buffer.h"
#include "command.h"
#include "motor_driver.h"
#include "robot_hardware/motion_interface.h"
#include <stddef.h>
#include <stdint.h>

typedef uint8_t motion_driver_parameter_t;

// TODO move into robot_hardware/interface.h
struct set_orientation_parameters_packed
{
	vec3f_t linearPosition;
	vec3f_t rotationalPosition;
};

struct motion_driver_capabilities
{
	uint8_t hasOrientationControl;
	uint8_t hasVelocityControl;
};

typedef struct motion_driver_capabilities motion_driver_capabilities_t;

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
	motion_driver_state_t* (*get_state)(void *);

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

/**
 * @brief Initialize a motion driver
 * 
 * @param driver Target motion driver
 * @param args Arguments for initialization
 * @param argSize Size of arguments 
 * @return int Result
 */
int motion_driver_init(motion_driver_t *driver, uint8_t *args, uint32_t argSize);

/**
 * @brief Deinitilize a motion driver
 * 
 * @param driver Target motion driver
 * @return int 
 */
int motion_driver_deinit(motion_driver_t *driver);

/**
 * @brief Have the motion driver start controlling motion.
 * 
 * @param driver Target motion driver
 * @param callbackData Callback for when commands have finished
 * @return int Reports if process was started or if there was an issue
 */
int motion_driver_arm(motion_driver_t *driver, command_callback_data_t *callbackData);

/**
 * @brief Stop the motion driver from controlling motion
 * 
 * @param driver Target
 * @param reason Reason for disarm
 * @param callbackData Callback for command results
 * @return int Reports if process was started or if there was an issue
 */
int motion_driver_disarm(motion_driver_t *driver, motion_driver_disarm_reason_t reason, command_callback_data_t *callbackData);

/**
 * @brief Get the velocity target for the motion driver, if applicable
 * 
 * @param driver Target motion driver
 * @return velocity_target_t 
 */
velocity_target_t motion_driver_get_velocity(motion_driver_t *driver);

/**
 * @brief Set velocity target for the motion driver, if applicable
 * 
 * @param driver Target motion driver
 * @param parameters Target velocity
 * @param callbackData Callback for command results
 * @return int Reports if process was started or if there was an issue
 */
int motion_driver_set_velocity(motion_driver_t *driver, velocity_target_t parameters, command_callback_data_t *callbackData);

/**
 * @brief Get orientation target for the motion driver
 * 
 * @param driver Target motion driver
 * @return orientation_target_t 
 */
orientation_target_t motion_driver_get_orientation(motion_driver_t *driver);

/**
 * @brief Set orientation target for the motion driver
 * 
 * @param driver Target motion driver
 * @param parameters New orientation target
 * @param callbackData Callback for command results
 * @return int Reports if process was started or if there was an issue
 */
int motion_driver_set_orientation(motion_driver_t *driver, orientation_target_t parameters, command_callback_data_t *callbackData);

/**
 * @brief Get a parameter of a motion driver
 * 
 * @param driver Target motion driver
 * @param identifier Identifier for the parameter, this is driver dependant
 * @return buffer_t A buffer holding the parameters value
 */
buffer_t motion_driver_get_parameter(motion_driver_t *driver, motion_driver_parameter_t identifier);

/**
 * @brief Set a parameter 
 * 
 * @param driver Target motion driver
 * @param identifier Identifier for the parameter, this is driver dependant
 * @param paremeter Buffer holding new parameter value
 * @return int Reports if process was started or if there was an issue
 */
int motion_driver_set_parameter(motion_driver_t *driver, motion_driver_parameter_t identifier, buffer_iterator_t *paremeter);

/**
 * @brief Get the capabilities of a motion driver
 * 
 * @param driver Target motion driver
 * @param capabilities Pointer to capabilities
 * @return int Reports if process was started or if there was an issue
 */
int motion_driver_get_capabilities(motion_driver_t *driver, motion_driver_capabilities_t *capabilities);

/**
 * @brief Run the routine for initializing the motors
 * 
 * @param driver Target motion driver
 * @param force Indicate whether initialization should be forced even if it is already initialized
 * @return int Reports if process was started or if there was an issue
 */
int motion_driver_start_motor_initialization(motion_driver_t *driver, uint8_t force);

/**
 * @brief Get the state of the motion driver
 * 
 * @param driver Target motion driver
 * @return const motion_driver_state_t* 
 */
const motion_driver_state_t* motion_driver_get_state(motion_driver_t *driver);

/**
 * @brief Get the current error of the motion driver, if it has any
 * 
 * @param driver Target motion driver
 * @param error Destination buffer
 * @param maxErrorSize Buffer size
 * @return uint32_t Size of error written to buffer
 */
uint32_t motion_driver_get_error(motion_driver_t *driver, command_result_buffer_t *error, uint32_t maxErrorSize);

/**
 * @brief Clears the current error in the motion driver
 * 
 * @param driver Target motion driver
 * @return int Reports if process was started or if there was an issue
 */
int motion_driver_clear_error(motion_driver_t *driver);

/**
 * @brief Set the motion drivers command timeout config
 * 
 * @param driver Target motion driver
 * @param config New timeout config
 */
void motion_driver_set_command_timeout_config(motion_driver_t * driver, command_timeout_config_t * config);

/**
 * @brief  Get the motion drivers command timeout config
 * 
 * @param driver Target motion driver
 * @return command_timeout_config_t* Current command timeout config
 */
const command_timeout_config_t *motion_driver_get_command_timeout_config(motion_driver_t * driver);

/**
 * @brief Set the motion drivers motor heartbeat config
 * 
 * @param driver Target motion driver
 * @param config New config
 */
void motion_driver_set_motor_heartbeat_config(motion_driver_t *driver, motor_heartbeat_config_packed_t *config);

/**
 * @brief Get the motion drivers motor heartbeat config
 * 
 * @param driver Target motion driver
 * @return motor_heartbeat_config_packed_t 
 */
motor_heartbeat_config_packed_t motion_driver_get_motor_heartbeat_config(motion_driver_t *driver);

/**
 * @brief Get an individual motor for a motion driver
 * 
 * @param driver Target motion driver
 * @param identifier Motor identifier to get
 * @return motor_driver_t* Pointer to motor
 */
motor_driver_t *motion_driver_get_motor(motion_driver_t *driver, uint8_t identifier);

/**
 * @brief Run motion driver task
 * 
 * @param driver Target motion driver
 * @return int Reports if process was started or if there was an issue
 */
int motion_driver_run_task(motion_driver_t *driver);

/**
 * @brief Run a command for a motion driver
 * 
 * @param driver Target motion driver
 * @param identifier Command to run
 * @param args Arguments of command
 * @return int Reports if process was started or if there was an issue
 */
int motion_driver_process_command(motion_driver_t *driver, identifier_t identifier, buffer_iterator_t *args, command_finished_callback, void *);

#endif