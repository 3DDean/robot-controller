#ifndef DIFFERENTIAL_DRIVER_INCLUDE
#define DIFFERENTIAL_DRIVER_INCLUDE

#include "buffer.h"
#include "motion_driver.h"
#include "motor_driver.h"
#include "motor_group.h"
#include "robot_hardware/interface.h"
#include <stdint.h>

// Motor only supports 2 motors do not change
#define DIFFERENTIAL_MOTOR_COUNT 2

struct differential_velocity_target
{
	float linear;
	float rotational;
};

struct differential_driver_config
{
	float wheelSeparation;
	float wheelCircumference;
};

typedef struct differential_driver_config differential_driver_config_t;

typedef struct differential_velocity_target differential_velocity_target_t;

enum motor_initialization_stage
{
	disarming_motor_motor_initialization_stage,
	zeroing_velocity_motor_initialization_stage,
	setting_motion_control_mode_initialization_stage
};

typedef enum motor_initialization_stage motor_initialization_stage_t;

struct differential_driver
{
	motion_driver_armed_t isArmed : 1;
	motion_driver_disarm_reason_t disarmReason : 7;

	differential_velocity_target_t velocityTarget;

	float wheelSeparation;
	float wheelCircumference;

	motor_group_t motorGroup;
	motor_driver_t motors[2];

	uint8_t motorGroupCmdBuffer[MOTOR_GROUP_COMMAND_SIZE(2) * MOTOR_GROUP_COMMAND_FIFO_SIZE];

	motion_driver_state_enum_t state;
	uint8_t errorSize;
	command_result_buffer_t *motorInitializationError;
};

typedef struct differential_driver differential_driver_t;

enum differential_motion_driver_parameters
{
	wheel_separation_differential_driver_config_parameter,
	wheel_circumference_differential_driver_config_parameter,
};
typedef enum differential_motion_driver_parameters differential_motion_driver_parameters_t;

// motion_driver_t* differential_driver_init(differential_driver_t*, buffer_t config);

void differential_driver_task(void *);

motion_driver_t *get_differential_driver();

#endif