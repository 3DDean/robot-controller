#ifndef DIFFERENTIAL_DRIVER_INCLUDE
#define DIFFERENTIAL_DRIVER_INCLUDE

#include "buffer.h"
#include "motion_driver.h"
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

	motor_identifier_t leftMotor;
	motor_identifier_t rightMotor;
};

typedef struct differential_driver_config differential_driver_config_t;

typedef struct differential_velocity_target differential_velocity_target_t;

struct differential_driver
{
	motion_driver_armed_t isArmed : 1;
	motion_driver_disram_reason_t disarmReason : 7;

	differential_velocity_target_t velocityTarget;

	float wheelSeparation;
	float wheelCircumference;

	motor_identifier_t leftMotor;
	motor_identifier_t rightMotor;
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

int differential_driver_init(void *ptr, buffer_t configBuffer);

#endif