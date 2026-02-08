#ifndef ROBOT_HARDWARE_MOTOR_ERROR_INCLUDE
#define ROBOT_HARDWARE_MOTOR_ERROR_INCLUDE

#include <stdint.h>
#include "robot_hardware/motor_command.h"

typedef enum motor_control_error_enum
{
	no_motor_control_command_error = 0,
	command_argument_size_mismatch_motor_control_api_error_enum,
	// set_motor_target_range_motor_control_api_error_enum
} motor_control_error_enum;

typedef uint8_t motor_control_error_t;

/**
 * @brief This struct reports details of a motor control api arguments size error
 *
 */
typedef struct command_argument_size_mismatch_motor_control_error
{
	//I don't know if this is used at all
	uint8_t error;
	// Command for which the error has occurred
	motor_command_identifier_t cmd;
	// Inputted argument buffer size
	uint32_t bufferSize;
} command_argument_size_mismatch_motor_control_error;

//TODO add error register

enum hall_sensor_invalid_state_enum
{
	//Indicates that all hall sensors are reading low 
	hall_sensor_invalid_state_low = -1,
	//Indicates that all hall sensors are reading high
	hall_sensor_invalid_state_high = -2
};

typedef struct invalid_hall_state_details
{
	int8_t state;
} invalid_hall_state_details;

//When adding a new error type make sure to add a corrsponding value errorSize
typedef enum hardware_error_enum
{
	no_hardware_error,
	hall_sensor_error,
	phase_shorted_to_ground_error
} hardware_error_enum;

typedef uint8_t hardware_error_enum_t;

struct hardware_error
{
	hardware_error_enum_t errorType;
	
	union hardware_error_details
	{
		invalid_hall_state_details hallState;
	} details;

};

typedef struct hardware_error hardware_error;

//Keep in sync with hardware_error_details
static const uint8_t errorSizeTable[] = 
{
	0,
	sizeof(invalid_hall_state_details),
	0
};

#endif