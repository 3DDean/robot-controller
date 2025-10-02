#ifndef PRIMARY_SYSTEM_INTERFACE_INCLUDE
#define PRIMARY_SYSTEM_INTERFACE_INCLUDE

#include "buffer.h"
#include <stdint.h>
#include "motor_driver.h"

typedef uint32_t timestamp_ms_t;
typedef uint32_t identifier_t;

typedef enum command_identifier_enum
{
	ARM_MOTOR_COMMAND_USB = 0,
	DISARM_MOTOR_COMMAND_USB,
	SET_MOTION_CONTROL_METHOD_COMMAND_USB,
	SET_MODULATION_METHOD_MOTOR_USB,
	GET_MOTOR_CONTROL_CONFIG_USB,
	// Possible errors, motor's not armed, control state not set to velocity control
	SET_VELOCITY_COMMAND_USB,
	GET_MOTOR_ERROR_COMMAND_USB,
	GET_MOTOR_PID_PARAMETERS_COMMAND_USB,
	SET_MOTOR_PID_PARAMETERS_COMMAND_USB,
	START_MEASURING_PID_METRICS_COMMAND_USB,
	STOP_MEASURING_PID_METRICS_COMMAND_USB,
	GET_MEASURED_PID_METRICS_COMMAND_USB,

	NUMBER_OF_COMMAND_IDENTIFIERS
} command_identifier_t;

typedef struct command_header
{
	uint32_t identifier;
	uint32_t timestamp;
} command_header_t;

typedef struct vec3f
{
	float x;
	float y;
	float z;
} vec3f_t;

typedef struct set_velocity_params
{
	vec3f_t linearVelocity;
	vec3f_t rotationalVelocity;
} set_velocity_params_t;

typedef struct command_table_entry
{
	uint8_t identifier;
	uint8_t commandSize;
} command_table_entry_t;

typedef struct single_motor_command_table_entry
{
	uint8_t identifier;
	uint8_t commandSize;
	uint8_t motor;
} single_motor_command_table_entry_t;

#define COMMAND_TABLE_ENTRY(identifier, type)   \
	{                                           \
		identifier,                             \
		sizeof(command_header_t) + sizeof(type) \
	}

#define SINGLE_MOTOR_COMMAND_TABLE_ENTRY(identifier, type)        \
	{                                                             \
		identifier,                                               \
		sizeof(single_motor_command_table_entry_t) + sizeof(type) \
	}

// Parameters table
static command_table_entry_t command_table[] =
	{
		{ARM_MOTOR_COMMAND_USB, sizeof(command_header_t)},
		{DISARM_MOTOR_COMMAND_USB, sizeof(command_header_t)},
		{GET_MOTOR_CONTROL_CONFIG_USB, sizeof(command_header_t)},
		COMMAND_TABLE_ENTRY(SET_MOTION_CONTROL_METHOD_COMMAND_USB, uint8_t),
		COMMAND_TABLE_ENTRY(SET_MODULATION_METHOD_MOTOR_USB, uint8_t),
		COMMAND_TABLE_ENTRY(SET_VELOCITY_COMMAND_USB, set_velocity_params_t),
		{GET_MOTOR_ERROR_COMMAND_USB, sizeof(command_header_t)},
		SINGLE_MOTOR_COMMAND_TABLE_ENTRY(GET_MOTOR_PID_PARAMETERS_COMMAND_USB, uint8_t),
		SINGLE_MOTOR_COMMAND_TABLE_ENTRY(SET_MOTOR_PID_PARAMETERS_COMMAND_USB, set_feedback_controller_parameters),
		{START_MEASURING_PID_METRICS_COMMAND_USB, sizeof(single_motor_command_table_entry_t)},
		{STOP_MEASURING_PID_METRICS_COMMAND_USB, sizeof(single_motor_command_table_entry_t)},
		{GET_MEASURED_PID_METRICS_COMMAND_USB, sizeof(single_motor_command_table_entry_t)},
};

void primary_system_interface_submit_usb_buffer(struct buffer_t);

/**
 * @brief Process system interface buffers
 * 
 */
void primary_system_interface_task();

void init_primary_system_interface();

void update_communication_timeout();
#endif