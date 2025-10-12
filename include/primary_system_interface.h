#ifndef PRIMARY_SYSTEM_INTERFACE_INCLUDE
#define PRIMARY_SYSTEM_INTERFACE_INCLUDE

#include "buffer.h"
#include <stdint.h>
#include "robot_hardware/interface.h"

typedef struct command_table_entry
{
	uint8_t identifier;
	uint8_t commandSize;
} command_table_entry_t;

#pragma pack(1)

typedef struct single_motor_command_table_entry
{
	uint8_t identifier;
	uint8_t commandSize;
	uint8_t motor;
} single_motor_command_table_entry_t;

#pragma pack()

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
		{GET_MOTOR_STATE_COMMAND_USB, sizeof(command_header_t)},
		COMMAND_TABLE_ENTRY(SET_MOTION_CONTROL_METHOD_COMMAND_USB, uint8_t),
		COMMAND_TABLE_ENTRY(SET_MODULATION_METHOD_MOTOR_USB, uint8_t),
		{GET_MOTOR_CONTROL_CONFIG_USB, sizeof(command_header_t)},
		COMMAND_TABLE_ENTRY(SET_VELOCITY_COMMAND_USB, set_velocity_params_t),
		{GET_MOTOR_ERROR_COMMAND_USB, sizeof(command_header_t)},
		SINGLE_MOTOR_COMMAND_TABLE_ENTRY(GET_MOTOR_PID_PARAMETERS_COMMAND_USB, uint8_t),
		SINGLE_MOTOR_COMMAND_TABLE_ENTRY(SET_MOTOR_PID_PARAMETERS_COMMAND_USB, set_feedback_controller_parameters),
		{START_MEASURING_PID_METRICS_COMMAND_USB, sizeof(single_motor_command_table_entry_t)},
		{STOP_MEASURING_PID_METRICS_COMMAND_USB, sizeof(single_motor_command_table_entry_t)},
		{GET_MEASURED_PID_METRICS_COMMAND_USB, sizeof(single_motor_command_table_entry_t)},
		{GET_MOTOR_HEARTBEAT_CONFIG_USB, sizeof(command_header_t)},
		COMMAND_TABLE_ENTRY(SET_MOTOR_HEARTBEAT_CONFIG_USB, motor_heartbeat_config_packed_t),
		{GET_MOTOR_TIMEOUT_CONFIG_USB, sizeof(command_header_t)},
		COMMAND_TABLE_ENTRY(SET_MOTOR_TIMEOUT_CONFIG_USB, motor_timeout_config_t),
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