
#include "primary_system_interface.h"
// #include "common/primary_system_interface.h"
#include "buffer.h"
#include "fifo_buffer.h"
#include "hardware/powman.h"
#include "motor_driver.h"
#include "usb_common.h"
#include "usb_driver.h"
#include "system_config.h"

struct buffer_t primarySystemInterfaceCommandBacklog[4];

struct fifo_buffer psiCommandBuffer = {
	.head = 0,
	.tail = 0,
	.size = 4,
	.stride = sizeof(struct buffer_t),
	.data = (uint8_t *)primarySystemInterfaceCommandBacklog};

void primary_system_interface_submit_usb_buffer(struct buffer_t cmdBuff)
{
	FIFO_WRITE(psiCommandBuffer, cmdBuff)
}

void report_missing_header(uint8_t requiredSize, uint8_t sentSize){

};

void report_command_size_mismatch(uint8_t command, uint8_t requiredSize, uint8_t sentSize){

};

void report_invalid_command_identifier(uint8_t command)
{
}

typedef struct buffer_iterator
{
	uint8_t *itt;
	const uint8_t *end;
} buffer_iterator_t;

#define BUFFER_ITERATOR_INIT(buffer) {buffer.data, buffer.data + buffer.size};

uint8_t *buffer_iterator_read(buffer_iterator_t *iterator, uint32_t amount)
{
	uint8_t *itt = iterator->itt;
	uint8_t *next = iterator->itt + amount;

	if (next > iterator->end)
		return 0;

	iterator->itt = next;
	return itt;
}

#define READ_BUFFER(iteratorPtr, type) (type *)buffer_iterator_read(iteratorPtr, sizeof(type))

typedef struct
{
	uint8_t locomotionArmed;

	float wheelSeparation;
	float wheelCircumference;

	uint32_t psiCommunicationTimeoutTime;
	uint64_t psiCommunicationTimeout;
} primary_system_interface_t;

primary_system_interface_t systemInterface;

void init_primary_system_interface()
{
	primary_system_interface_t initialState =
		{
			.locomotionArmed = 0,

			.wheelSeparation = 0.525,
			.wheelCircumference = 0.515,

			.psiCommunicationTimeoutTime = 1000,
			.psiCommunicationTimeout = 0,
		};

	systemInterface = initialState;
}

void update_communication_timeout()
{
	uint64_t timer = powman_timer_get_ms();
	systemInterface.psiCommunicationTimeout = timer + systemInterface.psiCommunicationTimeoutTime;
}

void process_externally_issued_motor_command(uint8_t *buffer, uint32_t size, void *source)
{
	submit_usb_buffer(SYSTEM_RESPONSE_ENDPOINT_ADDRESS, buffer, size);
}

void process_internally_issued_motor_command_response(uint8_t *buffer, uint32_t size, void *source)
{
	deref_buffer(buffer);
}

void primary_system_interface_task()
{
	uint32_t timeout = 100;

	uint64_t time = powman_timer_get_ms();
	while (fifo_has_data(&psiCommandBuffer))
	{
		struct buffer_t currentBuffer;
		FIFO_READ(psiCommandBuffer, currentBuffer);

		buffer_iterator_t itt = BUFFER_ITERATOR_INIT(currentBuffer);

		command_header_t *header = READ_BUFFER(&itt, command_header_t);
		int result = 0;

		if (!header)
		{
			report_missing_header(sizeof(command_header_t), currentBuffer.size);
			result = command_failed_missing_header;
			goto buffer_deref_jmp;
		}
		else if (header->identifier > NUMBER_OF_COMMAND_IDENTIFIERS)
		{
			result = command_failed_invalid_identifier;
			report_invalid_command_identifier(header->identifier);
			goto buffer_deref_jmp;
		}
		else
		{
			uint32_t commandSize = command_table[header->identifier].commandSize;
			if (commandSize != currentBuffer.size)
			{
				result = command_failed_incorrect_parameter_size;
				report_command_size_mismatch(header->identifier, command_table[header->identifier].commandSize, currentBuffer.size);
				goto buffer_deref_jmp;
			}
		}

		motor_command_callback_func callback = process_externally_issued_motor_command;
		void *userData = NULL;

		switch (header->identifier)
		{
		case ARM_MOTOR_COMMAND_USB:
			result = arm_motor_command(time + timeout, callback, userData);
			systemInterface.locomotionArmed = 1;
			break;
		case DISARM_MOTOR_COMMAND_USB:
			result = disarm_motor_command(time + timeout, callback, userData);
			systemInterface.locomotionArmed = 0;
			break;
		case SET_MOTION_CONTROL_METHOD_COMMAND_USB: {
			uint8_t *motionControl = READ_BUFFER(&itt, uint8_t);
			result = set_motion_control_method_motor_command(*motionControl, time + timeout, callback, userData);
		}
		break;
		case SET_MODULATION_METHOD_MOTOR_USB: {
			uint8_t *motionControl = READ_BUFFER(&itt, uint8_t);
			result = set_modulation_method_motor_command(*motionControl, time + timeout, callback, userData);
		}
		break;
		case GET_MOTOR_CONTROL_CONFIG_USB: {
			result = get_motor_control_config(time + timeout, callback, userData);
			break;
		}
			// Possible errors, motor's not armed, control state not set to velocity control

		case SET_VELOCITY_COMMAND_USB: {
			set_velocity_params_t *params = READ_BUFFER(&itt, set_velocity_params_t);

			float linearVelocity = params->linearVelocity.x;
			float rotationalVelocity = params->rotationalVelocity.z;
			// Originally modified from
			// https://github.com/ROBOTIS-GIT/OpenCR/blob/master/arduino/opencr_arduino/opencr/libraries/turtlebot3/src/turtlebot3/turtlebot3_motor_driver.cpp
			float rotationalAdjustment = rotationalVelocity * (systemInterface.wheelSeparation / 2);

			float velocities[MOTOR_COUNT] =
				{
					(linearVelocity - rotationalAdjustment) / systemInterface.wheelCircumference,
					-(linearVelocity + rotationalAdjustment) / systemInterface.wheelCircumference};

			result = set_motor_velocities(velocities, time + timeout, callback, userData);
		}
		break;
		case GET_MOTOR_ERROR_COMMAND_USB: {
			uint8_t *motorID = READ_BUFFER(&itt, uint8_t);
			result = command_failed_not_implemented;
			// result = get_motor_error(*motorID, time + timeout, callback, userData);
			break;
		}
		case GET_MOTOR_PID_PARAMETERS_COMMAND_USB: {
			uint8_t *motorID = READ_BUFFER(&itt, uint8_t);
			feedback_controller_enum_t *parameters = READ_BUFFER(&itt, uint8_t);
			result = get_motor_pid_parameters(*motorID, *parameters, time + timeout, callback, userData);
			break;
		}

		case SET_MOTOR_PID_PARAMETERS_COMMAND_USB: {
			uint8_t *motorID = READ_BUFFER(&itt, uint8_t);
			set_feedback_controller_parameters *parameters = READ_BUFFER(&itt, set_feedback_controller_parameters);
			result = set_motor_pid_parameters(*motorID, *parameters, time + timeout, callback, userData);
			break;
		}
		case START_MEASURING_PID_METRICS_COMMAND_USB: {
			uint8_t *motorID = READ_BUFFER(&itt, uint8_t);
			pid_metrics_test_arguments *parameters = READ_BUFFER(&itt, pid_metrics_test_arguments);
			result = start_measuring_pid_metrics(*motorID, *parameters, time + timeout, callback, userData);
			break;
		}
		case STOP_MEASURING_PID_METRICS_COMMAND_USB: {
			uint8_t *motorID = READ_BUFFER(&itt, uint8_t);
			result = stop_measuring_pid_metrics(*motorID, time + timeout, callback, userData);
			break;
		}
		case GET_MEASURED_PID_METRICS_COMMAND_USB: {
			uint8_t *motorID = READ_BUFFER(&itt, uint8_t);
			result = get_measured_pid_metrics(*motorID, time + timeout, callback, userData);
			break;
		}

		default:
			// Unknown command
			break;
		}

	buffer_deref_jmp:
		if (result == command_ok)
		{
			// Deref buffer because we need to wait for the response from the motors
			deref_buffer(currentBuffer.data);
		}
		else
		{
			currentBuffer.data[1] = result;
			submit_usb_buffer(SYSTEM_RESPONSE_ENDPOINT_ADDRESS, currentBuffer.data, 2);
		}
	}

	if (systemInterface.psiCommunicationTimeout < time)
	{
		if (systemInterface.locomotionArmed)
		{
			systemInterface.locomotionArmed = 0;
			disarm_motor_command(time + timeout, process_internally_issued_motor_command_response, NULL);
		}
	}
}
