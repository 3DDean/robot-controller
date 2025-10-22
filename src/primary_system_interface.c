
#include "primary_system_interface.h"
// #include "common/primary_system_interface.h"
#include "buffer.h"
#include "fifo_buffer.h"
#include "hardware/powman.h"
#include "motion_driver.h"
#include "motor_driver.h"
#include "system_config.h"
#include "usb_common.h"
#include "usb_driver.h"

extern motion_driver_t *motionDriver;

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

#define HARDWARE_CONTROLLER_RESPONSE_DETAILS_MAX_SIZE (BUFFER_MAX_SIZE - sizeof(hardware_controller_response_header_t))

void report_system_response(uint8_t *buffer, uint8_t result, void *args, uint8_t size)
{
	assert(size < HARDWARE_CONTROLLER_RESPONSE_DETAILS_MAX_SIZE);
	assert(buffer);

	// Copy in case of position mismatch
	identifier_t commandId = ((command_header_t *)buffer)->identifier;

	hardware_controller_response_t *response = (hardware_controller_response_t *)buffer;
	response->header.command = commandId;
	response->header.result = result;

	memcpy(response->details, args, size);

	submit_usb_buffer(SYSTEM_RESPONSE_ENDPOINT_ADDRESS, buffer, size + sizeof(hardware_controller_response_header_t));

	return;
}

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

void process_externally_issued_command(command_result_buffer_t *buffer, uint32_t size, void *source, uint32_t)
{
	submit_usb_buffer(SYSTEM_RESPONSE_ENDPOINT_ADDRESS, (uint8_t *)buffer, size);
}

void process_externally_issued_motor_command2(command_result_buffer_t *buffer, uint32_t size, void *source)
{
	submit_usb_buffer(SYSTEM_RESPONSE_ENDPOINT_ADDRESS, (uint8_t *)buffer, size);
}

void process_internally_issued_motor_command_response(command_result_buffer_t *buffer, uint32_t size, void *source, uint32_t)
{
	deref_buffer((uint8_t *)buffer);
}

uint8_t commandNamespace;
void primary_system_interface_task()
{
	uint32_t timeout = 100;

	uint64_t time = powman_timer_get_ms();
	uint64_t timeoutTime = time + timeout;

	while (fifo_has_data(&psiCommandBuffer))
	{
		struct buffer_t currentBuffer;
		FIFO_READ(psiCommandBuffer, currentBuffer);

		buffer_iterator_t itt = BUFFER_ITERATOR_INIT(currentBuffer);

		command_header_t *header = READ_BUFFER(&itt, command_header_t);

		int result = command_failed_result_not_set;

		if (currentBuffer.size < sizeof(command_header_t))
		{
			header_missing_details_t details =
				{
					.receivedSize = currentBuffer.size,
					.requiredSize = sizeof(command_header_t),
				};

			report_system_response(currentBuffer.data, command_failed_missing_header, &details, sizeof(details));
			continue;
		}
		else
		{
			uint8_t commandTableIndex = GET_COMMAND_TABLE_INDEX(header->identifier);

			if (commandTableIndex > GET_COMMAND_TABLE_INDEX(NUMBER_OF_COMMAND_IDENTIFIERS))
			{
				invalid_command_identifier_details_t details =
					{
						header->identifier,
					};

				report_system_response(currentBuffer.data, command_failed_invalid_identifier, &details, sizeof(details));

				continue;
			}
			else
			{
				// uint32_t commandSize = command_table[][commandTableIndex].commandSize;
				// if (commandSize != currentBuffer.size)
				// {
				// 	incorrect_packet_size_details_t details =
				// 		{
				// 			.receivedSize = currentBuffer.size,
				// 			.requiredSize = commandSize,
				// 		};

				// 	report_system_response(currentBuffer.data, command_failed_incorrect_packet_size, &details, sizeof(details));
				// 	continue;
				// }
			}
		}

		// motor_command_callback_func callback = process_externally_issued_motor_command;
		void *userData = NULL;
		commandNamespace = GET_COMMAND_NAMESPACE(header->identifier);
		result = motion_driver_process_command(motionDriver, header->identifier, &itt, process_externally_issued_motor_command2, NULL);
		// switch (commandNamespace)
		// {
		// case system_control_command:
		// 	result = -1;

		// 	break;
		// case motor_driver_command:
		// 	result = -1;
		// 	break;
		// case motion_driver_command:
			
		// 	break;
		// }

		// switch (header->identifier)
		// {
		// case ARM_MOTOR_COMMAND_USB:
		// 	result = arm_motor_command(timeoutTime, callback, userData);
		// 	systemInterface.locomotionArmed = 1;
		// 	break;
		// case DISARM_MOTOR_COMMAND_USB:
		// 	result = disarm_motor_command(timeoutTime, callback, userData);
		// 	systemInterface.locomotionArmed = 0;
		// 	break;
		// case SET_MOTION_CONTROL_METHOD_COMMAND_USB: {
		// 	uint8_t *motionControl = READ_BUFFER(&itt, uint8_t);
		// 	result = set_motion_control_method_motor_command(*motionControl, timeoutTime, callback, userData);
		// }
		// break;
		// case SET_MODULATION_METHOD_MOTOR_USB: {
		// 	uint8_t *motionControl = READ_BUFFER(&itt, uint8_t);
		// 	result = set_modulation_method_motor_command(*motionControl, timeoutTime, callback, userData);
		// }
		// break;
		// case GET_MOTOR_CONTROL_CONFIG_USB: {
		// 	result = get_motor_control_config(timeoutTime, callback, userData);
		// 	break;
		// }
		// 	// Possible errors, motor's not armed, control state not set to velocity control

		// case SET_VELOCITY_COMMAND_USB: {
		// 	velocity_target_t *params = READ_BUFFER(&itt, velocity_target_t);

		// 	float linearVelocity = params->linearVelocity.x;
		// 	float rotationalVelocity = params->rotationalVelocity.z;
		// 	// Originally modified from
		// 	// https://github.com/ROBOTIS-GIT/OpenCR/blob/master/arduino/opencr_arduino/opencr/libraries/turtlebot3/src/turtlebot3/turtlebot3_motor_driver.cpp
		// 	float rotationalAdjustment = rotationalVelocity * (systemInterface.wheelSeparation / 2);

		// 	float velocities[MOTOR_COUNT] =
		// 		{
		// 			(linearVelocity - rotationalAdjustment) / systemInterface.wheelCircumference,
		// 			-(linearVelocity + rotationalAdjustment) / systemInterface.wheelCircumference};

		// 	result = set_motor_velocities(velocities, timeoutTime, callback, userData);
		// }
		// break;
		// case GET_MOTOR_ERROR_COMMAND_USB: {
		// 	uint8_t *motorID = READ_BUFFER(&itt, uint8_t);
		// 	result = command_failed_not_implemented;
		// 	// result = get_motor_error(*motorID, timeoutTime, callback, userData);
		// 	break;
		// }
		// case GET_MOTOR_PID_PARAMETERS_COMMAND_USB: {
		// 	uint8_t *motorID = READ_BUFFER(&itt, uint8_t);
		// 	feedback_controller_enum_t *parameters = READ_BUFFER(&itt, uint8_t);
		// 	result = get_motor_pid_parameters(*motorID, *parameters, timeoutTime, callback, userData);
		// 	break;
		// }

		// case SET_MOTOR_PID_PARAMETERS_COMMAND_USB: {
		// 	uint8_t *motorID = READ_BUFFER(&itt, uint8_t);
		// 	set_feedback_controller_parameters *parameters = READ_BUFFER(&itt, set_feedback_controller_parameters);
		// 	result = set_motor_pid_parameters(*motorID, *parameters, timeoutTime, callback, userData);
		// 	break;
		// }
		// case START_MEASURING_PID_METRICS_COMMAND_USB: {
		// 	uint8_t motorID = *READ_BUFFER(&itt, uint8_t);
		// 	pid_metrics_test_arguments *parameters = READ_BUFFER(&itt, pid_metrics_test_arguments);
		// 	result = start_measuring_pid_metrics(motorID, *parameters, timeoutTime, callback, userData);
		// 	break;
		// }
		// case STOP_MEASURING_PID_METRICS_COMMAND_USB: {
		// 	uint8_t *motorID = READ_BUFFER(&itt, uint8_t);
		// 	result = stop_measuring_pid_metrics(*motorID, timeoutTime, callback, userData);
		// 	break;
		// }
		// case GET_MEASURED_PID_METRICS_COMMAND_USB: {
		// 	uint8_t *motorID = READ_BUFFER(&itt, uint8_t);
		// 	result = get_measured_pid_metrics(*motorID, timeoutTime, callback, userData);
		// 	break;
		// }
		// case GET_MOTOR_HEARTBEAT_CONFIG_USB: {
		// 	result = get_motor_heartbeat_config(timeoutTime, callback, userData);
		// 	break;
		// }
		// case SET_MOTOR_HEARTBEAT_CONFIG_USB: {
		// 	motor_heartbeat_config_packed_t *parameters = READ_BUFFER(&itt, motor_heartbeat_config_packed_t);
		// 	result = set_motor_heartbeat_config(parameters, timeoutTime, callback, userData);
		// 	break;
		// }
		// case GET_MOTOR_TIMEOUT_CONFIG_USB: {
		// 	result = get_motor_timeout_config(timeoutTime, callback, userData);
		// 	break;
		// }
		// case SET_MOTOR_TIMEOUT_CONFIG_USB: {
		// 	motor_timeout_config_t *parameters = READ_BUFFER(&itt, motor_timeout_config_t);
		// 	result = set_motor_timeout_config(parameters, timeoutTime, callback, userData);
		// 	break;
		// }

		// default:
		// 	result = command_failed_unknown_command;
		// 	// Unknown command
		// 	break;
		// }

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
			// disarm_motor_command(timeoutTime, process_internally_issued_motor_command_response, NULL);
		}
	}
}
