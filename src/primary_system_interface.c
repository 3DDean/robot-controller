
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

extern motion_driver_t *motionDriver;
uint8_t commandNamespace;
int motorPassThroughEnabled;
command_result_buffer_t *primarySystemResponseBuffer;

int allocate_primary_system_callback_buffer()
{
	if(!primarySystemResponseBuffer)
	{
		primarySystemResponseBuffer = (command_result_buffer_t *)get_available_buffer();
		if (!primarySystemResponseBuffer)
			return command_failed_to_reserve_result_buffer;
	}
	return command_ok;
}

void submit_primary_system_buffer(uint8_t command, uint8_t state)
{
	primarySystemResponseBuffer->command = command;
	primarySystemResponseBuffer->state = state;
	primarySystemResponseBuffer->argSize = 0;
	process_externally_issued_motor_command2(primarySystemResponseBuffer, 3, NULL);
	primarySystemResponseBuffer = NULL;
}

void primary_system_interface_task()
{
	uint32_t timeout = 100;

	uint64_t time = powman_timer_get_ms();
	uint64_t timeoutTime = time + timeout;

	while (fifo_has_data(&psiCommandBuffer))
	{
		allocate_primary_system_callback_buffer();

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

		switch (header->identifier)
		{
		case ENABLE_MOTOR_COMMAND_PASSTHROUGH:
			motorPassThroughEnabled = 1;
			motion_driver_disarm(motionDriver, communication_timeout_motion_driver_disarm, NULL);
			submit_primary_system_buffer(ENABLE_MOTOR_COMMAND_PASSTHROUGH, command_ok);
			break;
		case DISABLE_MOTOR_COMMAND_PASSTHROUGH:
			motorPassThroughEnabled = 0;
			submit_primary_system_buffer(DISABLE_MOTOR_COMMAND_PASSTHROUGH, command_ok);
			break;
		case MOTOR_PASSTHROUGH_COMMAND:
			if (motorPassThroughEnabled == 1)
			{
				result = motion_driver_motor_command_passthrough(motionDriver, &itt, process_externally_issued_motor_command2, NULL);
			}
			else
			{
				result = command_failed_incorrect_passthrough_mode;
				submit_primary_system_buffer(MOTOR_PASSTHROUGH_COMMAND, result);
			}
			break;
		default:
			if (motorPassThroughEnabled == 0)
			{
				result = motion_driver_process_command(motionDriver, header->identifier, &itt, process_externally_issued_motor_command2, NULL);
			}
			else
			{
				result = command_failed_incorrect_passthrough_mode;
				submit_primary_system_buffer(header->identifier, result);
			}
			break;
		}

		if (result == command_ok)
		{
			systemInterface.locomotionArmed = 1;
		}

		deref_buffer(currentBuffer.data);
	}

	if (systemInterface.psiCommunicationTimeout < time)
	{
		if (systemInterface.locomotionArmed)
		{
			systemInterface.locomotionArmed = 0;

			motion_driver_disarm(motionDriver, communication_timeout_motion_driver_disarm, NULL);
			// disarm_motor_command(timeoutTime, process_internally_issued_motor_command_response, NULL);
		}
	}
}
