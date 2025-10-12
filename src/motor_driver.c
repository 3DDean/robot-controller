/*
Motor state tracks
	Motion control method
	Modulation Method

*/

#include "motor_driver.h"
#include "buffer.h"
#include "common/fixed_point.h"
#include "common/tusb_common.h"
#include "crc_checksum.h"
#include "dma.h"
#include "fifo_buffer.h"
#include "hardware/dma.h"
#include "hardware/powman.h"
#include "hardware/ticks.h"
#include "hardware/timer.h"
#include "motor_packet.h"
#include "primary_system_interface.h"
#include "system_config.h"
#include "uart.h"
#include "usb_common.h"
#include "usb_driver.h"
#include <assert.h>
#include <hardware/structs/interp.h>
#include <pico/types.h>
#include <stdint.h>
#include <string.h>

#define MOTOR_HEADER_SIZE		2
#define MAX_MOTOR_RESPONSE_SIZE (MOTOR_RECEIVING_BUFFER_SIZE - MOTOR_HEADER_SIZE)

#define MULTI_MOTOR_BUFFER_SIZE MAX_OUTSTANDING_MULTI_MOTOR_COMMAND_COUNT

#define MULTI_MOTOR_BUFFER_MASK (MULTI_MOTOR_BUFFER_SIZE - 1)

// Motor Firmware commands
#define MOTOR_COMMAND_GROUP_OFFSET 5

#define MOTOR_SYSTEM_COMMAND_GROUP		  (0 << MOTOR_COMMAND_GROUP_OFFSET)
#define MOTOR_COMMUNICATION_COMMAND_GROUP (1 << MOTOR_COMMAND_GROUP_OFFSET)
#define MOTOR_MOTOR_COMMAND_GROUP		  (2 << MOTOR_COMMAND_GROUP_OFFSET)
#define MOTOR_PERIPHERAL_COMMAND_GROUP	  (3 << MOTOR_COMMAND_GROUP_OFFSET)

#define ARM_MOTOR_COMMAND					   (MOTOR_MOTOR_COMMAND_GROUP | 0)
#define DISARM_MOTOR_COMMAND				   (MOTOR_MOTOR_COMMAND_GROUP | 1)
#define GET_MOTOR_STATE_COMMAND				   (MOTOR_MOTOR_COMMAND_GROUP | 2)
#define GET_MOTOR_CONTROL_CONFIG_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 3)
#define SET_MODULATION_METHOD_MOTOR_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 4)
#define SET_MOTION_METHOD_MOTOR_COMMAND		   (MOTOR_MOTOR_COMMAND_GROUP | 5)
#define SET_MOTOR_MOTION_TARGET_COMMAND		   (MOTOR_MOTOR_COMMAND_GROUP | 6)
#define GET_MOTOR_ERROR_COMMAND				   (MOTOR_MOTOR_COMMAND_GROUP | 7)
#define GET_MOTOR_PID_PARAMETERS_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 8)
#define SET_MOTOR_PID_PARAMETERS_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 9)
#define START_MEASURING_PID_METRICS_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 10)
#define STOP_MEASURING_PID_METRICS_COMMAND	   (MOTOR_MOTOR_COMMAND_GROUP | 11)
#define GET_MOTOR_MEASURED_PID_METRICS_COMMAND (MOTOR_MOTOR_COMMAND_GROUP | 12)

#define MOTOR_KEEPALIVE_COMMAND	 (MOTOR_COMMUNICATION_COMMAND_GROUP | 0)
#define GET_MOTOR_TIMEOUT_CONFIG (MOTOR_COMMUNICATION_COMMAND_GROUP | 1)
#define SET_MOTOR_TIMEOUT_CONFIG (MOTOR_COMMUNICATION_COMMAND_GROUP | 2)

#define MOTOR_ARM_STATE_MASK 0x1

/**
 * @brief Internal enum for tracking response state
 *
 */
typedef enum response_state
{
	waiting_for_response_keyword,
	waiting_for_response_size,
	waiting_for_response_data,
	response_received,
} response_state_t;

/**
 * @brief Type corrected
 *
 */
typedef struct motor_state
{
	uint8_t isArmed : 1;
	uint8_t disarmReason : 7;

	float current;
	float voltage;
	int32_t odometry;
} motor_state;

typedef struct motor_driver motor_driver_t;

typedef struct multi_motor_command multi_motor_command_t;

struct single_motor_command_arguments
{
	motor_command_callback_func callback;
	void *userData;
};

typedef struct single_motor_command_arguments single_motor_command_details_t;

struct multi_motor_command_args
{
	uint8_t responseIndex;
	multi_motor_command_t *commandStructure;
};

typedef struct multi_motor_command_args multi_motor_command_details_t;

enum motor_command_type
{
	single_motor_command,
	multi_motor_command,
};

typedef uint8_t motor_command_type_t;

typedef union motor_arguments motor_arguments_t;

union motor_command_details_union {
	single_motor_command_details_t singleMotor;
	multi_motor_command_details_t multiMotor;
};

typedef union motor_command_details_union motor_command_details_union_t;

/**
 * @brief Structure for tracking a motors command execution state
 *
 */
struct motor_command
{
	uint64_t timeout;
	uint8_t *buffer;
	uint8_t commandType;
	motor_command_details_union_t details;
};

typedef struct motor_command motor_command_t;

struct motor_heartbeat_config
{
	// How many times to try before giving up
	uint8_t retries;
	// How often to send a heartbeat command
	uint16_t periodMS;
	// How long to wait before marking declaring a timeout
	uint16_t timeoutMS;
};

typedef struct motor_heartbeat_config motor_heartbeat_config_t;

typedef struct motor_driver
{
	struct uart_instance *uartInstance;

	int transmissionDmaChannel;
	int receivingDmaChannel;

	// velocity_packet_t velocity;
	struct fifo_buffer commandQueue;

	uint8_t maxRetryCount;
	uint8_t sendAttempts;
	uint64_t timeoutTime;
	motor_command_t activeCommand;
	motor_command_t nextCommand;

	// Number of failed heartbeats in a row
	uint32_t failedHeartbeats;
	uint64_t nextHeartbeatTime;

	motor_state motorState;

	response_state_t responseState;

	uint8_t *responseHead;
	uint8_t responseBuffer[64];
	// uint8_t *responseBuffer;
	// uint8_t packetSize;
	uint8_t readRemaining;
	uint8_t lastIndex;
	uint8_t *receivingBuffer;

	// Torque = 0, Angle = 1, Velocity = 2
	uint8_t motionMethod;
	// This doesn't matter too much, but if I properly implement foc control in the firmware, then it might be usefull
	uint8_t modulationMethod;
	// uint8_t receivingBuffer[94];

	uint8_t lastSyncword;

	float setPoint;
} motor_driver_t;

struct multi_motor_command
{
	uint8_t completionMask;
	uint8_t responses;
	uint8_t *buffer;
	motor_command_callback_func callback;
	void *userData;
};

typedef struct multi_motor_command multi_motor_command_t;

struct multi_motor_command_tracker
{
	uint8_t index;
	multi_motor_command_t commands[MULTI_MOTOR_BUFFER_SIZE];
} multi_motor_command_tracker;

typedef struct multi_motor_command_tracker multi_motor_command_tracker_t;

#pragma pack(1)

typedef struct motion_config_packed motion_config_packet_t;

union motor_response_structures {
	motion_config_packed_t motionConfig;

	set_feedback_controller_parameters getMotorPid;

	pid_performance_metrics_packed getPidPreformanceMetrics;
	motor_state_packed motorState;
	motor_timeout_config_t motorTimeoutConfig;
};

typedef union motor_response_structures motor_response_structures_t;

#pragma pack()

uint8_t motorReceivingBuffer[MOTOR_COUNT][MOTOR_RECEIVING_BUFFER_SIZE] __attribute__((aligned(MOTOR_RECEIVING_BUFFER_SIZE)));

motor_heartbeat_config_t motorHeartbeat;

struct motor_driver motorDrivers[MOTOR_COUNT];

uint32_t loopCount;
uint32_t packetErrorCOunt = 0;

multi_motor_command_tracker_t multiMotorCommandTracker;

uint8_t multi_motor_command_max_data = 8;

uint8_t convert_to_motor_usb_command(uint8_t motorNativeCommand)
{
	switch (motorNativeCommand)
	{

	case ARM_MOTOR_COMMAND:
		return ARM_MOTOR_COMMAND_USB;

	case DISARM_MOTOR_COMMAND:
		return DISARM_MOTOR_COMMAND_USB;

	case GET_MOTOR_STATE_COMMAND:
		return GET_MOTOR_STATE_COMMAND_USB;

	case GET_MOTOR_CONTROL_CONFIG_COMMAND:
		return GET_MOTOR_CONTROL_CONFIG_USB;

	case SET_MODULATION_METHOD_MOTOR_COMMAND:
		return SET_MODULATION_METHOD_MOTOR_USB;

	case SET_MOTION_METHOD_MOTOR_COMMAND:
		return SET_MOTION_CONTROL_METHOD_COMMAND_USB;

	case GET_MOTOR_PID_PARAMETERS_COMMAND:
		return GET_MOTOR_PID_PARAMETERS_COMMAND_USB;

	case SET_MOTOR_PID_PARAMETERS_COMMAND:
		return SET_MOTOR_PID_PARAMETERS_COMMAND_USB;

	case START_MEASURING_PID_METRICS_COMMAND:
		return START_MEASURING_PID_METRICS_COMMAND_USB;

	case STOP_MEASURING_PID_METRICS_COMMAND:
		return STOP_MEASURING_PID_METRICS_COMMAND_USB;

	case GET_MOTOR_MEASURED_PID_METRICS_COMMAND:
		return GET_MEASURED_PID_METRICS_COMMAND_USB;
	}
}

// Assumes buffer is good
void write_packet(uint8_t *buffer, uint8_t commandID, void *data, uint8_t size)
{
	motor_packet_header_t header =
		{
			.syncword = MOTOR_PACKET_SYNCWORD,
			.size = 1 + size,
			.commandId = commandID,
		};

	uint8_t *itr = buffer;

	*((motor_packet_header_t *)itr) = header;
	itr += sizeof(motor_packet_header_t);

	if (size)
	{
		memcpy(itr, data, size);
		itr += size;
	}

	uint32_t checksum = compute_crc_checksum(buffer, sizeof(motor_packet_header_t) + size);
	*((uint16_t *)itr) = checksum;
}

void copy_packet(uint8_t *src, uint8_t *dst)
{
	uint8_t size = get_motor_packet_total_size(src);
	memcpy(dst, src, size);
}

single_motor_command_details_t set_single_motor_command_details(motor_command_callback_func callback, void *userData)
{
	single_motor_command_details_t details =
		{
			.callback = callback,
			.userData = userData,
		};

	return details;
}

// motor_command_t functions
inline void set_motor_command_common(motor_command_t *command, uint8_t *buffer, uint64_t timeout)
{
	command->buffer = buffer;
	command->timeout = timeout;
}

void set_single_motor_command(motor_command_t *command, uint8_t *buffer, uint64_t timeout, single_motor_command_details_t details)
{
	set_motor_command_common(command, buffer, timeout);
	command->commandType = single_motor_command;
	command->details.singleMotor = details;
}

void set_multi_motor_command(motor_command_t *command, uint8_t *buffer, uint64_t timeout, multi_motor_command_details_t details)
{
	set_motor_command_common(command, buffer, timeout);
	command->commandType = multi_motor_command;
	command->details.multiMotor = details;
}

uint8_t *motor_zero_out_command(motor_command_t *command)
{
	uint8_t *buffer = command->buffer;
	command->buffer = 0;
	command->timeout = 0;

	return buffer;
}

void configure_multi_motor_command_block(multi_motor_command_t *multiMotorCommand, uint8_t *buffer, motor_command_callback_func callback, void *userData)
{
	memset(buffer, 0, 64);
	multiMotorCommand->buffer = buffer;
	multiMotorCommand->callback = callback;
	multiMotorCommand->userData = userData;
}

void init_multi_motor_command_tracker()
{
	multiMotorCommandTracker.index = 0;

	for (int i = 0; i < MULTI_MOTOR_BUFFER_SIZE; i++)
	{
		multi_motor_command_t *command = &multiMotorCommandTracker.commands[i];

		command->completionMask = 0x3;
		command->responses = 0;
		command->buffer = 0;
	}
}

/**
 * @brief Get the a free multi motor command
 *
 * @return multi_motor_command_t*
 */
multi_motor_command_t *get_multi_motor_command()
{
	uint8_t index = multiMotorCommandTracker.index & MULTI_MOTOR_BUFFER_MASK;

	multi_motor_command_t *command = &multiMotorCommandTracker.commands[index];
	if (command->responses)
		return 0;

	return command;
}

void claim_multi_motor_command()
{
	multiMotorCommandTracker.index += 1;
}

uint8_t get_next_multi_motor_buffer_index()
{
	return multiMotorCommandTracker.index++;
}

void init_motor_dma_transmission_channel(motor_driver_t *driver)
{
	uart_hw_t *uartHardware = uart_get_hardware(driver->uartInstance);

	dma_channel_config_helper_t dmaConfig =
		{
			.transferSize = DMA_SIZE_8,
			.readAddressTransformation = dma_address_increment,
			.writeAddressTransformation = dma_address_fixed,
			.ringSize = 0,
			.ringTarget = DMA_RING_READ,
			.chainToTarget = driver->transmissionDmaChannel,
			.treqSelect = uart_get_data_transfer_request_number(driver->uartInstance, UART_DREQ_TRANSFER),
			.byteSwap = false,
			.sniffEnable = false,
			.enabled = true,
		};

	dma_channel_config transferRegisterConfig = dma_get_register_config(&dmaConfig);

	channel_config_set_read_increment(&transferRegisterConfig, true);

	dma_channel_configure(driver->transmissionDmaChannel,
						  &transferRegisterConfig,
						  &uartHardware->dr,
						  NULL,
						  0,
						  false);
}

void init_motor_dma_reception_channel(motor_driver_t *driver, uint8_t index)
{
	uart_hw_t *uartHardware = uart_get_hardware(driver->uartInstance);

	driver->receivingBuffer = motorReceivingBuffer[index];

	dma_channel_config transferRegisterConfig = dma_channel_get_default_config(driver->receivingDmaChannel);

	channel_config_set_transfer_data_size(&transferRegisterConfig, DMA_SIZE_8);

	channel_config_set_read_increment(&transferRegisterConfig, false);

	channel_config_set_write_increment(&transferRegisterConfig, true);

	channel_config_set_ring(&transferRegisterConfig, true, 6);

	channel_config_set_dreq(&transferRegisterConfig, uart_get_data_transfer_request_number(driver->uartInstance, UART_DREQ_RECEPTION));

	// 134217728
	dma_channel_configure(driver->receivingDmaChannel,
						  &transferRegisterConfig,
						  motorReceivingBuffer[index],
						  &uartHardware->dr,
						  128 | (0x1 << 28),
						  true);

	driver->lastIndex = 128;

	// enable_dma_interrupt_request(driver->receivingDmaChannel, motor_communication_response_callback, driver);
}

void uart_address_match_motor_driver_callback(void *userData)
{
	motor_driver_t *driver = (motor_driver_t *)userData;
	uart_disable_address_match(driver->uartInstance);

	dma_channel_set_trans_count(driver->receivingDmaChannel, 1, true);
}

void uart_reception_error_motor_driver_callback(void *userData, uart_reception_error_t errorType)
{
	switch (errorType)
	{
	case uart_receiver_timeout:
		break;
	case uart_framing_error:
		break;
	case uart_parity_error:
		break;
	}
}

const uart_driver_t uartDriverMotorDriver =
	{
		.syncword = MOTOR_PACKET_SYNCWORD,
		.addressMatchCallback = uart_address_match_motor_driver_callback,
		.receptionError = uart_reception_error_motor_driver_callback};

void init_motor(uint8_t motorId, struct uart_instance *uartInstance)
{
	motor_driver_t *driver = &motorDrivers[motorId];
	// TODO init communication protocol
	driver->uartInstance = uartInstance;
	driver->transmissionDmaChannel = dma_claim_unused_channel(true);
	driver->receivingDmaChannel = dma_claim_unused_channel(true);
	driver->activeCommand.buffer = 0;
	driver->activeCommand.timeout = 0;
	driver->maxRetryCount = 3;
	// heart_beat heartBeat =
	// 	{
	// 		100,
	// 		powman_timer_get_ms() + 100};

	// driver->heartbeat = heartBeat;

	init_motor_dma_transmission_channel(driver);
	init_motor_dma_reception_channel(driver, motorId);

	uart_set_driver(uartInstance, &uartDriverMotorDriver, driver);
	uart_enable_address_match(driver->uartInstance);
}

// TODO init
void motor_driver_init()
{
	motorHeartbeat.retries = 3;
	motorHeartbeat.periodMS = 100;
	motorHeartbeat.timeoutMS = 20;

	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		init_motor(i, get_uart_instance(i));
	}
}

void motor_heartbeat_callback(uint8_t *buffer, uint32_t args, void *userData)
{
	motor_driver_t *motor = (motor_driver_t *)userData;

	assert(buffer[0] == GET_MOTOR_STATE_COMMAND_USB);

	// Check command status
	if (buffer[1] == command_ok)
	{
		motor_state_packed *motorState = (motor_state_packed *)(buffer + 2);

		// get_motor_response_packet_data();

		motor->motorState.isArmed = motorState->isArmed;
		motor->motorState.disarmReason = motorState->disarmReason;
		motor->motorState.current = motorState->current;
		motor->motorState.voltage = motorState->voltage;
		motor->motorState.odometry = motorState->odometry;
		motor->failedHeartbeats = 0;
	}

	deref_buffer(buffer);
}

int motor_has_command_queued(motor_driver_t *driver)
{
	if (driver->nextCommand.buffer)
		return 1;
	return 0;
}

// Motor driver functions
inline void single_motor_queue_command(motor_driver_t *driver, uint8_t *buffer, uint64_t timeout, single_motor_command_details_t details)
{
	set_single_motor_command(&driver->nextCommand, buffer, timeout, details);
}

inline void multi_motor_queue_command(motor_driver_t *driver, uint8_t *buffer, uint64_t timeout, multi_motor_command_details_t details)
{
	set_multi_motor_command(&driver->nextCommand, buffer, timeout, details);
}

void read_receiving(motor_driver_t *motor, uint8_t *dest, uint32_t offset)
{
	// assert(offset < 32);
	*dest = motor->receivingBuffer[offset];
}

void motor_transfer_active_command(motor_driver_t *motor)
{
	uint8_t packetSize = get_motor_packet_total_size(motor->activeCommand.buffer);
	// Start dma transfer
	dma_channel_transfer_from_buffer_now(motor->transmissionDmaChannel, motor->activeCommand.buffer, packetSize);
	motor->responseState = waiting_for_response_keyword;
	motor->responseHead = motor->responseBuffer;
}

int motor_resend_active_command(motor_driver_t *motor)
{
	if (motor->sendAttempts < motor->maxRetryCount)
	{
		motor->sendAttempts++;
		motor_transfer_active_command(motor);
		return 1;
	}
	return 0;
}

/**
 * @brief Clear motor active command
 *
 * @param motor
 * @return uint8_t*
 */
uint8_t *motor_clear_active_command(motor_driver_t *motor)
{
	uint8_t *buffer = motor->activeCommand.buffer;
	motor->activeCommand.buffer = 0;
	motor->activeCommand.timeout = 0;

	return buffer;
}

void motor_single_command_callback(motor_driver_t *const driver, uint8_t state, void *args, uint32_t size)
{
	uint8_t nativeCommand = get_motor_packet_command_id(driver->activeCommand.buffer);
	single_motor_command_details_t details = driver->activeCommand.details.singleMotor;

	uint8_t *buffer = motor_zero_out_command(&driver->activeCommand);
	buffer[0] = convert_to_motor_usb_command(nativeCommand);
	buffer[1] = state;
	// Reuse active command buffer
	if (size > 63)
	{
		size = 1;
		buffer[1] = command_response_single_exceeds_max_size;
	}
	else if (size != 0)
	{
		memcpy(buffer + 2, args, size);
	}

	details.callback(buffer, size + 3, details.userData);
}

void motor_all_command_callback(motor_driver_t *const driver, uint8_t state, void *args, uint32_t size)
{
	multi_motor_command_details_t details = driver->activeCommand.details.multiMotor;

	multi_motor_command_t *command = details.commandStructure;

	uint8_t offset = (uint8_t)details.responseIndex;
	command->responses |= (1 << offset);

	uint8_t *ptr = command->buffer + (multi_motor_command_max_data * offset);

	uint8_t nativeCommand = get_motor_packet_command_id(driver->activeCommand.buffer);
	ptr[0] = convert_to_motor_usb_command(nativeCommand);
	ptr[1] = state;

	if (size > multi_motor_command_max_data)
	{
		ptr[1] = command_failed_multi_motor_command_buffer_size_exceeds_allocated;
	}
	else if (size != 0)
	{
		memcpy(ptr + 2, args, size);
	}

	uint8_t *buffer = motor_zero_out_command(&driver->activeCommand);

	deref_buffer(buffer);

	if (command->responses == command->completionMask)
	{
		// TODO add compression
		uint8_t *response = command->buffer;
		command->responses = 0;
		command->buffer = 0;

		command->callback(response, multi_motor_command_max_data * MOTOR_COUNT, command->userData);
	}
}

void motor_response_finished(motor_driver_t *const driver, uint8_t state, void *args, uint32_t size)
{
	// const uint8_t motorData = sizeof(union motor_command_response_data);

	uint8_t nativeCommand = get_motor_packet_command_id(driver->activeCommand.buffer);

	switch (driver->activeCommand.commandType)
	{
	case multi_motor_command:
		motor_all_command_callback(driver, state, args, size);
		break;
	case single_motor_command:
		motor_single_command_callback(driver, state, args, size);
		break;
	}
}

void read_buffer(motor_driver_t *const motor)
{
	uint8_t index = dma_channel_hw_addr(motor->receivingDmaChannel)->transfer_count;

	int16_t amountRead = (motor->lastIndex - index) & 63;

	uint8_t offset = (128 - motor->lastIndex) & 63;

	for (uint32_t i = 0; i < amountRead; i++)
	{
		assert(motor == &motorDrivers[0] || motor == &motorDrivers[1]);
		uint8_t readChar;
		read_receiving(motor, &readChar, offset + i);
		// TODO loop through and add copy data
		switch (motor->responseState)
		{
		case waiting_for_response_keyword:
			if (readChar == MOTOR_PACKET_SYNCWORD)
			{
				*motor->responseHead = readChar;
				motor->responseHead++;
				motor->responseState = waiting_for_response_size;
				motor->lastSyncword = offset + i;
			}
			break;
		case waiting_for_response_size: {
			motor->readRemaining = readChar + sizeof(motor_checksum_t);

			if (motor->readRemaining > MAX_MOTOR_RESPONSE_SIZE)
			{
				motor_response_finished(motor, command_failed_motor_response_read_would_overflow, &readChar, sizeof(readChar));

				motor->lastIndex = index;
				return;
			}
			*motor->responseHead = readChar;

			motor->responseState = waiting_for_response_data;
			motor->responseHead++;
		}
		break;
		case waiting_for_response_data: {
			*motor->responseHead = readChar;

			assert(motor->readRemaining < 64);
			motor->readRemaining--;
			motor->responseHead++;

			if (motor->readRemaining == 0)
			{
				motor->responseState = response_received;
			}
		}
		break;

		case response_received:
			break;
		}
		assert(motor->responseHead < motor->responseBuffer + 64);
	}
	motor->lastIndex = index;
}

/**
 * @brief Check for data corruption in received packet
 *
 * @param motor
 * @return int
 */
int motor_response_data_corruption_check(motor_driver_t *const motor)
{
	// The firmware of the motor computes the checksum with the syncword set to zero
	*motor->responseBuffer = 0;
	const uint8_t dataSize = get_motor_packet_data_size(motor->responseBuffer) + 2;

	const uint16_t calculatedChecksum = compute_crc_checksum(motor->responseBuffer, dataSize);
	const uint16_t packetCheckSum = get_motor_packet_checksum(motor->responseBuffer);

	if (calculatedChecksum != packetCheckSum)
	{
		const uint8_t sentCommandID = get_motor_packet_command_id(motor->activeCommand.buffer);

		// Heartbeat command
		if (sentCommandID == GET_MOTOR_STATE_COMMAND)
		{
			// Only resend if there isn't already an outstanding command
			if (!motor->nextCommand.buffer)
			{
				if (motor_resend_active_command(motor))
					return 0;
			}

			uint8_t *buffer = motor_clear_active_command(motor);
			deref_buffer(buffer);
			// Report failure
			motor->failedHeartbeats++;
		}
		else
		{
			if (motor_resend_active_command(motor))
				return 0;
			uint16_t errorDetails[2] = {calculatedChecksum, packetCheckSum};
			motor_response_finished(motor, command_failed_data_corruption, errorDetails, sizeof(errorDetails));
		}
		return 0;
	}
	return 1;
}

/**
 * @brief Make sure the packet we are parsing is actually from the command we issue
 *
 * @param motor
 * @return int
 */
int motor_response_correct_matching_id_check(motor_driver_t *const motor)
{
	const uint8_t sentCommandID = get_motor_packet_command_id(motor->activeCommand.buffer);
	const uint8_t receivedCommandID = get_motor_packet_command_id(motor->responseBuffer);

	if (sentCommandID != receivedCommandID)
	{
		const uint8_t sentCommandID = get_motor_packet_command_id(motor->activeCommand.buffer);

		if (sentCommandID == GET_MOTOR_STATE_COMMAND)
		{
			motor->failedHeartbeats++;
			uint8_t *buffer = motor_clear_active_command(motor);
			deref_buffer(buffer);
		}
		else
		{
			uint8_t errorDetails[2] =
				{
					sentCommandID,
					receivedCommandID};

			motor_response_finished(motor, command_failed_command_id_mismatch, errorDetails, sizeof(errorDetails));
		}
		packetErrorCOunt++;
		return 0;
	}
	return 1;
}

/**
 * @brief Check if response status is good
 *
 * @param motor
 * @return int
 */
int motor_response_execution_state_check(motor_driver_t *const motor)
{
	const uint8_t state = get_motor_response_packet_command_state(motor->responseBuffer);
	if (state != 0)
	{
		const uint8_t sentCommandID = get_motor_packet_command_id(motor->activeCommand.buffer);

		uint8_t *buffer = motor_clear_active_command(motor);
		if (sentCommandID == GET_MOTOR_STATE_COMMAND)
		{
			deref_buffer(buffer);
		}
		else
		{
			uint8_t errorDetails[1] = {state};
			motor_response_finished(motor, command_failed_execution_state_not_ok, errorDetails, sizeof(errorDetails));
			packetErrorCOunt++;
		}
		return 0;
	}
	return 1;
}

void report_motor_specific_command(motor_driver_t *const motor, void *args, uint32_t size)
{
}

/**
 * @brief Process a the response packet
 *
 * @param motor
 * @param commandID
 */
void motor_response_process_command(motor_driver_t *const motor)
{
	uint8_t commandID = get_motor_packet_command_id(motor->activeCommand.buffer);

	uint8_t dataSize = get_motor_packet_data_size(motor->responseBuffer);
	uint8_t *dataStart = get_motor_response_packet_data(motor->responseBuffer);

	motor_response_structures_t response;

	uint8_t argumentSize = 0;
	// TODO add command finished callback
	// Parse command data
	switch (commandID)
	{
	case ARM_MOTOR_COMMAND:
		// response.command = ARM_MOTOR_COMMAND_USB;
		break;
	case DISARM_MOTOR_COMMAND:
		// response.command = DISARM_MOTOR_COMMAND_USB;
		break;
		// Commands that will return extra data
	case GET_MOTOR_STATE_COMMAND: {
		motor_state_gd32_native *nativeMotorState = (motor_state_gd32_native *)dataStart;
		// motor->motorState = nativeMotorState->state;
		response.motorState.isArmed = nativeMotorState->isArmed;
		response.motorState.disarmReason = nativeMotorState->disarmReason;
		response.motorState.current = fixed_to_float(nativeMotorState->current);
		response.motorState.voltage = fixed_to_float(nativeMotorState->voltage);
		response.motorState.odometry = nativeMotorState->odometry;
		argumentSize += sizeof(motor_state_packed);
		// TODO Add this to host level commands
		break;
	}
	case GET_MOTOR_CONTROL_CONFIG_COMMAND:
		// response.command = GET_MOTOR_CONTROL_CONFIG_USB;
		motor->modulationMethod = *dataStart;
		motor->motionMethod = *(dataStart + 1);
		response.motionConfig.modulationMethod = motor->modulationMethod;
		response.motionConfig.motionMethod = motor->motionMethod;
		argumentSize += sizeof(motion_config_packed_t);
		break;
		// case
		// get_pid_metrics_motor_control_command
	case SET_MODULATION_METHOD_MOTOR_COMMAND:
		// response.command = SET_MODULATION_METHOD_MOTOR_USB;
		// Update
		motor->modulationMethod = get_motor_response_packet_command_state(motor->activeCommand.buffer);
		break;
	case SET_MOTION_METHOD_MOTOR_COMMAND:
		// response.command = SET_MOTION_CONTROL_METHOD_COMMAND_USB;
		motor->motionMethod = get_motor_response_packet_command_state(motor->activeCommand.buffer);
		break;

	case GET_MOTOR_PID_PARAMETERS_COMMAND: {
		// response.command = GET_MOTOR_PID_PARAMETERS_COMMAND_USB;
		set_feedback_controller_parameters_gd32_native *nativeParameters = (set_feedback_controller_parameters_gd32_native *)dataStart;
		set_feedback_controller_parameters parameters =
			{
				.targetController = nativeParameters->targetController,
				.parameters =
					{
						.proportionalGain = fixed_to_float(nativeParameters->parameters.proportionalGain),
						.integratorGain = fixed_to_float(nativeParameters->parameters.integratorGain),
						.differentiatorGain = fixed_to_float(nativeParameters->parameters.differentiatorGain),
						.lowPassFilterTimeConstant = fixed_to_float(nativeParameters->parameters.lowPassFilterTimeConstant),
						.rampLimit = fixed_to_float(nativeParameters->parameters.rampLimit),
						.outputLimit = {
							fixed_to_float(nativeParameters->parameters.outputLimit.min),
							fixed_to_float(nativeParameters->parameters.outputLimit.max),
						},

						.integratorLimit = {
							fixed_to_float(nativeParameters->parameters.integratorLimit.min),
							fixed_to_float(nativeParameters->parameters.integratorLimit.max),
						}}};
		response.getMotorPid = parameters;
		argumentSize += sizeof(parameters);
		break;
		// TODO copy to buffer
	}
	case SET_MOTOR_PID_PARAMETERS_COMMAND: {
		// response.command = SET_MOTOR_PID_PARAMETERS_COMMAND_USB;
		break;
	}
	case START_MEASURING_PID_METRICS_COMMAND: {
		// response.command = START_MEASURING_PID_METRICS_COMMAND_USB;
		break;
	}
	case STOP_MEASURING_PID_METRICS_COMMAND: {
		// response.command = STOP_MEASURING_PID_METRICS_COMMAND_USB;
		break;
	}
	case GET_MOTOR_MEASURED_PID_METRICS_COMMAND: {
		// response.command = GET_MEASURED_PID_METRICS_COMMAND_USB;
		pid_performance_metrics_gd32_native *nativeParameters = (pid_performance_metrics_gd32_native *)dataStart;

		pid_performance_metrics_packed parameters = {
			.isOvershooting = nativeParameters->isOvershooting,
			.wasInBounds = nativeParameters->wasInBounds,

			.startTime = nativeParameters->startTime,
			.settleTime = nativeParameters->settleTime,
			.riseTime = nativeParameters->riseTime,

			.desiredAmplitude = fixed_to_float(nativeParameters->desiredAmplitude),

			.peakTime = nativeParameters->peakTime,
			.peak = fixed_to_float(nativeParameters->peak),

			.lastAbsError = fixed_to_float(nativeParameters->lastAbsError),
			.lastValue = fixed_to_float(nativeParameters->lastValue),
			.output = fixed_to_float(nativeParameters->output),

			.startValue = fixed_to_float(nativeParameters->startValue),
		};
		response.getPidPreformanceMetrics = parameters;
		argumentSize += sizeof(parameters);
		break;
	}
	case GET_MOTOR_ERROR_COMMAND:
		// TODO implement
		// response.command = GET_MEASURED_PID_METRICS_COMMAND_USB:
		break;
	case GET_MOTOR_TIMEOUT_CONFIG: {
		motor_timeout_config_t *config = (motor_timeout_config_t *)dataStart;
		response.motorTimeoutConfig = *config;
		argumentSize += sizeof(motor_timeout_config_t);
		break;
	}
	case SET_MOTOR_TIMEOUT_CONFIG: {
		break;
	}
	}

	motor_response_finished(motor, 0, &response, argumentSize);
}

/**
 * @brief Preform motor communication tasks
 *
 * @param motor
 */
void motor_communication_task(motor_driver_t *motor)
{
	uint64_t time = powman_timer_get_ms();
	loopCount++;
	int transmissionChannel = motor->transmissionDmaChannel;

	if (motor->activeCommand.buffer)
	{
		if (motor->responseState != response_received)
			read_buffer(motor);

		if (motor->responseState == response_received)
		{
			if (motor_response_data_corruption_check(motor) == 0)
				return;

			if (motor_response_correct_matching_id_check(motor) == 0)
				return;

			if (motor_response_execution_state_check(motor) == 0)
				return;

			motor_response_process_command(motor);
		}
		// Check if we are still waiting for command response
		else if (time < motor->timeoutTime)
			return;
		else
		{
			motor_response_finished(motor, command_failed_timeout, NULL, 0);
			// command_failed_timeout
			// Timeout has occurred
		}

		// Command failed, report it
		uint8_t commandID = get_motor_packet_command_id(motor->activeCommand.buffer);
		// Report failed command

		// deref_buffer(motor->activeCommand.buffer);
		// motor->activeCommand.buffer = 0;
		// motor->activeCommand.callback = 0;
		// motor->activeCommand.timeout = 0;
		motor->responseState = waiting_for_response_keyword;
	}
	else
	{
		if (motor->nextCommand.buffer && !dma_channel_is_busy(transmissionChannel))
		{
			motor->activeCommand = motor->nextCommand;
			motor->nextCommand.buffer = 0;
			motor->nextCommand.timeout = 0;
		}
		else
		{
			// No need to spam heartbeats
			if (time < motor->nextHeartbeatTime)
				return;

			// Generate heartbeat command
			uint8_t *buffer = get_available_buffer();

			if (!buffer)
			{
				// Failed to allocate buffer
				return;
			}
			write_packet(buffer, GET_MOTOR_STATE_COMMAND, NULL, 0);
			uint64_t time = powman_timer_get_ms();
			motor->nextHeartbeatTime = time + motorHeartbeat.periodMS;

			single_motor_command_details_t details = set_single_motor_command_details(
				motor_heartbeat_callback, motor);

			set_single_motor_command(&motor->activeCommand, buffer, time + motorHeartbeat.timeoutMS, details);

			loopCount = 0;
		}

		motor->sendAttempts = 1;
		motor_transfer_active_command(motor);

		motor->timeoutTime = powman_timer_get_ms() + 50;
	}
}

void motor_driver_task()
{
	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		motor_communication_task(motorDrivers + i);
	}
}

#define MOTOR_HAS_COMMAND_QUEUED_HELPER(MOTOR) \
	if (motor_has_command_queued(MOTOR))       \
		return command_failed_command_already_queued;

#define MOTOR_ALLOCATE_BUFFER_HELPER(BUFFER)  \
	uint8_t *BUFFER = get_available_buffer(); \
	if (!BUFFER)                              \
		return command_failed_buffer_allocation_failed;

#define SAFETY_CHECK_HELPER(COMMAND) \
	{                                \
		int result = COMMAND;        \
		if (result != command_ok)    \
			return result;           \
	}
// TODO rename to motor_queue_next_command

int are_motors_available()
{
	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		if (motor_has_command_queued(&motorDrivers[i]))
			return command_failed_command_already_queued;
	}
	return command_ok;
}

int check_motors_motion_control_mode(motor_control_motion_control_method_enum method)
{
	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		if (motorDrivers[i].motionMethod != method)
			return command_failed_incorrect_motion_mode;
	}
	return command_ok;
}

int set_motor_velocities(float *velocity, uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	SAFETY_CHECK_HELPER(check_motors_motion_control_mode(velocity_motor_control_motion_control_method));

	SAFETY_CHECK_HELPER(are_motors_available());

	uint8_t *motorBuffer[MOTOR_COUNT + 1];
	multi_motor_command_t *multiMotorCommand = get_multi_motor_command();

	if (!multiMotorCommand)
		return command_failed_multi_motor_command_buffer_unavailble;

	if (!reserve_buffers(motorBuffer, MOTOR_COUNT + 1))
		return command_failed_buffer_allocation_failed;

	claim_multi_motor_command();

	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		fixed_point velocityFixed = float_to_fixed(velocity[i]);

		write_packet(motorBuffer[i], SET_MOTOR_MOTION_TARGET_COMMAND, &velocityFixed, sizeof(velocityFixed));
	}

	configure_multi_motor_command_block(multiMotorCommand, motorBuffer[MOTOR_COUNT], callback, userData);

	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		multi_motor_command_details_t details = {
			.responseIndex = i,
			.commandStructure = multiMotorCommand,
		};

		motorDrivers[i].setPoint = velocity[i];

		if (motorDrivers[i].setPoint - velocity[i] < 0)
		{
			assert(false);
		}

		multi_motor_queue_command(&motorDrivers[i], motorBuffer[i], timeout, details);
	}
	return command_ok;
}

int send_to_all(uint8_t commandID, void *data, uint8_t size, uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	SAFETY_CHECK_HELPER(are_motors_available());

	multi_motor_command_t *multiMotorCommand = get_multi_motor_command();
	if (!multiMotorCommand)
		return command_failed_multi_motor_command_buffer_unavailble;

	uint8_t *motorBuffer[MOTOR_COUNT + 1];

	if (!reserve_buffers(motorBuffer, MOTOR_COUNT + 1))
		return command_failed_buffer_allocation_failed;

	claim_multi_motor_command();

	write_packet(motorBuffer[0], commandID, data, size);
	for (int i = 1; i < MOTOR_COUNT; i++)
	{
		copy_packet(motorBuffer[0], motorBuffer[i]);
	}

	configure_multi_motor_command_block(multiMotorCommand, motorBuffer[MOTOR_COUNT], callback, userData);

	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		multi_motor_command_details_t details = {
			.responseIndex = i,
			.commandStructure = multiMotorCommand,
		};

		multi_motor_queue_command(&motorDrivers[i], motorBuffer[i], timeout, details);
	}
	return command_ok;
}

int arm_motor_command(uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	return send_to_all(ARM_MOTOR_COMMAND, 0, 0, timeout, callback, userData);
}

int disarm_motor_command(uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	return send_to_all(DISARM_MOTOR_COMMAND, 0, 0, timeout, callback, userData);
}

int set_motion_control_method_motor_command(uint8_t motionMethod, uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	return send_to_all(SET_MOTION_METHOD_MOTOR_COMMAND, &motionMethod, sizeof(motionMethod), timeout, callback, userData);
}

int set_modulation_method_motor_command(uint8_t modulationMethod, uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	return send_to_all(SET_MODULATION_METHOD_MOTOR_COMMAND, &modulationMethod, sizeof(modulationMethod), timeout, callback, userData);
}

int get_motor_control_config(uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	return send_to_all(GET_MOTOR_CONTROL_CONFIG_COMMAND, NULL, 0, timeout, callback, userData);
}

int get_motor_error(uint8_t motorID, uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	single_motor_command_details_t details = set_single_motor_command_details(callback, userData);

	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	write_packet(buffer, GET_MOTOR_ERROR_COMMAND, NULL, 0);
	single_motor_queue_command(motor, buffer, timeout, details);
	return command_ok;
}

int get_motor_pid_parameters(uint8_t motorID, feedback_controller_enum_t param, uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	single_motor_command_details_t details = set_single_motor_command_details(callback, userData);

	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	write_packet(buffer, GET_MOTOR_PID_PARAMETERS_COMMAND, &param, sizeof(param));
	single_motor_queue_command(motor, buffer, timeout, details);

	return command_ok;
}

int set_motor_pid_parameters(uint8_t motorID, set_feedback_controller_parameters parameters, uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	single_motor_command_details_t details = set_single_motor_command_details(callback, userData);

	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)

	set_feedback_controller_parameters_gd32_native setFeedback =
		{
			.targetController = parameters.targetController,
			.parameters =
				{
					.proportionalGain = float_to_fixed(parameters.parameters.proportionalGain),
					.integratorGain = float_to_fixed(parameters.parameters.integratorGain),
					.differentiatorGain = float_to_fixed(parameters.parameters.differentiatorGain),
					.lowPassFilterTimeConstant = float_to_fixed(parameters.parameters.lowPassFilterTimeConstant),
					.rampLimit = float_to_fixed(parameters.parameters.rampLimit),
					.outputLimit = {
						float_to_fixed(parameters.parameters.outputLimit.min),
						float_to_fixed(parameters.parameters.outputLimit.max),
					},

					.integratorLimit = {
						float_to_fixed(parameters.parameters.integratorLimit.min),
						float_to_fixed(parameters.parameters.integratorLimit.max),
					}}};

	write_packet(buffer, SET_MOTOR_PID_PARAMETERS_COMMAND, &setFeedback, sizeof(setFeedback));
	single_motor_queue_command(motor, buffer, timeout, details);
	return command_ok;
}

int start_measuring_pid_metrics(uint8_t motorID, pid_metrics_test_arguments parameters, uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	single_motor_command_details_t details = set_single_motor_command_details(callback, userData);

	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	// TODO
	pid_metrics_test_arguments nativeParams = {
		.feedbackIdentifier = parameters.feedbackIdentifier,
		.setValue = float_to_fixed(parameters.setValue),
		.desiredAmplitude = float_to_fixed(parameters.desiredAmplitude),
	};
	write_packet(buffer, START_MEASURING_PID_METRICS_COMMAND, &parameters, sizeof(parameters));
	single_motor_queue_command(motor, buffer, timeout, details);
	return command_ok;
}

int stop_measuring_pid_metrics(uint8_t motorID, uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	motor_driver_t *motor = &motorDrivers[motorID];

	single_motor_command_details_t details = set_single_motor_command_details(callback, userData);

	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	write_packet(buffer, STOP_MEASURING_PID_METRICS_COMMAND, NULL, 0);
	single_motor_queue_command(motor, buffer, timeout, details);

	return command_ok;
}

int get_measured_pid_metrics(uint8_t motorID, uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	write_packet(buffer, GET_MOTOR_MEASURED_PID_METRICS_COMMAND, NULL, 0);
	single_motor_command_details_t details = set_single_motor_command_details(callback, userData);

	single_motor_queue_command(motor, buffer, timeout, details);
	return command_ok;
}

void motor_send_result(uint8_t *buffer, identifier_t command, uint8_t status, void *const parameter, uint32_t size, motor_command_callback_func callback, void *userData)
{
	hardware_controller_response_t *response = (hardware_controller_response_t *)buffer;
	response->header.command = GET_MOTOR_HEARTBEAT_CONFIG_USB;
	response->header.result = command_ok;
	if (size != 0)
	{
		memcpy(response->details, &parameter, sizeof(parameter));
	}

	callback(buffer, sizeof(hardware_controller_response_t) + size, userData);
}

int get_motor_heartbeat_config(uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)

	motor_heartbeat_config_packed_t parameter =
		{
			.timeoutMS = motorHeartbeat.timeoutMS,
			.periodMS = motorHeartbeat.periodMS,
			.retries = motorHeartbeat.retries,
		};

	motor_send_result(buffer, GET_MOTOR_HEARTBEAT_CONFIG_USB, command_ok, &parameter, sizeof(parameter), callback, userData);

	return command_ok;
}

int set_motor_heartbeat_config(motor_heartbeat_config_packed_t *parameters, uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)

	motorHeartbeat.timeoutMS = parameters->timeoutMS;
	motorHeartbeat.periodMS = parameters->periodMS;
	motorHeartbeat.retries = parameters->retries;

	motor_send_result(buffer, GET_MOTOR_HEARTBEAT_CONFIG_USB, command_ok, NULL, 0, callback, userData);

	return command_ok;
}

int get_motor_timeout_config(uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	return send_to_all(GET_MOTOR_TIMEOUT_CONFIG, NULL, 0, timeout, callback, userData);
}

int set_motor_timeout_config(motor_timeout_config_t *parameters, uint64_t timeout, motor_command_callback_func callback, void *userData)
{
	return send_to_all(SET_MOTOR_TIMEOUT_CONFIG, parameters, sizeof(motor_timeout_config_t), timeout, callback, userData);
}
