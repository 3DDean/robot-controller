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

#define MULTI_MOTOR_BUFFER_SIZE MAX_OUTSTANDING_MULTI_MOTOR_COMMAND_COUNT

#define MULTI_MOTOR_BUFFER_MASK (MULTI_MOTOR_BUFFER_SIZE - 1)

// Motor Firmware commands
#define MOTOR_COMMAND_GROUP (2 << 5)

#define ARM_MOTOR_COMMAND					   (MOTOR_COMMAND_GROUP | 0)
#define DISARM_MOTOR_COMMAND				   (MOTOR_COMMAND_GROUP | 1)
#define GET_MOTOR_STATE_COMMAND				   (MOTOR_COMMAND_GROUP | 2)
#define GET_MOTOR_CONTROL_CONFIG_COMMAND	   (MOTOR_COMMAND_GROUP | 3)
#define SET_MODULATION_METHOD_MOTOR_COMMAND	   (MOTOR_COMMAND_GROUP | 4)
#define SET_MOTION_METHOD_MOTOR_COMMAND		   (MOTOR_COMMAND_GROUP | 5)
#define SET_MOTOR_MOTION_TARGET_COMMAND		   (MOTOR_COMMAND_GROUP | 6)
#define GET_MOTOR_ERROR_COMMAND				   (MOTOR_COMMAND_GROUP | 7)
#define GET_MOTOR_PID_PARAMETERS_COMMAND	   (MOTOR_COMMAND_GROUP | 8)
#define SET_MOTOR_PID_PARAMETERS_COMMAND	   (MOTOR_COMMAND_GROUP | 9)
#define START_MEASURING_PID_METRICS_COMMAND	   (MOTOR_COMMAND_GROUP | 10)
#define STOP_MEASURING_PID_METRICS_COMMAND	   (MOTOR_COMMAND_GROUP | 11)
#define GET_MOTOR_MEASURED_PID_METRICS_COMMAND (MOTOR_COMMAND_GROUP | 12)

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
typedef void (*motor_command_callback_func)(motor_driver_t *const motor, uint8_t state, void *args, uint32_t size);

typedef struct multi_motor_command multi_motor_command_t;

typedef struct multi_motor_command_args
{
	uint8_t responseIndex;
	multi_motor_command_t *ptr;
} multi_motor_command_args;

/**
 * @brief Structure for tracking a motors command execution state
 *
 */
struct motor_command
{
	uint64_t timeout;
	uint8_t *buffer;
	motor_command_callback_func callback;
	multi_motor_command_args commandArgs;
};

typedef struct motor_command motor_command_t;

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
	uint32_t heartbeatFrequency;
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
};

typedef struct multi_motor_command multi_motor_command_t;

struct multi_motor_command_tracker
{
	uint8_t index;
	multi_motor_command_t commands[MULTI_MOTOR_BUFFER_SIZE];
} multi_motor_command_tracker;

typedef struct multi_motor_command_tracker multi_motor_command_tracker_t;

uint8_t motorReceivingBuffer[MOTOR_COUNT][MOTOR_RECEIVING_BUFFER_SIZE] __attribute__((aligned(MOTOR_RECEIVING_BUFFER_SIZE)));

struct motor_driver motorDrivers[MOTOR_COUNT];

uint32_t loopCount;
uint32_t packetErrorCOunt = 0;

multi_motor_command_tracker_t multiMotorCommandTracker;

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

void motor_heart_beat_callback(motor_driver_t *const driver, uint8_t state, void *args, uint32_t size);
void motor_single_command_callback(motor_driver_t *const driver, uint8_t state, void *args, uint32_t size);
void motor_all_command_callback(motor_driver_t *const driver, uint8_t state, void *args, uint32_t size);

uint8_t *motor_zero_out_command(motor_command_t *command)
{
	uint8_t *buffer = command->buffer;
	command->buffer = 0;
	command->callback = 0;
	command->timeout = 0;
	command->commandArgs.ptr = 0;
	command->commandArgs.responseIndex = 0;
	return buffer;
}

void read_receiving(motor_driver_t *motor, uint8_t *dest, uint32_t offset)
{
	// assert(offset < 32);
	*dest = motor->receivingBuffer[offset];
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
	motor->activeCommand.callback = 0;
	return buffer;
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

			if (motor->readRemaining > 60)
			{
				motor->activeCommand.callback(motor, command_failed_incorrect_parameter_size, &readChar, sizeof(readChar));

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
			motor->activeCommand.callback(motor, command_failed_data_corruption, errorDetails, sizeof(errorDetails));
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

			motor->activeCommand.callback(motor, command_failed_command_id_mismatch, errorDetails, sizeof(errorDetails));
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
			motor->activeCommand.callback(motor, command_failed_execution_state_not_ok, errorDetails, sizeof(errorDetails));
			packetErrorCOunt++;
		}
		return 0;
	}
	return 1;
}

void report_motor_specific_command(motor_driver_t *const motor, void *args, uint32_t size)
{
}
#pragma pack(1)
typedef struct
{
	uint8_t command;
	uint8_t status;
	union {
		uint8_t getMotorConfig[2];
		set_feedback_controller_parameters getMotorPid;

		pid_performance_metrics_packed getPidPreformanceMetrics;
	};
} motor_response_t;
#pragma pack()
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

	motor_response_t response = {
		.status = 0,

	};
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
		motor->motorState.isArmed = nativeMotorState->isArmed;
		motor->motorState.disarmReason = nativeMotorState->disarmReason;
		motor->motorState.current = fixed_to_float(nativeMotorState->current);
		motor->motorState.voltage = fixed_to_float(nativeMotorState->voltage);
		motor->motorState.odometry = nativeMotorState->odometry;
		motor->failedHeartbeats = 0;
		// TODO Add this to host level commands
		break;
	}
	case GET_MOTOR_CONTROL_CONFIG_COMMAND:
		// response.command = GET_MOTOR_CONTROL_CONFIG_USB;
		motor->modulationMethod = *dataStart;
		motor->motionMethod = *(dataStart + 1);
		response.getMotorConfig[0] = motor->modulationMethod;
		response.getMotorConfig[1] = motor->motionMethod;
		argumentSize += 2;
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
	}

	motor->activeCommand.callback(motor, 0, &response, argumentSize);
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
			motor->activeCommand.callback(motor, command_failed_timeout, NULL, 0);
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
			motor->nextCommand.callback = 0;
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
			motor->nextHeartbeatTime = powman_timer_get_ms() + motor->heartbeatFrequency;

			motor->activeCommand.buffer = buffer;
			motor->activeCommand.callback = motor_heart_beat_callback;
			motor->activeCommand.timeout = motor->nextHeartbeatTime;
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
	driver->activeCommand.callback = 0;
	driver->activeCommand.timeout = 0;
	driver->heartbeatFrequency = 100;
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
	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		init_motor(i, get_uart_instance(i));
	}
}

int motor_has_command_queued(motor_driver_t *driver)
{
	if (driver->nextCommand.buffer)
		return 1;
	return 0;
}

int motor_queue_next_command(motor_driver_t *driver, uint8_t *buffer, uint64_t timeout, motor_command_callback_func func, multi_motor_command_args commandArgs)
{
	driver->nextCommand.buffer = buffer;
	driver->nextCommand.callback = func;
	driver->nextCommand.timeout = timeout;
	driver->nextCommand.commandArgs = commandArgs;
}

int single_motor_queue_next_command(motor_driver_t *driver, uint8_t *buffer, uint64_t timeout, motor_command_callback_func func)
{
	driver->nextCommand.buffer = buffer;
	driver->nextCommand.callback = func;
	driver->nextCommand.timeout = timeout;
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
}

int set_motor_velocities(float *velocity, uint64_t timeout)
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

	memset(motorBuffer[MOTOR_COUNT], 0, 64);

	multiMotorCommand->buffer = motorBuffer[MOTOR_COUNT];

	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		multi_motor_command_args args = {
			.responseIndex = i,
			.ptr = multiMotorCommand,
		};
		motorDrivers[i].setPoint = velocity[i];
		motor_queue_next_command(&motorDrivers[i], motorBuffer[i], timeout, motor_all_command_callback, args);
	}
	return command_ok;
}

int send_to_all(uint8_t commandID, void *data, uint8_t size, uint64_t timeout)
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

	memset(motorBuffer[MOTOR_COUNT], 0, 64);
	multiMotorCommand->buffer = motorBuffer[MOTOR_COUNT];

	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		multi_motor_command_args args = {
			.responseIndex = i,
			.ptr = multiMotorCommand,
		};
		motor_queue_next_command(&motorDrivers[i], motorBuffer[i], timeout, motor_all_command_callback, args);
	}
	return command_ok;
}

int arm_motor_command(uint64_t timeout)
{
	return send_to_all(ARM_MOTOR_COMMAND, 0, 0, timeout);
}

int disarm_motor_command(uint64_t timeout)
{
	return send_to_all(DISARM_MOTOR_COMMAND, 0, 0, timeout);
}

int set_motion_control_method_motor_command(uint8_t motionMethod, uint64_t timeout)
{
	return send_to_all(SET_MOTION_METHOD_MOTOR_COMMAND, &motionMethod, sizeof(motionMethod), timeout);
}

int set_modulation_method_motor_command(uint8_t modulationMethod, uint64_t timeout)
{
	return send_to_all(SET_MODULATION_METHOD_MOTOR_COMMAND, &modulationMethod, sizeof(modulationMethod), timeout);
}

int get_motor_control_config(uint64_t timeout)
{
	return send_to_all(GET_MOTOR_CONTROL_CONFIG_COMMAND, NULL, 0, timeout);
}

int get_motor_error(uint8_t motorID, uint64_t timeout)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	write_packet(buffer, GET_MOTOR_ERROR_COMMAND, NULL, 0);
	single_motor_queue_next_command(motor, buffer, timeout, motor_single_command_callback);
	return command_ok;
}

int get_motor_pid_parameters(uint8_t motorID, feedback_controller_enum_t param, uint64_t timeout)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	write_packet(buffer, GET_MOTOR_PID_PARAMETERS_COMMAND, &param, sizeof(param));
	single_motor_queue_next_command(motor, buffer, timeout, motor_single_command_callback);

	return command_ok;
}

int set_motor_pid_parameters(uint8_t motorID, set_feedback_controller_parameters parameters, uint64_t timeout)
{
	motor_driver_t *motor = &motorDrivers[motorID];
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
	single_motor_queue_next_command(motor, buffer, timeout, motor_single_command_callback);
	return command_ok;
}

int start_measuring_pid_metrics(uint8_t motorID, pid_metrics_test_arguments parameters, uint64_t timeout)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	// TODO
	pid_metrics_test_arguments nativeParams = {
		.feedbackIdentifier = parameters.feedbackIdentifier,
		.setValue = float_to_fixed(parameters.setValue),
		.desiredAmplitude = float_to_fixed(parameters.desiredAmplitude),
	};
	write_packet(buffer, START_MEASURING_PID_METRICS_COMMAND, &parameters, sizeof(parameters));
	single_motor_queue_next_command(motor, buffer, timeout, motor_single_command_callback);
	return command_ok;
}

int stop_measuring_pid_metrics(uint8_t motorID, uint64_t timeout)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	write_packet(buffer, STOP_MEASURING_PID_METRICS_COMMAND, NULL, 0);
	single_motor_queue_next_command(motor, buffer, timeout, motor_single_command_callback);
	return command_ok;
}

int get_measured_pid_metrics(uint8_t motorID, uint64_t timeout)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	write_packet(buffer, GET_MOTOR_MEASURED_PID_METRICS_COMMAND, NULL, 0);
	single_motor_queue_next_command(motor, buffer, timeout, motor_single_command_callback);
	return command_ok;
}

uint8_t convert_to_motor_usb_command(uint8_t motorNativeCommand)
{
	switch (motorNativeCommand)
	{

	case ARM_MOTOR_COMMAND:
		return ARM_MOTOR_COMMAND_USB;

	case DISARM_MOTOR_COMMAND:
		return DISARM_MOTOR_COMMAND_USB;

		// Commands that will return extra data
	case GET_MOTOR_STATE_COMMAND:
		return -1;

	case GET_MOTOR_CONTROL_CONFIG_COMMAND:
		return GET_MOTOR_CONTROL_CONFIG_USB;

		// get_pid_metrics_motor_control_command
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

void submit_motor_command_response(uint8_t *buffer, uint32_t size)
{
	submit_usb_buffer(SYSTEM_RESPONSE_ENDPOINT_ADDRESS, buffer, size);
}

void motor_heart_beat_callback(motor_driver_t *const driver, uint8_t state, void *args, uint32_t size)
{
	uint8_t *buffer = motor_zero_out_command(&driver->activeCommand);
	deref_buffer(buffer);
}

void motor_single_command_callback(motor_driver_t *const driver, uint8_t state, void *args, uint32_t size)
{
	uint8_t nativeCommand = get_motor_packet_command_id(driver->activeCommand.buffer);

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

	submit_motor_command_response(buffer, size + 3);
	// submit_usb_buffer(uint8_t ep_addr, uint8_t *data, uint32_t size)
}

uint8_t multi_motor_command_max_data = 8;

void motor_all_command_callback(motor_driver_t *const driver, uint8_t state, void *args, uint32_t size)
{
	multi_motor_command_t *command = driver->activeCommand.commandArgs.ptr;

	uint8_t offset = (uint8_t)driver->activeCommand.commandArgs.responseIndex;
	command->responses |= 1 << offset;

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
		submit_motor_command_response(response, multi_motor_command_max_data * MOTOR_COUNT);
		command->responses = 0;
		command->buffer = 0;
	}
}