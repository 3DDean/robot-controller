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

typedef union motor_arguments motor_arguments_t;

/**
 * @brief Structure for tracking a motors command execution state
 *
 */
struct motor_command
{
	uint64_t timeout;
	uint8_t *buffer;

	motor_command_callback_func callback;
	void *userPtr;
	uint32_t userData;
};

typedef struct motor_command motor_command_t;

typedef struct motor_driver
{
	struct uart_instance *uartInstance;

	int transmissionDmaChannel;
	int receivingDmaChannel;

	uint8_t maxRetryCount;
	uint8_t sendAttempts;
	uint64_t timeoutTime;
	motor_command_t activeCommand;
	motor_command_t nextCommand;

	motor_heartbeat_config_t *heartbeatConfig;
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
	float setPointChange;
} motor_driver_t;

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

uint8_t convert_to_motor_usb_command(uint8_t motorNativeCommand)
{
	switch (motorNativeCommand)
	{

		// case ARM_MOTOR_COMMAND:
		// 	return ARM_MOTOR_COMMAND_USB;

		// case DISARM_MOTOR_COMMAND:
		// 	return DISARM_MOTOR_COMMAND_USB;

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

// motor_command_t functions
inline motor_command_t init_motor_command(uint8_t *buffer, motor_command_callback_func callback, void *userPtr, uint32_t userData, uint64_t timeout)
{
	motor_command_t command =
		{
			.buffer = buffer,
			.timeout = timeout,
			.callback = callback,
			.userData = userData,
			.userPtr = userPtr};

	return command;
}

uint8_t *motor_zero_out_command(motor_command_t *command)
{
	uint8_t *buffer = command->buffer;
	command->buffer = 0;
	command->timeout = 0;

	return buffer;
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

void motor_heartbeat_callback(motor_command_data_t *commandState, uint32_t size, void *userPtr, uint32_t userData)
{
	motor_driver_t *motor = (motor_driver_t *)userPtr;

	assert(commandState->command == GET_MOTOR_STATE_COMMAND_USB);

	// Check command status
	if (commandState->state == command_ok)
	{
		motor_state_packed *motorState = (motor_state_packed *)commandState->args;

		motor->motorState.isArmed = motorState->isArmed;
		motor->motorState.disarmReason = motorState->disarmReason;
		motor->motorState.current = motorState->current;
		motor->motorState.voltage = motorState->voltage;
		motor->motorState.odometry = motorState->odometry;
		motor->failedHeartbeats = 0;
	}
	else
	{
		motor->failedHeartbeats++;

		if (motor->failedHeartbeats > motor->heartbeatConfig->retries)
		{
			motor->heartbeatConfig->heartbeatFailureCallback(motor, motor->heartbeatConfig->heartbeatFailureUserData);
		}
	}

	deref_buffer((uint8_t *)commandState);
}

int motor_has_command_queued(motor_driver_t *driver)
{
	if (driver->nextCommand.buffer)
		return 1;
	return 0;
}

// Motor driver functions
inline void queue_motor_command(motor_driver_t *driver, uint8_t *buffer, uint64_t timeout, motor_command_callback_func callback, void *userPtr, uint32_t userData)
{
	driver->nextCommand = init_motor_command(buffer, callback, userPtr, userData, timeout);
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

uint8_t *motor_command_clear_buffer(motor_command_t *command)
{
	uint8_t *buffer = command->buffer;
	command->buffer = NULL;
	return buffer;
}

void motor_response_finished(motor_driver_t *const driver, uint8_t state, void *args, uint32_t size)
{
	// TODO add check for argument size, that would require a response state lookup and then a command response size

	assert(size < BUFFER_MAX_SIZE - MOTOR_COMMAND_HEADER_SIZE);
	// const uint8_t motorData = sizeof(union motor_command_response_data);
	uint8_t nativeCommand = get_motor_packet_command_id(driver->activeCommand.buffer);

	motor_command_data_t *response = (motor_command_data_t *)motor_command_clear_buffer(&driver->activeCommand);

	response->command = nativeCommand;
	response->state = state;

	if (size != 0)
	{
		memcpy(response->args, args, size);
	}

	driver->activeCommand.callback(response, size + MOTOR_COMMAND_HEADER_SIZE, driver->activeCommand.userPtr, driver->activeCommand.userData);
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

		if (motor_resend_active_command(motor))
			return 0;

		uint16_t errorDetails[2] = {calculatedChecksum, packetCheckSum};
		motor_response_finished(motor, command_failed_data_corruption, errorDetails, sizeof(errorDetails));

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

		uint8_t errorDetails[2] =
			{
				sentCommandID,
				receivedCommandID};

		motor_response_finished(motor, command_failed_command_id_mismatch, errorDetails, sizeof(errorDetails));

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

		uint8_t errorDetails[1] = {state};
		motor_response_finished(motor, command_failed_execution_state_not_ok, errorDetails, sizeof(errorDetails));
		packetErrorCOunt++;

		return 0;
	}
	return 1;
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

		response.motorState.isArmed = nativeMotorState->isArmed;
		response.motorState.disarmReason = nativeMotorState->disarmReason;
		response.motorState.current = fixed_to_float(nativeMotorState->current);
		response.motorState.voltage = fixed_to_float(nativeMotorState->voltage);
		response.motorState.odometry = nativeMotorState->odometry;
		argumentSize += sizeof(motor_state_packed);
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
		else if (motor->timeoutTime < powman_timer_get_ms())
		{
			motor_response_finished(motor, command_failed_timeout, NULL, 0);
		}
		else
		{
			// Nothing to do so we can return
			return;
		}

		motor->responseState = waiting_for_response_keyword;
	}
	else
	{
		uint64_t time = powman_timer_get_ms();

		if (motor->nextCommand.buffer && !dma_channel_is_busy(motor->transmissionDmaChannel))
		{
			motor->activeCommand = motor->nextCommand;
			motor->nextCommand.buffer = 0;
			motor->nextCommand.timeout = 0;
			motor->maxRetryCount = 3;
		}
		else
		{
			if (!motor->heartbeatConfig->enabled)
				return;

			if (time < motor->nextHeartbeatTime)
				return;

			// Generate heartbeat command
			uint8_t *buffer = get_available_buffer();

			if (!buffer)
			{
				motor->failedHeartbeats++;
				// Failed to allocate buffer
				return;
			}
			write_packet(buffer, GET_MOTOR_STATE_COMMAND, NULL, 0);
			uint64_t timeout = time + motorHeartbeat.timeoutMS;

			motor->nextHeartbeatTime = time + motorHeartbeat.periodMS;
			motor->activeCommand = init_motor_command(buffer, motor_heartbeat_callback, motor, 0, timeout);
			motor->maxRetryCount = 1;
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

// #define MOTOR_HAS_COMMAND_QUEUED_HELPER(MOTOR) \
// 	if (motor_has_command_queued(MOTOR))       \
// 		return command_failed_command_already_queued;

// #define MOTOR_ALLOCATE_BUFFER_HELPER(BUFFER)  \
// 	uint8_t *BUFFER = get_available_buffer(); \
// 	if (!BUFFER)                              \
// 		return command_failed_buffer_allocation_failed;

// #define SAFETY_CHECK_HELPER(COMMAND) \
// 	{                                \
// 		int result = COMMAND;        \
// 		if (result != command_ok)    \
// 			return result;           \
// 	}

// int are_motors_available()
// {
// 	for (int i = 0; i < MOTOR_COUNT; i++)
// 	{
// 		if (motor_has_command_queued(&motorDrivers[i]))
// 			return command_failed_command_already_queued;
// 	}
// 	return command_ok;
// }

// int check_motors_motion_control_mode(motor_control_motion_control_method_enum method)
// {
// 	for (int i = 0; i < MOTOR_COUNT; i++)
// 	{
// 		if (motorDrivers[i].motionMethod != method)
// 			return command_failed_incorrect_motion_mode;
// 	}
// 	return command_ok;
// }

// int get_motor_heartbeat_config(uint64_t timeout, motor_command_callback_func callback, void *userData)
// {
// 	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)

// 	motor_heartbeat_config_packed_t parameter =
// 		{
// 			.timeoutMS = motorHeartbeat.timeoutMS,
// 			.periodMS = motorHeartbeat.periodMS,
// 			.retries = motorHeartbeat.retries,
// 		};

// 	motor_send_result(buffer, GET_MOTOR_HEARTBEAT_CONFIG_USB, command_ok, &parameter, sizeof(parameter), callback, userData);

// 	return command_ok;
// }

// int set_motor_heartbeat_config(motor_heartbeat_config_packed_t *parameters, uint64_t timeout, motor_command_callback_func callback, void *userData)
// {
// 	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)

// 	motorHeartbeat.timeoutMS = parameters->timeoutMS;
// 	motorHeartbeat.periodMS = parameters->periodMS;
// 	motorHeartbeat.retries = parameters->retries;

// 	motor_send_result(buffer, GET_MOTOR_HEARTBEAT_CONFIG_USB, command_ok, NULL, 0, callback, userData);

// 	return command_ok;
// }

uint32_t get_motor_argument_size(uint8_t commandID)
{
	switch (commandID)
	{
	case ARM_MOTOR_COMMAND:
		return 0;
	case DISARM_MOTOR_COMMAND:
		return 0;
	case GET_MOTOR_STATE_COMMAND:
		return 0;
	case GET_MOTOR_CONTROL_CONFIG_COMMAND:
		return 0;

	case SET_MODULATION_METHOD_MOTOR_COMMAND:
		return sizeof(modulation_method_t);
	case SET_MOTION_METHOD_MOTOR_COMMAND:
		return sizeof(motion_method_t);
	case SET_MOTOR_MOTION_TARGET_COMMAND:
		return sizeof(float);

	case GET_MOTOR_ERROR_COMMAND:
		return 0;
	case GET_MOTOR_PID_PARAMETERS_COMMAND:
		return 0;
	case SET_MOTOR_PID_PARAMETERS_COMMAND:
		return 0;
	case START_MEASURING_PID_METRICS_COMMAND:
		return 0;
	case STOP_MEASURING_PID_METRICS_COMMAND:
		return 0;
	case GET_MOTOR_MEASURED_PID_METRICS_COMMAND:
		return 0;
	}
}

// motor_driver

void motor_group_command_finished_callback(motor_command_data_t *response, uint32_t size, void *userPtr, uint32_t userData)
{
	motor_group_command_t *motorGroupCommand = (motor_group_command_t *)userPtr;
	motorGroupCommand->motorResultMask = 1 << userData;
	motorGroupCommand->motorResponses[userData] = response;
}

motor_group_command_t *get_motor_group_command(motor_group_t *motorGroup)
{
}

int motor_group_send_command(motor_group_t *motorGroup, uint8_t commandID, uint8_t *args, uint32_t argSize)
{
	uint64_t timeout = powman_timer_get_ms();

	uint32_t size = get_motor_argument_size(commandID);
	if (size * MOTOR_GROUP_COUNT >= 64)
		return command_failed_argument_would_overflow_buffer;

	if (size * MOTOR_GROUP_COUNT != argSize)
		return command_failed_incorrect_argument_size;

	for (int i = 0; i < MOTOR_GROUP_COUNT; i++)
	{
		if (motor_has_command_queued(motorGroup->motors[i]))
			return command_failed_command_already_queued;
	}
	uint8_t *commandBuffers[MOTOR_GROUP_COUNT];

	if (!reserve_buffers(commandBuffers, MOTOR_COUNT + 1))
		return command_failed_buffer_allocation_failed;

	for (int i = 0; i < MOTOR_GROUP_COUNT; i++)
	{
		uint8_t *motorArg = args + i * size;

		write_packet(commandBuffers[i], commandID, motorArg, size);
	}

	motor_group_command_t *command = get_motor_group_command(motorGroup);
	command->commandID = commandID;

	for (int i = 0; i < MOTOR_GROUP_COUNT; i++)
	{
		// TODO modify multi motor command
		queue_motor_command(
			motorGroup->motors[i],
			commandBuffers[i],
			timeout,
			motor_group_command_finished_callback,
			command, i);
	}
}