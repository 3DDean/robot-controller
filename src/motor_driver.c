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
#include "uart.h"
#include "usb_common.h"
#include "usb_driver.h"
#include <assert.h>
#include <hardware/structs/interp.h>
#include <pico/types.h>
#include <stdint.h>
#include <string.h>

#define MOTOR_COMMAND_QUEUE 4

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
 * @brief Enum for motor motion control method
 *
 */
typedef enum
{
	torque_motor_control_motion_control_method = 0,
	angle_motor_control_motion_control_method,
	velocity_motor_control_motion_control_method,
} motor_control_motion_control_method_enum;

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
	uint8_t *activeCommand;
	uint8_t *nextCommand;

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

uint8_t motorReceivingBuffer[MOTOR_COUNT][64] __attribute__((aligned(64)));

struct motor_driver motorDrivers[MOTOR_COUNT];

uint32_t loopCount;
uint32_t packetErrorCOunt = 0;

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
	uint8_t *buffer = motor->activeCommand;
	motor->activeCommand = 0;
	return buffer;
}

void motor_transfer_active_command(motor_driver_t *motor)
{
	uint8_t packetSize = get_motor_packet_total_size(motor->activeCommand);
	// Start dma transfer
	dma_channel_transfer_from_buffer_now(motor->transmissionDmaChannel, motor->activeCommand, packetSize);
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

void report_command_failed(motor_driver_t *const motor, command_result_t result, void *args, uint32_t size)
{
	deref_buffer(motor->activeCommand);
	motor->activeCommand = 0;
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
				report_command_failed(motor, command_failed_incorrect_parameter_size, &readChar, sizeof(readChar));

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
		const uint8_t sentCommandID = get_motor_packet_command_id(motor->activeCommand);

		// Heartbeat command
		if (sentCommandID == GET_MOTOR_STATE_COMMAND)
		{
			// Only resend if there isn't already an outstanding command
			if (!motor->nextCommand)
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
			report_command_failed(motor, command_failed_data_corruption, errorDetails, sizeof(errorDetails));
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
	const uint8_t sentCommandID = get_motor_packet_command_id(motor->activeCommand);
	const uint8_t receivedCommandID = get_motor_packet_command_id(motor->responseBuffer);

	if (sentCommandID != receivedCommandID)
	{
		const uint8_t sentCommandID = get_motor_packet_command_id(motor->activeCommand);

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

			report_command_failed(motor, command_failed_command_id_mismatch, errorDetails, sizeof(errorDetails));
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
		const uint8_t sentCommandID = get_motor_packet_command_id(motor->activeCommand);

		uint8_t *buffer = motor_clear_active_command(motor);
		if (sentCommandID == GET_MOTOR_STATE_COMMAND)
		{
			deref_buffer(buffer);
		}
		else
		{
			uint8_t errorDetails[1] = {state};
			report_command_failed(motor, command_failed_execution_state_not_ok, errorDetails, sizeof(errorDetails));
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
	uint8_t commandID = get_motor_packet_command_id(motor->activeCommand);

	uint8_t dataSize = get_motor_packet_data_size(motor->responseBuffer);
	uint8_t *dataStart = get_motor_response_packet_data(motor->responseBuffer);
	// Parse command data
	switch (commandID)
	{

	case ARM_MOTOR_COMMAND:
		break;
	case DISARM_MOTOR_COMMAND:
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
		break;
	}
	case GET_MOTOR_CONTROL_CONFIG_COMMAND:
		motor->modulationMethod = *dataStart;
		motor->motionMethod = *(dataStart + 1);
		break;
		// case
		// get_pid_metrics_motor_control_command
	case SET_MODULATION_METHOD_MOTOR_COMMAND:
		// Update
		motor->modulationMethod = get_motor_response_packet_command_state(motor->activeCommand);
		break;
	case SET_MOTION_METHOD_MOTOR_COMMAND:
		motor->motionMethod = get_motor_response_packet_command_state(motor->activeCommand);
		break;

	case GET_MOTOR_PID_PARAMETERS_COMMAND: {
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
		report_motor_specific_command(motor, &parameters, sizeof(parameters));
		break;
		// TODO copy to buffer
	}
	case SET_MOTOR_PID_PARAMETERS_COMMAND: {
		uint8_t parameters = 0;
		report_motor_specific_command(motor, &parameters, sizeof(parameters));
		break;
	}
	case START_MEASURING_PID_METRICS_COMMAND: {
		uint8_t parameters = 0;
		report_motor_specific_command(motor, &parameters, sizeof(parameters));
		break;
	}
	case STOP_MEASURING_PID_METRICS_COMMAND: {
		uint8_t parameters = 0;
		report_motor_specific_command(motor, &parameters, sizeof(parameters));
		break;
	}
	case GET_MOTOR_MEASURED_PID_METRICS_COMMAND: {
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
		report_motor_specific_command(motor, &parameters, sizeof(parameters));
		break;
	}
	}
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

	if (motor->activeCommand)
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

			// command_failed_timeout
			// Timeout has occurred
		}

		// Command failed, report it
		uint8_t commandID = get_motor_packet_command_id(motor->activeCommand);
		// Report failed command

		deref_buffer(motor->activeCommand);
		motor->activeCommand = 0;
		motor->responseState = waiting_for_response_keyword;
	}
	else
	{
		if (motor->nextCommand && !dma_channel_is_busy(transmissionChannel))
		{
			motor->activeCommand = motor->nextCommand;
			motor->nextCommand = 0;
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
			motor->activeCommand = buffer;
			motor->nextHeartbeatTime = powman_timer_get_ms() + motor->heartbeatFrequency;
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
	driver->activeCommand = 0;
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
	if (driver->nextCommand)
		return 1;
	return 0;
}

#define MOTOR_HAS_COMMAND_QUEUED_HELPER(MOTOR) \
	if (motor_has_command_queued(MOTOR))       \
		return command_failed_command_already_queued;

#define MOTOR_ALLOCATE_BUFFER_HELPER(BUFFER)  \
	uint8_t *BUFFER = get_available_buffer(); \
	if (!BUFFER)                              \
		return command_failed_buffer_allocation_failed;

// TODO rename to motor_queue_next_command
int send_motor_command(uint8_t identifier, uint8_t *buffer)
{
	if (!motorDrivers[identifier].nextCommand)
	{
		motorDrivers[identifier].nextCommand = buffer;
		return 0;
	}
	return command_failed_command_already_queued;
}

int set_motor_velocities(float *velocity)
{
	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		if (motorDrivers[i].motionMethod != velocity_motor_control_motion_control_method)
			return command_failed_incorrect_motion_mode;
	}

	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		if (motorDrivers[i].nextCommand)
			return command_failed_command_already_queued;
	}

	uint8_t *motorBuffer[MOTOR_COUNT] = {0, 0};

	if (!reserve_buffers(motorBuffer, MOTOR_COUNT))
		return command_failed_buffer_allocation_failed;

	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		fixed_point velocityFixed = float_to_fixed(velocity[i]);

		write_packet(motorBuffer[i], SET_MOTOR_MOTION_TARGET_COMMAND, &velocityFixed, sizeof(velocityFixed));
	}

	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		motorDrivers[i].setPoint = velocity[i];
		motorDrivers[i].nextCommand = motorBuffer[i];
	}
	return command_ok;
}

int send_to_all(uint8_t commandID, void *data, uint8_t size)
{
	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		if (motorDrivers[i].nextCommand)
			return command_failed_command_already_queued;
	}

	uint8_t *motorBuffer[MOTOR_COUNT] = {0, 0};

	if (!reserve_buffers(motorBuffer, MOTOR_COUNT))
		return command_failed_buffer_allocation_failed;

	write_packet(motorBuffer[0], commandID, data, size);
	for (int i = 1; i < MOTOR_COUNT; i++)
	{
		copy_packet(motorBuffer[0], motorBuffer[i]);
	}

	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		motorDrivers[i].nextCommand = motorBuffer[i];
	}
	return command_ok;
}

int arm_motor_command()
{
	return send_to_all(ARM_MOTOR_COMMAND, 0, 0);
}

int disarm_motor_command()
{
	return send_to_all(DISARM_MOTOR_COMMAND, 0, 0);
}

int set_motion_control_method_motor_command(uint8_t motionMethod)
{
	return send_to_all(SET_MOTION_METHOD_MOTOR_COMMAND, &motionMethod, sizeof(motionMethod));
}

int set_modulation_method_motor_command(uint8_t modulationMethod)
{
	return send_to_all(SET_MODULATION_METHOD_MOTOR_COMMAND, &modulationMethod, sizeof(modulationMethod));
}

int get_motor_error(uint8_t motorID)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	write_packet(buffer, GET_MOTOR_ERROR_COMMAND, NULL, 0);
	return command_ok;
}

int get_motor_pid_parameters(uint8_t motorID, feedback_controller_enum_t)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	write_packet(buffer, GET_MOTOR_PID_PARAMETERS_COMMAND, NULL, 0);
	return command_ok;
}

int set_motor_pid_parameters(uint8_t motorID, set_feedback_controller_parameters parameters)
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
	return command_ok;
}

int start_measuring_pid_metrics(uint8_t motorID, pid_metrics_test_arguments parameters)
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
	return command_ok;
}

int stop_measuring_pid_metrics(uint8_t motorID)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	write_packet(buffer, STOP_MEASURING_PID_METRICS_COMMAND, NULL, 0);
	return command_ok;
}

int get_measured_pid_metrics(uint8_t motorID)
{
	motor_driver_t *motor = &motorDrivers[motorID];
	MOTOR_HAS_COMMAND_QUEUED_HELPER(motor)
	MOTOR_ALLOCATE_BUFFER_HELPER(buffer)
	write_packet(buffer, GET_MOTOR_MEASURED_PID_METRICS_COMMAND, NULL, 0);
	return command_ok;
}
