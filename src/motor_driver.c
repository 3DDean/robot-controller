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

#include "robot_hardware/motion_interface.h"
#include "robot_hardware/motor_interface.h"

#define MOTOR_HEADER_SIZE		2
#define MAX_MOTOR_RESPONSE_SIZE (MOTOR_RECEIVING_BUFFER_SIZE - MOTOR_HEADER_SIZE)

// Motor Firmware commands

#define MOTOR_ARM_STATE_MASK 0x1

#pragma pack(1)

typedef struct motion_config_packed motion_config_packet_t;

union motor_response_structures {
	motion_control_config motionConfig;

	set_feedback_controller_parameters getMotorPid;

	pid_performance_metrics_packed getPidPreformanceMetrics;
	motor_state_packed motorState;
	communication_timeout_config_packed_t motorTimeoutConfig;
	uint8_t data[64 - sizeof(command_result_buffer_t)];
};

typedef union motor_response_structures motor_response_structures_t;

#pragma pack()

uint32_t loopCount;
uint32_t packetErrorCOunt = 0;

// Assumes buffer is good
void write_packet(uint8_t *buffer, uint8_t commandID, const void *const data, uint8_t size)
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
	uint8_t size = get_motor_packet_total_size((motor_command_packet_t *)src);
	memcpy(dst, src, size);
}

// motor_command_t functions
motor_command_t init_motor_command(uint8_t *buffer, motor_command_callback_func callback, void *userPtr, uint32_t userData, uint64_t timeout)
{
	motor_command_t command =
		{
			.buffer = (motor_command_packet_t *)buffer,
			.timeout = timeout,
			.callback = callback,
			.userData = userData,
			.userPtr = userPtr};

	return command;
}

uint8_t *motor_zero_out_command(motor_command_t *command)
{
	uint8_t *buffer = (uint8_t *)command->buffer;
	command->buffer = 0;
	command->timeout = 0;

	return buffer;
}

void motor_transfer_complete_callback(void *userData)
{
	motor_driver_t *driver = (motor_driver_t *)userData;
	driver->syncwordTimeout = powman_timer_get_ms() + driver->timeoutConfig->syncwordTimeout + driver->activeCommand.timeout;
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

	enable_dma_interrupt_request(driver->transmissionDmaChannel, motor_transfer_complete_callback, driver);
}

void init_motor_dma_reception_channel(motor_driver_t *driver, uint8_t *receivingBuffer)
{
	// TODO check if receiving buffer is memory aligined
	uart_hw_t *uartHardware = uart_get_hardware(driver->uartInstance);

	driver->receivingBuffer = receivingBuffer;

	dma_channel_config transferRegisterConfig = dma_channel_get_default_config(driver->receivingDmaChannel);

	channel_config_set_transfer_data_size(&transferRegisterConfig, DMA_SIZE_8);

	channel_config_set_read_increment(&transferRegisterConfig, false);

	channel_config_set_write_increment(&transferRegisterConfig, true);

	channel_config_set_ring(&transferRegisterConfig, true, 6);

	channel_config_set_dreq(&transferRegisterConfig, uart_get_data_transfer_request_number(driver->uartInstance, UART_DREQ_RECEPTION));

	// 134217728
	dma_channel_configure(driver->receivingDmaChannel,
						  &transferRegisterConfig,
						  receivingBuffer,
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
	motor_driver_t *driver = (motor_driver_t *)userData;

	switch (errorType)
	{
	case uart_receiver_timeout:
		break;
	case uart_framing_error:
		driver->responseError = 1;
		break;
	case uart_parity_error:
		driver->responseError = 1;
		break;
	}
}

const uart_driver_t uartDriverMotorDriver =
	{
		.syncword = MOTOR_PACKET_SYNCWORD,
		.addressMatchCallback = uart_address_match_motor_driver_callback,
		.receptionError = uart_reception_error_motor_driver_callback};

void init_motor(motor_driver_t *driver,
				motor_init_parameters_t *parameters,
				motor_heartbeat_config_t *heartbeatConfig,
				command_timeout_config_t *timeoutConfig,
				motor_event_callback_t eventCallback,
				void *eventUserData)
{
	// TODO init communication protocol
	driver->uartInstance = parameters->uartInstance;
	driver->transmissionDmaChannel = dma_claim_unused_channel(true);
	driver->receivingDmaChannel = dma_claim_unused_channel(true);
	driver->activeCommand.buffer = 0;
	driver->activeCommand.timeout = 0;
	driver->retryCount = 0;
	driver->heartbeatConfig = heartbeatConfig;
	driver->timeoutConfig = timeoutConfig;
	driver->eventCallback = eventCallback;
	driver->eventUserData = eventUserData;

	init_motor_dma_transmission_channel(driver);
	init_motor_dma_reception_channel(driver, parameters->receivingBuffer);

	uart_set_driver(parameters->uartInstance, &uartDriverMotorDriver, driver);
	uart_enable_address_match(driver->uartInstance);
}

void motor_event_callback(motor_driver_t *motor, motor_event_enum event)
{
	motor->eventCallback(motor, event, motor->eventUserData);
}

void motor_heartbeat_callback(command_result_buffer_t *commandState, uint32_t size, void *userPtr, uint32_t userData)
{
	motor_driver_t *motor = (motor_driver_t *)userPtr;

	assert(commandState->command == GET_MOTOR_STATE_COMMAND);

	// Check command status
	if (commandState->state == command_ok)
	{
		motor_state_packed *motorState = (motor_state_packed *)commandState->args;

		motor->motorState.isArmed = motorState->isArmed;
		motor->motorState.disarmReason = motorState->disarmReason;
		motor->motorState.current = motorState->current;
		motor->motorState.voltage = motorState->voltage;
		motor->motorState.odometry = motorState->odometry;

		if (motor->failedHeartbeats != 0)
		{
			motor->failedHeartbeats = 0;
		}

		// Motor has restarted and needs to be reinitialized
		if (motor->motorState.disarmReason == 0)
		{
			motor_event_callback(motor, motor_arm_lock_active);
		}
	}
	else
	{
		++motor->failedHeartbeats;
		// Might not be the worst idea to track
		if (motor->failedHeartbeats % motor->heartbeatConfig->retries == 0)
		{
			const motor_event_enum timeoutEvent = (motor->failedHeartbeats == motor->heartbeatConfig->retries) ? connection_lost_event : connection_lost_repeat_event;
			motor_event_callback(motor, timeoutEvent);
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
void queue_motor_command(motor_driver_t *driver, uint8_t *buffer, uint64_t timeout, motor_command_callback_func callback, void *userPtr, uint32_t userData)
{
	driver->nextCommand = init_motor_command(buffer, callback, userPtr, userData, timeout);
}

uint8_t read_receiving(motor_driver_t *motor, uint32_t offset)
{
	// assert(offset < 32);
	return motor->receivingBuffer[offset];
}

void motor_transfer_active_command(motor_driver_t *motor)
{
	uint8_t packetSize = get_motor_packet_total_size(motor->activeCommand.buffer);
	// Start dma transfer
	dma_channel_transfer_from_buffer_now(motor->transmissionDmaChannel, motor->activeCommand.buffer, packetSize);
	motor->responseState = waiting_for_response_keyword;
	motor->responseError = 0;
}

int motor_resend_active_command(motor_driver_t *motor)
{
	if (motor->retryCount != 0)
	{
		motor->responseError = 0;
		--motor->retryCount;
		motor_transfer_active_command(motor);
		return 1;
	}
	return 0;
}

uint8_t *motor_command_clear_buffer(motor_command_t *command)
{
	uint8_t *buffer = (uint8_t *)command->buffer;
	command->buffer = NULL;
	return buffer;
}

void motor_response_finished(motor_driver_t *const driver, uint8_t state, void *args, uint32_t size)
{
	// TODO add check for argument size, that would require a response state lookup and then a command response size

	assert(size < BUFFER_MAX_SIZE - MOTOR_RESPONSE_HEADER_SIZE);

	uint8_t nativeCommand = driver->activeCommand.buffer->commandId;

	command_result_buffer_t *response = (command_result_buffer_t *)motor_command_clear_buffer(&driver->activeCommand);

	response->command = nativeCommand;
	response->state = state;
	response->argSize = size;

	if (size != 0)
	{
		memcpy(response->args, args, size);
	}

	driver->activeCommand.callback(response, size + MOTOR_RESPONSE_HEADER_SIZE, driver->activeCommand.userPtr, driver->activeCommand.userData);
}

void write_response_data(motor_driver_t *const motor, const uint8_t character)
{
	assert(motor->responseHead < motor->responseBuffer + 64);

	*motor->responseHead = character;
	motor->responseHead++;
}

// TODO reimplment
void read_buffer(motor_driver_t *const motor)
{
	uint8_t index = dma_channel_hw_addr(motor->receivingDmaChannel)->transfer_count;

	int16_t amountRead = (motor->lastIndex - index) & 63;

	uint8_t offset = (128 - motor->lastIndex) & 63;

	for (uint32_t i = 0; i < amountRead; i++)
	{
		uint8_t readChar = read_receiving(motor, offset + i);
		// TODO loop through and add copy data
		switch (motor->responseState)
		{
		case waiting_for_response_keyword:
			if (readChar == MOTOR_PACKET_SYNCWORD)
			{
				motor->responseHead = motor->responseBuffer;

				write_response_data(motor, readChar);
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
			write_response_data(motor, readChar);

			motor->responseState = waiting_for_response_data;
		}
		break;
		case waiting_for_response_data: {
			write_response_data(motor, readChar);

			assert(motor->readRemaining < 64);
			motor->readRemaining--;

			if (motor->readRemaining == 0)
			{
				motor->responseState = response_received;
				motor->lastIndex = index;
				return;
			}
		}
		break;

		case response_received:
			break;
		}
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
	const uint8_t dataSize = get_motor_packet_data_size((motor_command_packet_t *)motor->responseBuffer) + 2;

	const uint16_t calculatedChecksum = compute_crc_checksum(motor->responseBuffer, dataSize);
	const uint16_t packetCheckSum = get_motor_packet_checksum((motor_command_packet_t *)motor->responseBuffer);

	if (calculatedChecksum != packetCheckSum || motor->responseError == 1)
	{
		const uint8_t sentCommandID = motor->activeCommand.buffer->commandId;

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
	const uint8_t sentCommandID = motor->activeCommand.buffer->commandId;
	const uint8_t receivedCommandID = get_motor_packet_command_id((motor_command_packet_t *)motor->responseBuffer);

	if (sentCommandID != receivedCommandID)
	{
		if (receivedCommandID == MOTOR_UNKNOWN_COMMAND_GROUP)
		{
			motor_response_packet_t *packet = (motor_response_packet_t *)motor->responseBuffer;

			if (packet->result == (uint8_t)-5)
			{
				if (!motor_resend_active_command(motor))
				{
					// TODO return command
					motor_response_finished(motor, command_failed_motor_checksum_check_failed, &packet->commandId, packet->size);
				}
			}
			else
			{
				motor_response_finished(motor, command_failed_motor_responded_unknown_command, &packet->commandId, packet->size);
			}
		}
		else
		{
			motor->responseState = waiting_for_response_keyword;

			packetErrorCOunt++;
		}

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
	const uint8_t state = get_motor_response_packet_command_state((motor_response_packet_t *)motor->responseBuffer);
	if (state != 0)
	{
		motor_response_packet_t *packet = (motor_response_packet_t *)motor->responseBuffer;

		motor_response_finished(motor, command_failed_execution_state_not_ok, &packet->commandId, packet->size);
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
	uint8_t commandID = motor->activeCommand.buffer->commandId;

	uint8_t dataSize = get_motor_packet_data_size((motor_command_packet_t *)motor->responseBuffer);
	uint8_t *dataStart = get_motor_response_packet_data((motor_response_packet_t *)motor->responseBuffer);

	motor_response_structures_t response;

	uint8_t argumentSize = 0;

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
		argumentSize += sizeof(motion_control_config);
		break;

	case SET_MODULATION_METHOD_MOTOR_COMMAND:
		// response.command = SET_MODULATION_METHOD_MOTOR_USB;
		// Update
		motor->modulationMethod = motor->activeCommand.buffer->args[0];
		break;
	case SET_MOTION_METHOD_MOTOR_COMMAND:
		// response.command = SET_MOTION_CONTROL_METHOD_COMMAND_USB;
		motor->motionMethod = motor->activeCommand.buffer->args[0];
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
		communication_timeout_config_packed_t *config = (communication_timeout_config_packed_t *)dataStart;
		response.motorTimeoutConfig = *config;
		argumentSize += sizeof(communication_timeout_config_packed_t);
		break;
	}
	case SET_MOTOR_TIMEOUT_CONFIG: {
		break;
	}
	case SET_MOTOR_MOTION_TARGET_COMMAND: {
		fixed_point value = 0;
		memcpy(&value, motor->activeCommand.buffer->args, sizeof(value));
		float setpoint = fixed_to_float(value);
		motor->setPointChange = motor->setPoint - setpoint;
		motor->setPoint = setpoint;
		break;
	}
	default:
		// This should be safe to do because response size is clamped in data read function
		memcpy(response.data, dataStart, dataSize);
		argumentSize = dataSize;
		break;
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
		else
		{
			// This could have some issues due to an potential issues between read_buffer
			// time and this call. The way to fix this is by having this be called and stored
			// in read_buffer
			const uint64_t currentTime = powman_timer_get_ms();

			if (motor->responseState == waiting_for_response_keyword)
			{
				// Check if we have started to receive a response withing expected time
				if (motor->syncwordTimeout < currentTime)
				{
					if (!motor_resend_active_command(motor))
					{
						motor_response_finished(motor, command_failed_timeout_no_syncword, NULL, 0);
					}
					else
					{
						// Grab current time as an interrupt could cause issues
						motor->syncwordTimeout = powman_timer_get_ms() + motor->timeoutConfig->syncwordTimeout;
					}

					return;
				}
			}

			if (motor->timeoutTime < currentTime)
			{
				motor_response_finished(motor, command_failed_timeout, NULL, 0);
			}
			else
			{
				return;
			}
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
			motor->retryCount = motor->timeoutConfig->maxRetryCount;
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

			motor->nextHeartbeatTime = time + motor->heartbeatConfig->periodMS;
			motor->activeCommand = init_motor_command(buffer, motor_heartbeat_callback, motor, 0, motor->heartbeatConfig->timeoutMS);
			motor->retryCount = 1;
			loopCount = 0;
		}

		motor_transfer_active_command(motor);

		motor->timeoutTime = powman_timer_get_ms() + motor->timeoutConfig->timeoutDuration + motor->activeCommand.timeout;
		motor->syncwordTimeout = motor->timeoutTime;
	}
}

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
		return sizeof(motor_control_modulation_method_t);
	case SET_MOTION_METHOD_MOTOR_COMMAND:
		return sizeof(motor_control_motion_control_method_t);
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
	return 0;
}
