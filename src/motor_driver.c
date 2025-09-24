/*
Motor state tracks
	Motion control method
	Modulation Method

*/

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
#include "uart.h"
#include "usb_common.h"
#include "usb_driver.h"
#include <assert.h>

#include <hardware/structs/interp.h>
#include <pico/types.h>
#include <stdint.h>
#include <string.h>

#define MOTOR_PACKET_SYNCWORD '/'
typedef uint8_t syncword_t;
typedef uint16_t motor_checksum_t;
#define MOTOR_COMMAND_QUEUE 4

#define MOTOR_COMMAND_GROUP (2 << 5)

#define ARM_MOTOR_COMMAND					(MOTOR_COMMAND_GROUP | 0)
#define DISARM_MOTOR_COMMAND				(MOTOR_COMMAND_GROUP | 1)
#define GET_MOTOR_STATE_COMMAND				(MOTOR_COMMAND_GROUP | 2)
#define GET_MOTOR_CONTROL_CONFIG_COMMAND	(MOTOR_COMMAND_GROUP | 3)
#define SET_MODULATION_METHOD_MOTOR_COMMAND (MOTOR_COMMAND_GROUP | 4)
#define SET_MOTION_METHOD_MOTOR_COMMAND		(MOTOR_COMMAND_GROUP | 5)
#define SET_MOTOR_MOTION_TARGET_COMMAND		(MOTOR_COMMAND_GROUP | 6)

typedef struct motor_packet_header
{
	syncword_t syncword;
	uint8_t size;
	uint8_t commandId;
} motor_packet_header_t;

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

// #define RECEIVING_BUFFER_SIZE

uint8_t *copy_packet(uint8_t *buffer)
{
}

typedef struct motor_state
{
	uint8_t state;

	float current;
	float voltage;
	int32_t odometry;
} motor_state;

typedef enum response_state
{
	waiting_for_response_keyword,
	waiting_for_response_size,
	waiting_for_response_data,
	response_received,

} response_state_t;

typedef struct motor_driver
{
	// struct uart_instance *uart_inst_t;
	struct uart_instance *uartInstance;

	int transmissionDmaChannel;
	int receivingDmaChannel;

	// velocity_packet_t velocity;
	struct fifo_buffer commandQueue;

	uint64_t timeoutTime;
	uint8_t *activeCommand;
	uint8_t *nextCommand;

	

	response_state_t responseState;
	uint8_t *responseBuffer;

	uint64_t nextHeartbeatTime;
	uint32_t heartbeatFrequency;
	motor_state motorState;
	uint8_t protextion[8];
} motor_driver_t;

#define MOTOR_COUNT 2

struct motor_driver motorDrivers[MOTOR_COUNT];

uint8_t get_motor_packet_data_size(uint8_t *ptr)
{
	motor_packet_header_t *packetHeader = (motor_packet_header_t *)ptr;

	return packetHeader->size;
}

uint8_t get_motor_packet_total_size(uint8_t *ptr)
{
	const uint8_t dataSize = get_motor_packet_data_size(ptr);

	// Syncword + size
	const uint8_t headerSize = 2;
	return dataSize + headerSize + sizeof(motor_checksum_t);
}

uint8_t get_motor_packet_command_id(uint8_t *ptr)
{
	motor_packet_header_t *packetHeader = (motor_packet_header_t *)ptr;
	return packetHeader->commandId;
}

uint16_t get_motor_packet_checksum(uint8_t *ptr)
{
	uint8_t dataSize = get_motor_packet_data_size(ptr);
	uint8_t *crcPtr = ptr + dataSize + 2;
	return *((uint16_t *)(crcPtr));
}

uint8_t get_motor_response_packet_command_state(uint8_t *ptr)
{
	uint8_t *statusPtr = sizeof(motor_packet_header_t) + ptr;
	return *statusPtr;
}

uint8_t *get_motor_response_packet_data(uint8_t *ptr)
{
	return sizeof(motor_packet_header_t) + ptr + 1;
}

#pragma pack(1)

typedef struct motor_state_gd32_native
{
	uint8_t state;
	
	fixed_point current;
	fixed_point voltage;
	int32_t odometry;
} motor_state_gd32_native;

#pragma pack()


uint32_t packetErrorCOunt = 0;
void motor_communication_task(motor_driver_t *motor)
{
	uint64_t time = powman_timer_get_ms();

	int transmissionChannel = motor->transmissionDmaChannel;

	if (motor->activeCommand)
	{
		if (motor->responseState == response_received)
		{
			uint8_t dataSize = get_motor_packet_data_size(motor->responseBuffer)+2;
			uint16_t checksum = compute_crc_checksum(motor->responseBuffer, dataSize);

			uint16_t packetCheckSum = get_motor_packet_checksum(motor->responseBuffer);
			// if (checksum == packetCheckSum)
			{
				uint8_t commandID = get_motor_packet_command_id(motor->activeCommand);
				if (commandID != get_motor_packet_command_id(motor->responseBuffer))
				{
					//Command mismatch error
					packetErrorCOunt++;
				}
				else
				{
					uint8_t state = get_motor_response_packet_command_state(motor->responseBuffer);
					if(state != 0)
					{
						//Packet failed to execute error
						packetErrorCOunt++;
					}
					else
					{
						uint8_t dataSize = get_motor_packet_data_size(motor->responseBuffer);
						uint8_t* dataStart = get_motor_response_packet_data(motor->responseBuffer);
						//Parse command data
						switch (commandID)
						{
						// Commands that will return extra data
							case GET_MOTOR_STATE_COMMAND:
							{
								motor_state_gd32_native* nativeMotorState = (motor_state_gd32_native*)dataStart;
								// motor->motorState = nativeMotorState->state;
								motor->motorState.state = nativeMotorState->state;
								motor->motorState.current = fixed_to_float(nativeMotorState->current);
								motor->motorState.voltage = fixed_to_float(nativeMotorState->voltage);
								motor->motorState.odometry = nativeMotorState->odometry;
							
								break;
							}
							case GET_MOTOR_CONTROL_CONFIG_COMMAND:
								break;
							// case 
							// get_motor_status_motor_control_command
							// get_motor_control_state_motor_control_command
							// get_pid_metrics_motor_control_command
						}
					}
				}

				// TODO parse commands
			}
			// else
			// {
			// 	// Command bad resport
			// 	packetErrorCOunt++;
			// }
		}
		// Check if we are still waiting for command response
		else if (time < motor->timeoutTime)
			return;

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
		}
		else
		{
			//No need to spam heartbeats
			if(time < motor->nextHeartbeatTime)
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
		}

		uint8_t packetSize = get_motor_packet_total_size(motor->activeCommand);
		// Start dma transfer
		dma_channel_transfer_from_buffer_now(motor->transmissionDmaChannel, motor->activeCommand, packetSize);
		*motor->responseBuffer = 0;
		motor->responseState = waiting_for_response_keyword;
		dma_channel_transfer_to_buffer_now(motor->receivingDmaChannel, motor->responseBuffer, 1);
		motor->timeoutTime = powman_timer_get_ms() + 50;
	}
}

void motor_communication_response_callback(void *userData)
{
	motor_driver_t *driver = (motor_driver_t *)userData;
	dma_channel_hw_t *hw = dma_channel_hw_addr(driver->receivingDmaChannel);
	switch (driver->responseState)
	{
	case waiting_for_response_keyword: {
		if (*(driver->responseBuffer) != MOTOR_PACKET_SYNCWORD)
		{
			dma_channel_transfer_to_buffer_now(driver->receivingDmaChannel, driver->responseBuffer, 1);
			return;
		}

		driver->responseState = waiting_for_response_size;
		hw->al1_transfer_count_trig = 1;
		break;
	}

	case waiting_for_response_size: {
		uint8_t packetData = get_motor_packet_data_size(driver->responseBuffer);

		hw->al1_transfer_count_trig = packetData + sizeof(motor_checksum_t);
		driver->responseState = waiting_for_response_data;
		break;
	}
	case waiting_for_response_data: {
		driver->responseState = response_received;

		break;
	}
	case response_received:
		// nothing should happen
		break;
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

void init_motor_dma_reception_channel(motor_driver_t *driver)
{
	uart_hw_t *uartHardware = uart_get_hardware(driver->uartInstance);

	driver->responseBuffer = get_available_buffer();
	dma_channel_config_helper_t dmaConfig =
		{
			.transferSize = DMA_SIZE_8,
			.readAddressTransformation = dma_address_fixed,
			.writeAddressTransformation = dma_address_increment,
			.ringSize = 0,
			.ringTarget = DMA_RING_READ,
			.chainToTarget = driver->receivingDmaChannel,
			.treqSelect = uart_get_data_transfer_request_number(driver->uartInstance, UART_DREQ_RECEPTION),
			.byteSwap = false,
			.sniffEnable = false,
			.enabled = true,

		};

	dma_channel_config transferRegisterConfig = dma_get_register_config(&dmaConfig);

	dma_channel_configure(driver->receivingDmaChannel,
						  &transferRegisterConfig,
						  0,
						  &uartHardware->dr,
						  sizeof(motor_packet_header_t) - sizeof(syncword_t),
						  false);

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
}

const uart_driver_t uartDriverMotorDriver =
	{
		.syncword = MOTOR_PACKET_SYNCWORD,
		.addressMatchCallback = uart_address_match_motor_driver_callback,
		.receptionError = uart_reception_error_motor_driver_callback};

void init_motor(motor_driver_t *driver, struct uart_instance *uartInstance)
{
	// TODO init communication protocol
	driver->uartInstance = uartInstance;
	driver->transmissionDmaChannel = dma_claim_unused_channel(true);
	driver->receivingDmaChannel = dma_claim_unused_channel(true);
	driver->activeCommand = 0;
	driver->heartbeatFrequency = 100;
	// heart_beat heartBeat =
	// 	{
	// 		100,
	// 		powman_timer_get_ms() + 100};

	// driver->heartbeat = heartBeat;

	init_motor_dma_transmission_channel(driver);
	init_motor_dma_reception_channel(driver);

	uart_set_driver(uartInstance, &uartDriverMotorDriver, driver);
	uart_enable_address_match(driver->uartInstance);
}

// TODO init
void motor_driver_init()
{
	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		init_motor(motorDrivers + i, get_uart_instance(i));
	}
}

int send_motor_command(uint8_t identifier, uint8_t *buffer)
{
	if (!motorDrivers[identifier].nextCommand)
	{
		motorDrivers[identifier].nextCommand = buffer;
		return 0;
	}
	return -1;
}

int set_motor_velocity(uint8_t identifier, float velocity)
{
	fixed_point velocityFixed = float_to_fixed(velocity);

	// uint8_t *buffer = write_packet(SET_MOTOR_MOTION_TARGET_COMMAND, &velocityFixed, sizeof(velocityFixed));
	// // TODO setup
	// if (buffer)
	// 	return send_motor_command(identifier, buffer);

	// return -2;
}

int arm_motor_command()
{
	// uint8_t
	// int motorResponse1 = send_motor_command(0, write_packet(ARM_MOTOR_COMMAND, 0, 0));
	// int motorResponse2 = send_motor_command(1, write_packet(ARM_MOTOR_COMMAND, 0, 0));

	// // TODO setup
	// if (motorResponse1 == 0 && motorResponse2 == 0)
	// 	return 0;

	return -2;
}

int disarm_motor_command()
{
	// TODO setup
	// int motorResponse1 = send_motor_command(0, write_packet(DISARM_MOTOR_COMMAND, 0, 0));
	// int motorResponse2 = send_motor_command(0, write_packet(DISARM_MOTOR_COMMAND, 0, 0));
	// if (motorResponse1 == 0 && motorResponse2 == 0)
	// 	return 0;

	return -2;
}

int set_motion_control_method_motor_command(uint8_t motionMethod)
{

	// int motorResponse1 = send_motor_command(0, write_packet(SET_MOTION_METHOD_MOTOR_COMMAND, &motionMethod, sizeof(motionMethod)));
	// int motorResponse2 = send_motor_command(0, write_packet(SET_MOTION_METHOD_MOTOR_COMMAND, &motionMethod, sizeof(motionMethod)));
	// if (motorResponse1 == 0 && motorResponse2 == 0)
	// 	return 0;

	// return -2;
}

int set_modulation_method_motor_command(uint8_t modulationMethod)
{
	// int motorResponse1 = send_motor_command(0, write_packet(SET_MODULATION_METHOD_MOTOR_COMMAND, &modulationMethod, sizeof(modulationMethod)));
	// int motorResponse2 = send_motor_command(0, write_packet(SET_MODULATION_METHOD_MOTOR_COMMAND, &modulationMethod, sizeof(modulationMethod)));
	// if (motorResponse1 == 0 && motorResponse2 == 0)
	// 	return 0;

	// return -2;
}