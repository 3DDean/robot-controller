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
#include <assert.h>
#include <hardware/structs/interp.h>
#include <pico/types.h>
#include <stdint.h>
#include <string.h>
#include "usb_common.h"
#include "usb_driver.h"

#define MOTOR_PACKET_SYNCWORD '/'
typedef uint8_t syncword_t;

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

uint8_t *write_packet(uint8_t commandID, void *data, uint8_t size)
{
	motor_packet_header_t header =
		{
			.syncword = MOTOR_PACKET_SYNCWORD,
			.size = 1 + size,
			.commandId = commandID,
		};

	uint8_t *buffer = get_available_buffer();
	if (!buffer)
		return 0;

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

	return buffer;
}

typedef uint16_t motor_packet_checksum_t;

typedef struct command_packet
{
	uint16_t size;
	void *data;
} command_packet_t;

typedef struct heart_beat
{
	uint32_t frequency;
	uint64_t next;
} heart_beat;

typedef struct motor_state
{
	uint8_t state;

	float current;
	float voltage;
	int32_t odometry;
} motor_state;

typedef struct motor_driver
{
	// struct uart_instance *uart_inst_t;
	struct uart_instance *uartInstance;

	int transmissionDmaChannel;
	int receivingDmaChannel;

	// velocity_packet_t velocity;
	struct fifo_buffer commandQueue;

	uint8_t *commandBuffer[MOTOR_COMMAND_QUEUE];
	uint8_t *activeCommand;

	uint8_t *activeReceivingBuffer;
	uint8_t *lastResponseBuffer;

	motor_state motorState;

	heart_beat heartbeat;
} motor_driver_t;

#define MOTOR_COUNT 2

struct motor_driver motorDrivers[MOTOR_COUNT] =
	{
		{.commandQueue = {
			 0, 0,
			 MOTOR_COMMAND_QUEUE,
			 sizeof(motorDrivers[0].commandBuffer[0]),
			 (uint8_t *)&motorDrivers[0].commandBuffer}},
		{.commandQueue = {0, 0, MOTOR_COMMAND_QUEUE, sizeof(motorDrivers[1].commandBuffer[0]), (uint8_t *)&motorDrivers[1].commandBuffer}}};

void motor_communication_task(motor_driver_t *motor)
{
	uint64_t time = powman_timer_get_ms();

	int transmissionChannel = motor->transmissionDmaChannel;

	if (!dma_channel_is_busy(transmissionChannel))
	{
		if (motor->activeCommand)
		{
			uint8_t motorSize =	((motor_packet_header_t *)motor->activeCommand)->size + 4;
			dma_channel_transfer_from_buffer_now(transmissionChannel, motor->activeCommand, motorSize);
		}
		else if (fifo_has_data(&motor->commandQueue))
		{
			uint8_t *data;
			FIFO_READ(motor->commandQueue, data)

			dma_channel_transfer_from_buffer_now(transmissionChannel, data, ((motor_packet_header_t *)data)->size + 4);
			motor->activeCommand = data;
		}

		if (motor->heartbeat.next > time)
		{
			// dma_channel_transfer_from_buffer_now(transmissionChannel, motor->heartbeat.packet.data, motor->heartbeat.packet.size);
			if (fifo_space_available(&motor->commandQueue))
			{
				uint8_t *packet = write_packet(GET_MOTOR_STATE_COMMAND, NULL, 0);
				if (packet)
					FIFO_WRITE(motor->commandQueue, packet);
				motor->heartbeat.next = time + motor->heartbeat.frequency;
			}
		}
	}
}

void motor_communication_response_callback(void *userData)
{
	motor_driver_t *driver = (motor_driver_t *)userData;

	if (*driver->activeReceivingBuffer != MOTOR_PACKET_SYNCWORD)
	{
		motor_packet_header_t *packetHeader = (motor_packet_header_t *)driver->activeReceivingBuffer;
		// We have received the header and can now set the dma copy buffer appropriately
		packetHeader->syncword = MOTOR_PACKET_SYNCWORD;

		dma_channel_set_trans_count(driver->receivingDmaChannel, packetHeader->size + sizeof(motor_packet_checksum_t), true);
	}
	else
	{
		motor_packet_header_t *packetHeader = (motor_packet_header_t *)driver->activeReceivingBuffer;
		uint8_t crcLocation = packetHeader->size + 2;

		uint32_t checksum = compute_crc_checksum((uint8_t *)packetHeader, crcLocation);
		uint16_t receivedChecksum = *(driver->activeReceivingBuffer + crcLocation);
		if (receivedChecksum == (uint16_t)checksum)
		{
			// Check if
			if (packetHeader->commandId ==
				((motor_packet_header_t *)driver->activeCommand)->commandId)
			{
				uint8_t *dataOffset = driver->activeReceivingBuffer + sizeof(motor_packet_header_t) + 1;

				// Response is correct, process the command
				uint8_t status = *(driver->activeReceivingBuffer + sizeof(motor_packet_header_t));
				if (status == 0)
				{
					switch (packetHeader->commandId)
					{
					case GET_MOTOR_STATE_COMMAND: {
						motor_state state = {
							*dataOffset,
							fixed_to_float(*(dataOffset + 1)),
							fixed_to_float(*(dataOffset + 5)),
							*(dataOffset + 9)};

						driver->motorState = state;
						break;
					}
					case GET_MOTOR_CONTROL_CONFIG_COMMAND:
						break;
					default:

						break;
					}
					uint8_t* buffer = driver->activeCommand;
					*buffer = 0;
					submit_usb_buffer(SYSTEM_RESPONSE_ENDPOINT_ADDRESS, buffer, 1);

				}
				else
				{
					// report command error
				}

			
				// deref_buffer();
				// submit_usb_buffer(SYSTEM_RESPONSE_ENDPOINT_ADDRESS, 
				// 	driver->activeReceivingBuffer 
				
				// );
				driver->activeCommand = 0;
			}
			else
			{
				// Command mismatch report it
			}
			// deref_buffer();
		}
		else
		{
			// Report crc mismatch and resend command
		}
		// Acquire new bus and set rxWrite address to it
		// Enable uart rx interrupt
		// uint8_t *buffer = get_available_buffer();
		*(driver->activeReceivingBuffer) = 0;

		// todo
		dma_channel_set_write_addr(driver->receivingDmaChannel, driver->activeReceivingBuffer + 1, false);
		uart_enable_address_match(driver->uartInstance);

		// Command complete
		//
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

	driver->activeReceivingBuffer = get_available_buffer();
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
						  driver->activeReceivingBuffer + 1,
						  &uartHardware->dr,
						  sizeof(motor_packet_header_t) - sizeof(syncword_t),
						  false);

	enable_dma_interrupt_request(driver->receivingDmaChannel, motor_communication_response_callback, driver);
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

	heart_beat heartBeat =
		{
			100,
			powman_timer_get_ms() + 100};

	driver->heartbeat = heartBeat;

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
	if (fifo_space_available(&motorDrivers[identifier].commandQueue))
	{
		FIFO_WRITE(motorDrivers[identifier].commandQueue, buffer)
		return 0;
	}

	return -1;
}

int set_motor_velocity(uint8_t identifier, float velocity)
{
	fixed_point velocityFixed = float_to_fixed(velocity);

	uint8_t *buffer = write_packet(SET_MOTOR_MOTION_TARGET_COMMAND, &velocityFixed, sizeof(velocityFixed));
	// TODO setup
	if (buffer)
		return send_motor_command(identifier, buffer);

	return -2;
}


int arm_motor_command()
{
	int motorResponse1 = send_motor_command(0, write_packet(ARM_MOTOR_COMMAND, 0, 0));
	int motorResponse2 = send_motor_command(1, write_packet(ARM_MOTOR_COMMAND, 0, 0));

	// TODO setup
	if (motorResponse1 == 0 && motorResponse2 == 0)
		return 0;

	return -2;
}

int disarm_motor_command()
{
	// TODO setup
	int motorResponse1 = send_motor_command(0, write_packet(DISARM_MOTOR_COMMAND, 0, 0));
	int motorResponse2 = send_motor_command(0, write_packet(DISARM_MOTOR_COMMAND, 0, 0));
	if (motorResponse1 == 0 && motorResponse2 == 0)
		return 0;

	return -2;
}

int set_motion_control_method_motor_command(uint8_t motionMethod)
{

	int motorResponse1 = send_motor_command(0, write_packet(SET_MOTION_METHOD_MOTOR_COMMAND, &motionMethod, sizeof(motionMethod)));
	int motorResponse2 = send_motor_command(0, write_packet(SET_MOTION_METHOD_MOTOR_COMMAND, &motionMethod, sizeof(motionMethod)));
	if (motorResponse1 == 0 && motorResponse2 == 0)
		return 0;

	return -2;
}

int set_modulation_method_motor_command(uint8_t modulationMethod)
{
	int motorResponse1 = send_motor_command(0, write_packet(SET_MODULATION_METHOD_MOTOR_COMMAND, &modulationMethod, sizeof(modulationMethod)));
	int motorResponse2 = send_motor_command(0, write_packet(SET_MODULATION_METHOD_MOTOR_COMMAND, &modulationMethod, sizeof(modulationMethod)));
	if (motorResponse1 == 0 && motorResponse2 == 0)
		return 0;

	return -2;
}