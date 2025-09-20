/*
Motor state tracks
	Motion control method
	Modulation Method

*/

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
#include <stdint.h>
#include <string.h>

#define MOTOR_PACKET_SYNCWORD '/'
typedef uint8_t syncword_t;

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

// #define TRANSMISSION_DATA_SIZE 64
// #define TRANSMISSION_DATA_INDEX_MASK (TRANSMISSION_DATA_SIZE - 1)

// #define TRANSMISSION_QUEUE_SIZE 8
// #define TRANSMISSION_QUEUE_MASK (TRANSMISSION_QUEUE_SIZE - 1)

typedef struct command_packet
{
	uint16_t size;
	void *data;
} command_packet_t;

typedef struct heart_beat
{
	command_packet_t packet;
	uint32_t frequency;
	uint64_t next;
} heart_beat;

typedef struct velocity_packet
{
	uint8_t syncword;
	uint size;
	uint8_t commandID;
	int32_t value;
	uint16_t checksum;
	// uint32_t
	// fixed_point test;
} velocity_packet_t;

typedef struct motor_driver
{
	// struct uart_instance *uart_inst_t;
	struct uart_instance *uartInstance;

	command_packet_t nextCommand;

	int transmissionDmaChannel;
	int receivingDmaChannel;

	velocity_packet_t velocity;

	uint8_t *activeReceivingBuffer;

	uint8_t *lastResponseBuffer;

	heart_beat heartbeat;
} motor_driver_t;

#define MOTOR_COUNT 2
uint8_t armMotor[5];

uint8_t keepAlivePacket[5];

struct motor_driver motorDrivers[MOTOR_COUNT];

void motor_communication_task(motor_driver_t *motor)
{
	uint64_t time = powman_timer_get_ms();

	int transmissionChannel = motor->transmissionDmaChannel;

	if (!dma_channel_is_busy(transmissionChannel))
	{
		if (motor->nextCommand.size)
		{
			dma_channel_transfer_from_buffer_now(transmissionChannel, motor->nextCommand.data, motor->nextCommand.size);
		}
		else if (motor->heartbeat.next > time)
		{
			dma_channel_transfer_from_buffer_now(transmissionChannel, motor->heartbeat.packet.data, motor->heartbeat.packet.size);

			motor->heartbeat.next = time + motor->heartbeat.frequency;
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

		dma_channel_set_trans_count(driver->receivingDmaChannel, packetHeader->syncword + sizeof(motor_packet_checksum_t), true);
	}
	else
	{
		// Acquire new bus and set rxWrite address to it
		// Enable uart rx interrupt
		uint8_t *buffer = get_available_buffer();
		*buffer = 0;

		// todo
		dma_channel_set_write_addr(driver->receivingDmaChannel, buffer + 1, false);
		uart_enable_address_match(driver->uartInstance);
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

	const dma_channel_config_helper_t dmaConfig =
		{
			.transferSize = DMA_SIZE_8,
			.readAddressTransformation = dma_address_increment,
			.writeAddressTransformation = dma_address_fixed,
			.ringSize = 6,
			.ringTarget = DMA_RING_READ,
			.chainToTarget = driver->transmissionDmaChannel,
			.treqSelect = uart_get_data_transfer_request_number(driver->uartInstance, UART_DREQ_TRANSFER),
			.byteSwap = false,
			.sniffEnable = false};

	dma_channel_config transferRegisterConfig = dma_get_register_config(dmaConfig);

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
	const dma_channel_config_helper_t dmaConfig =
		{
			.transferSize = DMA_SIZE_8,
			.readAddressTransformation = dma_address_fixed,
			.writeAddressTransformation = dma_address_increment,
			.ringSize = 0,
			.ringTarget = DMA_RING_READ,
			.chainToTarget = driver->receivingDmaChannel,
			.treqSelect = uart_get_data_transfer_request_number(driver->uartInstance, UART_DREQ_RECEPTION),
			.byteSwap = false,
			.sniffEnable = false};

	dma_channel_config transferRegisterConfig = dma_get_register_config(dmaConfig);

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

	heart_beat heartBeat =
		{
			.packet = {
				sizeof(keepAlivePacket),
				keepAlivePacket},
			100,
			powman_timer_get_ms() + 100};

	driver->heartbeat = heartBeat;

	init_motor_dma_transmission_channel(driver);
	init_motor_dma_reception_channel(driver);

	uart_set_driver(uartInstance, &uartDriverMotorDriver, driver);
}

// TODO init
void motor_driver_init()
{
	const uint8_t getMotorState[5] =
		{
			MOTOR_PACKET_SYNCWORD,
			1,
			GET_MOTOR_STATE_COMMAND,
			0x88,
			0x44};

	static_assert(sizeof(getMotorState) == sizeof(keepAlivePacket), "Keep Alive packet mismatch");
	memcpy(keepAlivePacket, getMotorState, sizeof(getMotorState));

	for (int i = 0; i < MOTOR_COUNT; i++)
	{
		init_motor(motorDrivers + i, get_uart_instance(i));

		// uart_set_driver
		// motor_driver_t* motor = ;
		// uart_get_instance(i);
	}
}

void set_motor_velocity(uint8_t identifier, float velocity)
{
	velocity_packet_t velocityPacket =
		{
			PACKET_SYNCWORD,
			5,
			SET_MOTOR_MOTION_TARGET_COMMAND,
			float_to_fixed(velocity)};
	uint32_t checksum = compute_crc_checksum((uint8_t *)&velocityPacket, sizeof(velocityPacket) - sizeof(velocityPacket.checksum));
	// copy to motor transmission buffer
	// fixed_point data = velocity / FIXED_FLOAT_CONVERSION_RATIO;
	velocityPacket.checksum = checksum;

	motorDrivers[identifier].velocity = velocityPacket;
	motorDrivers[identifier].nextCommand.data = &motorDrivers[identifier].velocity;
	motorDrivers[identifier].nextCommand.size = sizeof(velocityPacket);
	// Allocate buffer
}

// void init_motor_dma_transfer_control_block(struct motor_driver *motor)
// {
// 	const dma_channel_config_helper_t controlBlockConfig =
// 		{
// 			.transferSize = DMA_SIZE_8,
// 			.readAddressTransformation = dma_address_increment,
// 			.writeAddressTransformation = dma_address_fixed,
// 			.ringSize = 3,
// 			.ringTarget = DMA_RING_READ,
// 			.chainToTarget = motor->transmissionControlDmaChannel,
// 			.treqSelect = DMA_TREQ_DEFAULT,
// 			.byteSwap = false,
// 			.sniffEnable = false};
// 	dma_channel_config controlChannelRegisterConfig = dma_get_register_config(controlBlockConfig);

// 	dma_channel_configure(
// 		motor->transmissionControlDmaChannel,
// 		&controlChannelRegisterConfig,
// 		&dma_hw->ch[motor->transmissionDmaChannel].al1_transfer_count_trig,
// 		&motor->transmissionQueue,
// 		1, false);
// }

// // TODO setup

// void uart_transmission_dma_callback()
// {
// 	//
// }

// // Idk if I actually want this because it is set to loop permenatly
// void uart_transmission_control_callback()
// {
// 	// Reset control loop back the the begining
// }

// void uart_reception_dma_callback()
// {
// 	//Is state ==
// }

// motor_driver_t *init_motor(int num)
// {
// 	assert(num < sizeof(motorDrivers) / sizeof(motorDrivers[0]));

// 	motor_driver_t *motor = motorDrivers + num;

// 	motor->uartInstance = uart_get_instance(num);
// 	motor->transmissionDmaChannel = dma_claim_unused_channel(true);
// 	motor->transmissionControlDmaChannel = dma_claim_unused_channel(true);
// 	motor->receivingDmaChannel = dma_claim_unused_channel(true);

// 	// TODO Enable interrupt requests
// }

// #define SEND_GOOD 0
// #define SEND_BAD 1

// int send_motor_command(motor_driver_t *motor, uint8_t *data, uint8_t size)
// {
// 	assert(size < TRANSMISSION_DATA_SIZE);

// 	uint32_t dmaIndex =
// 		dma_hw->ch[motor->transmissionControlDmaChannel].read_addr -
// 		(uint32_t)motor->transmissionQueue;

// 	if(((motor->transmissionQueueTail +1) & TRANSMISSION_QUEUE_MASK) != dmaIndex)
// 	{
// 		// Get tail
// 		// uint16_t nextTail = (uint16_t)motor->transmissionDataTail + size;

// 		uint8_t maskedTail = motor->transmissionDataTail & TRANSMISSION_DATA_INDEX_MASK;
// 		uint32_t distanceToEnd = TRANSMISSION_DATA_SIZE - maskedTail;
// 		if(size < distanceToEnd)
// 		{
// 			memcpy(motor->transmissionData + maskedTail, data, size);
// 		}
// 		else
// 		{
// 			memcpy(motor->transmissionData + maskedTail, data, distanceToEnd);
// 			memcpy(motor->transmissionData, data + distanceToEnd, size- distanceToEnd);
// 		}

// 		motor->transmissionDataTail += size;

// 		// motor->transmissionQueue

// 		// if()
// 		// //TODO implement this the dumb way

// 		//TODO
// 		// if()

// 		uint8_t maskedTransmissionQueueIndex = motor->transmissionQueueTail & TRANSMISSION_QUEUE_MASK;

// 		motor->transmissionQueue[maskedTransmissionQueueIndex] = size;
// 		return SEND_GOOD;
// 	}
// 	else
// 	{
// 		return SEND_BAD;
// 	}
// 	// memcpy
// }
