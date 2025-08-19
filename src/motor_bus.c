#include "motor_bus.h"
#include "buffer.h"
#include "fifo_buffer.h"
#include "hardware/dma.h"
#include "pico/stdlib.h"
#include "uart.h"
#include "usb_driver.h"
#include <assert.h>
#include <hardware/irq.h>
#include <hardware/regs/dreq.h>
#include <stdint.h>
#include <string.h>

#define MOTOR_COMMAND_SYNC_WORD '/'

#define MOTOR_BUS_PACKET_HEADER_SIZE 3
#define MOTOR_BUS_PACKET_TAIL_SIZE	 2

#define MOTOR_BUS_COMMAND_BUFFER_BACKLOG_SIZE 4

inline uint16_t get_motor_bus_packet_full_size(uint8_t dataSize)
{
	return dataSize + MOTOR_BUS_PACKET_HEADER_SIZE + MOTOR_BUS_PACKET_TAIL_SIZE;
}

struct buffer_t motorBusBufferBackLog[MOTOR_BUS_COMMAND_BUFFER_BACKLOG_SIZE];

struct fifo_buffer commandBuffer = {
	.head = 0,
	.tail = 0,
	.size = 4,
	.stride = sizeof(struct buffer_t),
	.data = (uint8_t *)motorBusBufferBackLog};

void motor_bus_submit_usb_buffer(struct buffer_t cmdBuff)
{

	FIFO_WRITE(commandBuffer, cmdBuff)
}

typedef enum motor_bus_packet_state
{
	MOTOR_BUS_PACKET_COMPLETE,
	MOTOR_BUS_INCOMPLETE_HEADER,
} motor_bus_packet_state_t;

void report_packet_processing(motor_bus_packet_state_t packetState)
{
}

#define MOTOR_SUBCOMMANDS_COMMANDS_MAX 8
struct motor_connection
{
	struct uart_instance *instance;
	struct fifo_buffer buffer;
	buffer_t subcommands[MOTOR_SUBCOMMANDS_COMMANDS_MAX];
};

struct motor_connection motors[2] =
	{
		{.buffer =
			 {
				 .head = 0,
				 .tail = 0,
				 .size = MOTOR_SUBCOMMANDS_COMMANDS_MAX,
				 .stride = sizeof(struct buffer_t),
				 .data = (uint8_t *)motors[0].subcommands,
			 }},
		{.buffer =
			 {
				 .head = 0,
				 .tail = 0,
				 .size = MOTOR_SUBCOMMANDS_COMMANDS_MAX,
				 .stride = sizeof(struct buffer_t),
				 .data = (uint8_t *)motors[1].subcommands,
			 }}};

bool submit_command(uint8_t identifier, buffer_t command)
{
	if (identifier < sizeof(motors) / sizeof(motors[0]))
	{
		struct motor_connection *motor = motors + identifier;

		if (1 < fifo_space_available(&motor->buffer))
		{
			buffer_t nullBuffer = {0, NULL};

			FIFO_WRITE(motor->buffer, command);
			// FIFO_WRITE(&motor->buffer, nullBuffer);
		}
	}
	return false;
}

void motor_bus_task()
{
	while (fifo_has_data(&commandBuffer))
	{
		int dmaChannel[] =
			{dma_claim_unused_channel(false),
			 dma_claim_unused_channel(false)};

		struct buffer_t currentBuffer;

		FIFO_READ(commandBuffer, currentBuffer);

		uint8_t *begin = currentBuffer.data;
		const uint8_t *end = buffer_end(&currentBuffer);

		while (begin != end)
		{
			if (*begin == MOTOR_COMMAND_SYNC_WORD)
			{
				uint32_t remaining = end - begin;
				if (remaining < MOTOR_BUS_PACKET_HEADER_SIZE)
				{
					report_packet_processing(MOTOR_BUS_INCOMPLETE_HEADER);
					// release_buffer(&currentBuffer);
					// deref_usb_buffer()
					// TODO figure out deref chain
				}
				else
				{
					uint8_t identifier = *(begin + 1);
					uint8_t packetSize = *(begin + 2);
					uint8_t fullPacketSize = get_motor_bus_packet_full_size(packetSize);
					if (fullPacketSize < remaining)
					{
						ref_usb_buffer(currentBuffer.data);
						buffer_t buf = {
							fullPacketSize,
							begin,
						};
						submit_command(identifier, buf);
						// Start copy to motor bound buffer
						// Schedule transfer
						begin += fullPacketSize;
					}
					else
					{
						// Report undersized packet
					}
				}
			}
		}

		// Release buffer at end
	}
}