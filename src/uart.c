#include "uart.h"
#include "buffer.h"
#include "fifo_buffer.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "string.h"
#include "usb_driver.h"
#include <stdbool.h>
#include "hardware/irq.h"

#define UART_INSTANCE_MAX_SUB_BUFFERS 8

struct uart_instance
{
	int txDmaChannel;

	void *rxBuffer;
	int rxSize;
	int rxDmaChannel;

	int controlBlockDMAChannel;

	struct fifo_buffer buffer;
	buffer_t subcommands[UART_INSTANCE_MAX_SUB_BUFFERS];
	buffer_t emptyBuffer;
};

struct uart_instance uartInstances[2] =
	{
		{.buffer =
			 {
				 .head = 0,
				 .tail = 0,
				 .size = UART_INSTANCE_MAX_SUB_BUFFERS,
				 .stride = sizeof(struct buffer_t),
				 .data = (uint8_t *)uartInstances[0].subcommands,

			 },	
			 .emptyBuffer = {0, NULL}},
		{.buffer =
			 {
				 .head = 0,
				 .tail = 0,
				 .size = UART_INSTANCE_MAX_SUB_BUFFERS,
				 .stride = sizeof(struct buffer_t),
				 .data = (uint8_t *)uartInstances[1].subcommands,
			 },
			.emptyBuffer = {0, NULL}
			}};

uint8_t interruptCount = 0;
void dma_handler_irq()
{
	if (dma_channel_get_irq0_status(uartInstances[0].txDmaChannel))
	{
		// irq_set_exclusive_handler();
		//
		buffer_t buffer;
		FIFO_READ(uartInstances[0].buffer, buffer);
		++interruptCount;
		deref_usb_buffer(buffer.data);
		dma_channel_acknowledge_irq0(uartInstances[0].txDmaChannel);
	}

	// if (dma_channel_get_irq0_status(uartInstances[1].controlBlockDMAChannel))
	// {
	// 	// irq_set_exclusive_handler();
	// 	//
	// 	buffer_t buffer;
	// 	FIFO_READ(uartInstances[0].buffer, buffer);

	// 	deref_usb_buffer(buffer.data);
	// }
}

void uart_handler_init()
{
	irq_set_exclusive_handler(DMA_IRQ_0, dma_handler_irq);
	irq_set_enabled(DMA_IRQ_0, true);
}

int init_uart_transfer_dma(uart_inst_t *uartInstance, struct uart_instance *instance)
{
	// controlChannel loads control blocks into data_chan, which executes them.
	int controlChannel = dma_claim_unused_channel(true);
	int txDMAChannel = dma_claim_unused_channel(false);
	
	// The control channel transfers two words into the data channel's control
	// registers, then halts. The write address wraps on a two-word
	// (eight-byte) boundary, so that the control channel writes the same two
	// registers when it is next triggered.

	dma_channel_config controlBlockConfig = dma_channel_get_default_config(controlChannel);
	channel_config_set_transfer_data_size(&controlBlockConfig, DMA_SIZE_32);
	channel_config_set_read_increment(&controlBlockConfig, true);
	channel_config_set_write_increment(&controlBlockConfig, true);
	channel_config_set_ring(&controlBlockConfig, true, 3); // 1 << 3 byte boundary on write ptr

	dma_channel_configure(
		controlChannel,
		&controlBlockConfig,
		&dma_hw->ch[txDMAChannel].al3_transfer_count, // Initial write address
		&instance->subcommands[0],					  // Initial read address
		2, false);

	instance->controlBlockDMAChannel = controlChannel;

	uart_hw_t *uartHardware = uart_get_hw(uartInstance);

	dma_channel_config txChannel = dma_channel_get_default_config(txDMAChannel);
	channel_config_set_transfer_data_size(&txChannel, DMA_SIZE_8);
	channel_config_set_read_increment(&txChannel, true);
	channel_config_set_write_increment(&txChannel, false);
	channel_config_set_dreq(&txChannel, uart_get_dreq_num(uartInstance, true));
	channel_config_set_chain_to(&txChannel, controlChannel);

	dma_channel_configure(txDMAChannel, &txChannel, &uartHardware->dr, NULL, 0, false);
	dma_channel_set_irq0_enabled(txDMAChannel, true);
	
	return txDMAChannel;
}

int init_uart_reception_dma(uart_inst_t *uartInstance, uint rxSize, uint8_t *buffer)
{
	uart_hw_t *uartHardware = uart_get_hw(uartInstance);
	int rxDMAChannel = dma_claim_unused_channel(false);

	dma_channel_config rxChannel = dma_channel_get_default_config(rxDMAChannel);
	channel_config_set_transfer_data_size(&rxChannel, DMA_SIZE_8);
	channel_config_set_read_increment(&rxChannel, false);
	channel_config_set_write_increment(&rxChannel, true);
	channel_config_set_dreq(&rxChannel, uart_get_dreq_num(uartInstance, false));
	channel_config_set_ring(&rxChannel, false, 5);
	channel_config_set_enable(&rxChannel, true);

	dma_channel_configure(rxDMAChannel, &rxChannel, buffer, &uartHardware->dr, rxSize, true);

	return rxDMAChannel;
}

struct uart_instance *init_usart(struct uart_peripheral_config config)
{
	struct uart_instance *instance = uartInstances + config.peripheral;
	uart_inst_t *uartInstance = uart_get_instance(config.peripheral);

	gpio_set_function(config.rxPin, GPIO_FUNC_UART);
	gpio_set_function(config.txPin, GPIO_FUNC_UART);

	uart_set_fifo_enabled(uartInstance, true);

	instance->txDmaChannel = init_uart_transfer_dma(uartInstance, instance);
	instance->rxDmaChannel = init_uart_reception_dma(uartInstance, config.rxBufferSize, config.rxBuffer);
	instance->rxBuffer = config.rxBuffer;
	instance->rxSize = config.rxBufferSize;

	// Set up our UART
	uart_init(uartInstance, config.baudrate);
	// Enable UART DMA
	uart_get_hw(uartInstance)->dmacr = UART_UARTDMACR_TXDMAE_BITS | UART_UARTDMACR_RXDMAE_BITS;

	return instance;
}

uint8_t startCount = 0;

bool uart_start_send(struct uart_instance *instance, buffer_t buffer)
{
	if (2 <= fifo_space_available(&instance->buffer))
	{
		ref_usb_buffer(buffer.data);
		memset(fifo_get_tail_with_offset(&uartInstances[0].buffer, 1), 0, sizeof(buffer_t));

		FIFO_WRITE(instance->buffer, buffer);

		if(!dma_channel_is_busy(instance->txDmaChannel)	&& !dma_channel_is_busy(instance->controlBlockDMAChannel))
		{
			dma_channel_set_read_addr(instance->controlBlockDMAChannel, fifo_get_head(&uartInstances[0].buffer), true);
		}
		return true;
	}
	return false;
}
