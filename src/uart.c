#include "uart.h"
#include "buffer.h"
#include "common.h"
#include "fifo_buffer.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"
#include "hardware/irq.h"
#include "motor_bus.h"
#include "registers/uart_enums.h"
#include "string.h"
#include "uart.h"
#include "usb_driver.h"
#include <stdbool.h>

#define UART_INSTANCE_COUNT			  2
#define UART_INSTANCE_MAX_SUB_BUFFERS 8
#define UART_RX_BUFFER_SIZE			  64

struct uart_instance
{
	uart_inst_t *uartInstance;
	int txDmaChannel;

	uint8_t *rxBuffer;
	int rxSize;
	int rxDmaChannel;
	int rxWrapCount;

	int controlBlockDMAChannel;

	struct fifo_buffer buffer;
	buffer_t subcommands[UART_INSTANCE_MAX_SUB_BUFFERS];
	buffer_t emptyBuffer;
};

struct uart_instance uartInstances[UART_INSTANCE_COUNT] =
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
		 .emptyBuffer = {0, NULL}}};

void dma_handler_irq()
{
	for (int i = 0; i < UART_INSTANCE_COUNT; i++)
	{
		if (dma_channel_get_irq0_status(uartInstances[i].txDmaChannel))
		{
			buffer_t buffer;
			FIFO_READ(uartInstances[i].buffer, buffer);
			deref_usb_buffer(buffer.data);
			dma_channel_acknowledge_irq0(uartInstances[i].txDmaChannel);
		}
	}
}

void dma1_handler_irq()
{
	for (int i = 0; i < UART_INSTANCE_COUNT; i++)
	{
		if (dma_channel_get_irq1_status(uartInstances[i].rxDmaChannel))
		{
			if (*uartInstances[i].rxBuffer != MOTOR_BUS_SYNCWORD)
			{
				// We have received the header and can now set the dma copy buffer appropriately
				*uartInstances[i].rxBuffer = MOTOR_BUS_SYNCWORD;
				uint packetSize = *(uartInstances[i].rxBuffer + 2);

				dma_channel_set_trans_count(uartInstances[i].rxDmaChannel, packetSize + 2, true);
			}
			else
			{
				// Acquire new bus and set rxWrite address to it
				// Enable uart rx interrupt
				uint8_t *buffer = get_available_usb_buffer();
				*buffer = 0;

				motor_bus_transmit_usb_buffer(uartInstances[i].rxBuffer);
				uartInstances[i].rxBuffer = buffer;
				dma_channel_set_write_addr(uartInstances[i].rxDmaChannel, buffer + 1, false);

				uart_get_hw(uartInstances[i].uartInstance)->imsc |= UART_RECEIVE_INTERRUPT_MASK;
			}

			dma_channel_acknowledge_irq1(uartInstances[i].rxDmaChannel);
		}
	}
}
uint32_t rxValue;
void uart_interrupt_handler(uint irqNum, struct uart_instance *uartDevice)
{
	uart_hw_t *uartHardware = uart_get_hw(uartDevice->uartInstance);

	if (uartHardware->mis & UART_RECEIVE_MASKED_INTERRUPT_STATUS)
	{
		rxValue = uartHardware->dr;
		if (rxValue == MOTOR_BUS_SYNCWORD)
		{
			dma_channel_set_trans_count(uartDevice->rxDmaChannel, 2, true);
			uartHardware->imsc &= ~UART_RECEIVE_INTERRUPT_MASK;
		}
		uartHardware->icr = UART_RECEIVE_INTERRUPT_CLEAR;
		return;
	}

	if (uartHardware->mis & UART_RECEIVE_TIMEOUT_INTERRUPT_MASK)
	{
		uartHardware->icr = UART_RECEIVE_TIMEOUT_INTERRUPT_CLEAR;
	}

	if (uartHardware->mis & UART_FRAMING_ERROR_INTERRUPT_MASK)
	{
		uartHardware->icr = UART_FRAMING_ERROR_INTERRUPT_CLEAR;
	}

	if (uartHardware->mis & UART_PARITY_ERROR_INTERRUPT_MASK)
	{
		uartHardware->icr = UART_PARITY_ERROR_INTERRUPT_CLEAR;
	}
}

void uart0_interrupt_handler()
{
	uart_interrupt_handler(UART0_IRQ, &uartInstances[0]);
}

void uart1_interrupt_handler()
{
	uart_interrupt_handler(UART1_IRQ, &uartInstances[1]);
}

void uart_handler_init()
{
	set_irq_handler(DMA_IRQ_0, dma_handler_irq);
	set_irq_handler(DMA_IRQ_1, dma1_handler_irq);

	set_irq_handler(UART0_IRQ, uart0_interrupt_handler);

	set_irq_handler(UART1_IRQ, uart1_interrupt_handler);
}

int init_uart_transfer_dma(uart_inst_t *uartInstance, struct uart_instance *instance)
{
	int controlChannel = dma_claim_unused_channel(true);
	int txDMAChannel = dma_claim_unused_channel(false);

	dma_channel_config controlBlockConfig = dma_channel_get_default_config(controlChannel);
	channel_config_set_transfer_data_size(&controlBlockConfig, DMA_SIZE_32);
	channel_config_set_read_increment(&controlBlockConfig, true);
	channel_config_set_write_increment(&controlBlockConfig, true);
	channel_config_set_ring(&controlBlockConfig, true, 3);
	dma_channel_configure(
		controlChannel,
		&controlBlockConfig,
		&dma_hw->ch[txDMAChannel].al3_transfer_count,
		&instance->subcommands[0],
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
	// channel_config_set_ring(&rxChannel, false, 5);
	dma_channel_set_irq1_enabled(rxDMAChannel, true);

	channel_config_set_enable(&rxChannel, true);

	const uint transferSize = DMA_CH0_TRANS_COUNT_COUNT_BITS & (DMA_CH0_TRANS_COUNT_MODE_VALUE_TRIGGER_SELF << DMA_CH0_TRANS_COUNT_MODE_LSB);

	dma_channel_configure(rxDMAChannel, &rxChannel, buffer, &uartHardware->dr, transferSize, false);

	return rxDMAChannel;
}

struct uart_instance *init_usart(struct uart_peripheral_config config)
{
	struct uart_instance *instance = &(uartInstances[config.peripheral]);
	uart_inst_t *uartInstance = uart_get_instance(config.peripheral);
	instance->uartInstance = uartInstance;
	uint8_t *buffer = get_available_usb_buffer();

	gpio_set_function(config.rxPin, GPIO_FUNC_UART);
	gpio_set_function(config.txPin, GPIO_FUNC_UART);

	uart_set_fifo_enabled(uartInstance, true);

	instance->txDmaChannel = init_uart_transfer_dma(uartInstance, instance);
	instance->rxDmaChannel = init_uart_reception_dma(uartInstance, config.rxBufferSize, buffer);
	instance->rxBuffer = buffer;
	instance->rxSize = config.rxBufferSize;

	uart_set_irqs_enabled(uartInstance, true, false);
	// Set up our UART
	uart_init(uartInstance, config.baudrate);
	// Enable UART DMA
	uart_get_hw(uartInstance)->dmacr = UART_TRANSMIT_DMA_ENABLE | UART_RECEIVE_DMA_ENABLE;

	// Enable interputs
	uart_get_hw(uartInstance)->imsc =
		UART_RECEIVE_INTERRUPT_MASK |
		UART_RECEIVE_TIMEOUT_INTERRUPT_MASK |
		UART_FRAMING_ERROR_INTERRUPT_MASK |
		UART_PARITY_ERROR_INTERRUPT_MASK;

	uart_get_hw(uartInstance)->ifls &= ~UART_UARTIFLS_RXIFLSEL_BITS;

	return instance;
}

bool uart_start_send(struct uart_instance *instance, buffer_t buffer)
{
	if (2 <= fifo_space_available(&instance->buffer))
	{
		ref_usb_buffer(buffer.data);
		memset(fifo_get_tail_with_offset(&uartInstances[0].buffer, 1), 0, sizeof(buffer_t));

		FIFO_WRITE(instance->buffer, buffer);

		if (!dma_channel_is_busy(instance->txDmaChannel) && !dma_channel_is_busy(instance->controlBlockDMAChannel))
		{
			dma_channel_set_read_addr(instance->controlBlockDMAChannel, fifo_get_head(&uartInstances[0].buffer), true);
		}
		return true;
	}
	return false;
}
