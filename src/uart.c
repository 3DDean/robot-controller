#include "uart.h"
#include "buffer.h"
#include "hardware/dma.h"
#include "hardware/gpio.h"

struct uart_instance
{
	int txDmaChannel;

	void *rxBuffer;
	int rxSize;
	int rxDmaChannel;
};

struct uart_instance uartInstances[2];

int init_uart_transfer_dma(uart_inst_t *uartInstance)
{
	uart_hw_t *uartHardware = uart_get_hw(uartInstance);

	int txDMAChannel = dma_claim_unused_channel(false);
	dma_channel_config txChannel = dma_channel_get_default_config(txDMAChannel);
	channel_config_set_transfer_data_size(&txChannel, DMA_SIZE_8);
	channel_config_set_read_increment(&txChannel, true);
	channel_config_set_write_increment(&txChannel, false);
	channel_config_set_dreq(&txChannel, uart_get_dreq_num(uartInstance, true));

	dma_channel_configure(txDMAChannel, &txChannel, &uartHardware->dr, NULL, 0, false);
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
	// Set the TX and RX pins by using the function select on the GPIO
	// Set datasheet for more information on function select
	gpio_set_function(config.rxPin, GPIO_FUNC_UART);
	gpio_set_function(config.txPin, GPIO_FUNC_UART);
	uart_set_fifo_enabled(uartInstance, true);

	instance->txDmaChannel = init_uart_transfer_dma(uartInstance);
	instance->rxDmaChannel = init_uart_reception_dma(uartInstance, config.rxBufferSize, config.rxBuffer);
	instance->rxBuffer = config.rxBuffer;
	instance->rxSize = config.rxBufferSize;

	// Set up our UART
	uart_init(uartInstance, config.baudrate);
	uart_get_hw(uartInstance)->dmacr = UART_UARTDMACR_TXDMAE_BITS | UART_UARTDMACR_RXDMAE_BITS;

	return instance;
}

bool uart_start_send(struct uart_instance *instance, buffer_t buff)
{
	if (dma_channel_is_busy(instance->txDmaChannel))
		return false;

	dma_channel_transfer_from_buffer_now(instance->txDmaChannel, buff.data, buff.size);
	return true;
}