#include "uart.h"
#include "hardware/gpio.h"
#include "hardware/dma.h"

void init_usart_dma(uart_inst_t *uartInstance, uint rxSize, uint8_t *rxBuffer, uint8_t *txBuffer)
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

	dma_channel_configure(rxDMAChannel, &rxChannel, rxBuffer, &uartHardware->dr, rxSize, true);

	int txDMAChannel = dma_claim_unused_channel(false);
	dma_channel_config txChannel = dma_channel_get_default_config(txDMAChannel);
	channel_config_set_transfer_data_size(&txChannel, DMA_SIZE_8);
	channel_config_set_read_increment(&txChannel, true);
	channel_config_set_write_increment(&txChannel, false);
	channel_config_set_dreq(&txChannel, uart_get_dreq_num(uartInstance, true));

	dma_channel_configure(txDMAChannel, &txChannel, &uartHardware->dr, txBuffer, 0, false);
}

void init_usart(struct uart_peripheral_config config)
{
	uart_inst_t *uartInstance = uart_get_instance(config.peripheral);
	// Set the TX and RX pins by using the function select on the GPIO
	// Set datasheet for more information on function select
	gpio_set_function(config.rxPin, GPIO_FUNC_UART);
	gpio_set_function(config.txPin, GPIO_FUNC_UART);
	uart_set_fifo_enabled(uartInstance, true);

	init_usart_dma(uartInstance, config.rxBufferSize, config.rxBuffer, config.txBuffer);
	// Set up our UART
	uart_init(uartInstance, config.baudrate);
	uart_get_hw(uartInstance)->dmacr = UART_UARTDMACR_TXDMAE_BITS | UART_UARTDMACR_RXDMAE_BITS;
}