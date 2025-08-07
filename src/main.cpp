
#include "hardware/dma.h"
#include "hardware/uart.h"

#include "pico/stdlib.h"
#include <stdio.h>

#include "device/usbd_pvt.h"
#include "tusb.h"

#include <stdio.h>
#include <string.h>

/*

TODO implement watchdog
TODO look into if the Interpolator can be used to accelerate crc computation
TODO implement timer

*/
//--------------------------------------------------------------------+
// Configuration Descriptor
//--------------------------------------------------------------------+

static uint8_t TxDataBuffer[64];
static uint8_t RxDataBuffer[64];

uint32_t process_command(const uint8_t *request, uint8_t *response)
{
	// TODO IMPLEMENT
	return 0;
}

void led_init()
{
	gpio_init(PICO_DEFAULT_LED_PIN);
	gpio_set_dir(PICO_DEFAULT_LED_PIN, GPIO_OUT);
}

#define UART0_ID	  uart0
#define BAUD_RATE 115200
#define UART0_TX_PIN 13
#define UART0_RX_PIN 12

char uart0_TXBuffer[256];
char uart0_RXBuffer[256];

void init_usart_dma()
{
	int rxDMAChannel = dma_claim_unused_channel(false);
	int txDMAChannel = dma_claim_unused_channel(false);

	dma_channel_config rxChannel = dma_channel_get_default_config(rxDMAChannel);
	channel_config_set_transfer_data_size(&rxChannel, DMA_SIZE_8);
	channel_config_set_read_increment(&rxChannel, false);
	channel_config_set_write_increment(&rxChannel, true);
	channel_config_set_dreq(&rxChannel, DREQ_UART0_RX);
	channel_config_set_ring(&rxChannel, false, 5);
	channel_config_set_enable(&rxChannel, true);

	dma_channel_configure(rxDMAChannel, &rxChannel, uart0_RXBuffer, &uart_get_hw(UART0_ID)->dr, 256, true);

	// Configure a channel to write the same word (32 bits) repeatedly to PIO0
	// SM0's TX FIFO, paced by the data request signal from that peripheral.

	dma_channel_config txChannel = dma_channel_get_default_config(txDMAChannel);
	channel_config_set_transfer_data_size(&txChannel, DMA_SIZE_8);
	channel_config_set_read_increment(&txChannel, true);
	channel_config_set_write_increment(&txChannel, false);
	channel_config_set_dreq(&txChannel, DREQ_UART0_TX);

	dma_channel_configure( txDMAChannel, &txChannel, &uart_get_hw(UART0_ID)->dr, uart0_TXBuffer, 0, false);
}

void init_usart()
{
	// Set the TX and RX pins by using the function select on the GPIO
	// Set datasheet for more information on function select
	gpio_set_function(UART0_TX_PIN, GPIO_FUNC_UART);
	gpio_set_function(UART0_RX_PIN, GPIO_FUNC_UART);
	// uart_set_fifo_enabled(UART_ID, true);

	init_usart_dma();
	// Set up our UART
	uart_init(UART0_ID, 19200);
	uart_get_hw(UART0_ID)->dmacr = UART_UARTDMACR_TXDMAE_BITS | UART_UARTDMACR_RXDMAE_BITS;
}

void pico_set_led(bool led_on)
{
	gpio_put(PICO_DEFAULT_LED_PIN, led_on);
}

// send characters to both CDC and WebUSB
void echo_all(const uint8_t buf[], uint32_t count)
{
	// echo to cdc
	if (tud_cdc_connected())
	{
		for (uint32_t i = 0; i < count; i++)
		{
			tud_cdc_write_char(buf[i]);
			if (buf[i] == '\r')
			{
				tud_cdc_write_char('\n');
			}
		}
		tud_cdc_write_flush();
	}
}

void cdc_task()
{
	if (tud_cdc_connected())
	{
		// connected and there are data available
		if (tud_cdc_available())
		{
			uint8_t buf[64];

			uint32_t count = tud_cdc_read(buf, sizeof(buf));
			// TODO implement command processing
		}
	}
}

int main()
{
	bool letState = false;
	init_usart();

	led_init();
	tusb_rhport_init_t dev_init = {
		.role = TUSB_ROLE_DEVICE,
		.speed = TUSB_SPEED_AUTO};
	tusb_init(BOARD_TUD_RHPORT, &dev_init);
	while (true)
	{
		tud_task();
		cdc_task();
	}
}

void tud_cdc_line_state_cb(uint8_t itf, bool dtr, bool rts)
{
	(void)itf;

	// connected
	if (dtr && rts)
	{
		// print initial message when connected
		tud_cdc_write_str("\r\nTinyUSB WebUSB device example\r\n");
	}
}

// Invoked when CDC interface received data from host
void tud_cdc_rx_cb(uint8_t itf)
{
	(void)itf;
}
