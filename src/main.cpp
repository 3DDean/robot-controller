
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

			// echo back to both web serial and cdc
			echo_all(buf, count);
		}
	}
}

int main()
{
	bool letState = false;
	led_init();
	tusb_rhport_init_t dev_init = {
		.role = TUSB_ROLE_DEVICE,
		.speed = TUSB_SPEED_AUTO};
	tusb_init(BOARD_TUD_RHPORT, &dev_init);

	while (true)
	{
		tud_task();
		cdc_task();

		// if (tud_vendor_available())
		// {
		// 	letState = !letState;

		// 	pico_set_led(!letState);

		// 	uint32_t resp_len;
		// 	tud_vendor_read(RxDataBuffer, sizeof(RxDataBuffer));
		// 	resp_len = process_command(RxDataBuffer, TxDataBuffer);
		// 	tud_vendor_write(TxDataBuffer, resp_len);
		// }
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
