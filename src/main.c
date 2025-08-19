
#include "hardware/dma.h"
#include "hardware/uart.h"

#include "motor_bus.h"
#include "primary_system_interface.h"
#include "pico/stdlib.h"

#include <stdio.h>

#include "device/usbd_pvt.h"
#include "tusb.h"

#include "uart.h"
#include <stdio.h>
#include <string.h>
#include "usb_driver.h"

/*

TODO implement watchdog
TODO look into if the Interpolator can be used to accelerate crc computation
TODO implement timer

*/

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

// #define BAUD_RATE	 115200
#define BAUD_RATE 19200

uint8_t uart0_TXBuffer[256];
uint8_t uart0_RXBuffer[256];

void initialize_uart_devices()
{
	struct uart_peripheral_config uart0Config =
		{
			.peripheral = 0,
			.baudrate = BAUD_RATE,

			.rxPin = 12,
			.txPin = 13,

			.rxBufferSize = sizeof(uart0_RXBuffer) / sizeof(uart0_RXBuffer[0]),
			.rxBuffer = uart0_RXBuffer,
		};
	init_usart(uart0Config);
}

void pico_set_led(bool led_on)
{
	gpio_put(PICO_DEFAULT_LED_PIN, led_on);
}

int main()
{
	init_usb_buffer();
	bool letState = false;
	initialize_uart_devices();

	led_init();
	tusb_rhport_init_t dev_init = {
		.role = TUSB_ROLE_DEVICE,
		.speed = TUSB_SPEED_AUTO};
	tusb_init(BOARD_TUD_RHPORT, &dev_init);
	while (true)
	{
		tud_task();
		motor_bus_task();
		primary_system_interface_task();
	}
}
