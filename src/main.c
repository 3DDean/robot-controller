
#include "hardware/dma.h"
#include "hardware/uart.h"

#include "motor_driver.h"
#include "pico/stdlib.h"
#include "primary_system_interface.h"

#include <stdio.h>

#include "device/usbd_pvt.h"
#include "tusb.h"

#include "command.h"
#include "dma.h"
#include "hardware/powman.h"
#include "i2c.h"
#include "icm_200948.h"
#include "motion/differental.h"
#include "uart.h"
#include "usb_common.h"
#include "usb_driver.h"
#include <stdio.h>
#include <string.h>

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

void pico_set_led(bool led_on)
{
	gpio_put(PICO_DEFAULT_LED_PIN, led_on);
}

uint8_t ledOnDuration;
uint64_t ledOfftime;

void comms_signal()
{
	ledOfftime = powman_timer_get_ms() + ledOnDuration;
	pico_set_led(1);
}

void comms_light_task()
{
	if(powman_timer_get_ms() > ledOfftime)
		pico_set_led(0);
}
/* todo setup isochornous
 */

typedef struct imu_data
{
	vec3_float_t accelerometer;
	vec3_float_t gyroscope;
} imu_data_t;

imu_data_t data;

void read_imu_data(icm200948_t *ptr)
{
	data.accelerometer = icm200948_get_accelerometer_data(ptr);
	data.gyroscope = icm200948_get_gyroscope_data(ptr);
}

void init_uart()
{
	struct uart_peripheral_config uartConfig[2] =
		{
			{
				.peripheral = 0,
				.baudrate = BAUD_RATE,

				.rxPin = 17,
				.txPin = 16,
			},
			{
				.peripheral = 1,
				.baudrate = BAUD_RATE,

				.rxPin = 4,
				.txPin = 5,
			}};

	for (int i = 0; i < UART_INSTANCE_COUNT; i++)
	{
		init_usart(uartConfig[i]);
	}
}

motion_driver_t *motionDriver;

void init_motion_driver()
{
	differential_driver_config_t motionConfig =
		{
			.wheelSeparation = 0.525,
			.wheelCircumference = 0.515,
		};

	motionDriver = get_differential_driver();
	motion_driver_init(motionDriver, (uint8_t *)&motionConfig, sizeof(motionConfig));
}

// todo initilize motor_driver add task
i2c_instance *instance;
int main()
{
	init_primary_system_interface();
	uart_handler_init();
	init_buffer();
	init_command_callback_slots();
	init_uart();
	init_motion_driver();
	powman_timer_start();
	init_dma_shared_irq_handlers();

	// motor_init();
	bool letState = false;
	instance = init_i2c(0, 1e6);

	//TODO add command to set this
	ledOnDuration = 250;

	icm200948_t *imu;
	{
		i2c_inst_t *inst = get_i2c_inst(instance);
		imu = icm200949_init(inst, 0x69);
	}

	led_init();
	tusb_rhport_init_t dev_init = {
		.role = TUSB_ROLE_DEVICE,
		.speed = TUSB_SPEED_AUTO};
	tusb_init(BOARD_TUD_RHPORT, &dev_init);
	while (true)
	{
		comms_light_task();
		
		tud_task();
		// motor_bus_task();
		primary_system_interface_task();
		motion_driver_run_task(motionDriver);

		icm200948_read_sensor_data(imu);
		read_imu_data(imu);
		if (usbd_edpt_ready(0, ODOMETRY_ENDPOINT_ADDRESS))
		{
			usbd_edpt_claim(0, ODOMETRY_ENDPOINT_ADDRESS);

			usbd_edpt_xfer(0, ODOMETRY_ENDPOINT_ADDRESS, (uint8_t *)&data, sizeof(data));

			usbd_edpt_release(0, ODOMETRY_ENDPOINT_ADDRESS);
		}
	}
}
