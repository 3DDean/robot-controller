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
#include <assert.h>

#define UART_INSTANCE_COUNT			  2
#define UART_INSTANCE_MAX_SUB_BUFFERS 8
#define UART_RX_BUFFER_SIZE			  64

void uart_address_match_default_callback(void* userData)
{

}

void uart_reception_error_default_callback(void* userData, uart_reception_error_t errorType)
{

}

const uart_driver_t uartDriverDefault = 
{
	.syncword = 0,
	.addressMatchCallback = uart_address_match_default_callback,
	.receptionError = uart_reception_error_default_callback
};

struct uart_instance
{
	uart_inst_t *uartInstance;
	void* userData;
	const uart_driver_t* driver;
};

struct uart_instance uartInstances[UART_INSTANCE_COUNT];

uint32_t rxValue;
void uart_interrupt_handler(uint irqNum, struct uart_instance *uartDevice)
{
	uart_hw_t *uartHardware = uart_get_hw(uartDevice->uartInstance);

	if (uartHardware->mis & UART_RECEIVE_MASKED_INTERRUPT_STATUS)
	{
		rxValue = uartHardware->dr;
		if (rxValue == uartDevice->driver->syncword)
		{
			uartDevice->driver->addressMatchCallback(uartDevice->userData);
		}
		uartHardware->icr = UART_RECEIVE_INTERRUPT_CLEAR;
		return;
	}

	if (uartHardware->mis & UART_RECEIVE_TIMEOUT_INTERRUPT_MASK)
	{
		uartDevice->driver->receptionError(uartDevice->userData, uart_receiver_timeout);
		uartHardware->icr = UART_RECEIVE_TIMEOUT_INTERRUPT_CLEAR;
	}

	if (uartHardware->mis & UART_FRAMING_ERROR_INTERRUPT_MASK)
	{
		uartDevice->driver->receptionError(uartDevice->userData, uart_framing_error);
		uartHardware->icr = UART_FRAMING_ERROR_INTERRUPT_CLEAR;
	}

	if (uartHardware->mis & UART_PARITY_ERROR_INTERRUPT_MASK)
	{
		uartDevice->driver->receptionError(uartDevice->userData, uart_parity_error);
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
	// set_irq_handler(DMA_IRQ_0, dma_handler_irq);
	// set_irq_handler(DMA_IRQ_1, dma1_handler_irq);

	set_irq_handler(UART0_IRQ, uart0_interrupt_handler);
	set_irq_handler(UART1_IRQ, uart1_interrupt_handler);
}

struct uart_instance *init_usart(struct uart_peripheral_config config)
{
	struct uart_instance *instance = &(uartInstances[config.peripheral]);
	uart_inst_t *uartInstance = uart_get_instance(config.peripheral);
	instance->uartInstance = uartInstance;
	uint8_t *buffer = get_available_buffer();

	gpio_set_function(config.rxPin, GPIO_FUNC_UART);
	gpio_set_function(config.txPin, GPIO_FUNC_UART);

	uart_set_fifo_enabled(uartInstance, false);

	uart_set_irqs_enabled(uartInstance, true, true);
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

	instance->driver = &uartDriverDefault;
	return instance;
}

void uart_set_driver(struct uart_instance* instance, const uart_driver_t* driver, void* userData)
{
	instance->driver = driver;
	instance->userData =userData;
}

void uart_enable_address_match(struct uart_instance* instance)
{
	uart_hw_t *uartHardware = uart_get_hw(instance->uartInstance);
	uart_get_hw(instance->uartInstance)->imsc |= UART_RECEIVE_INTERRUPT_MASK;
}

void uart_disable_address_match(struct uart_instance* instance)
{
	uart_hw_t *uartHardware = uart_get_hw(instance->uartInstance);
	uartHardware->imsc &= ~UART_RECEIVE_INTERRUPT_MASK;
}

uart_hw_t* uart_get_hardware(struct uart_instance* instance)
{
	return uart_get_hw(instance->uartInstance);
}

uint uart_get_data_transfer_request_number(struct uart_instance* instance, bool isTx)
{
	return uart_get_dreq_num(instance->uartInstance, isTx);
}

struct uart_instance* get_uart_instance(int num)
{
	assert(num < UART_INSTANCE_COUNT);
	return uartInstances + num;
}
