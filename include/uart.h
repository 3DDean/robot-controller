#ifndef UART_INCLUDE
#define UART_INCLUDE
#include <stdint.h>

#include <hardware/uart.h>
#include "buffer.h"

#ifdef __cplusplus
extern "C"{
#endif

struct uart_instance;

struct uart_peripheral_config
{
	uint peripheral;
	uint baudrate;

	uint rxPin;
	uint txPin;

	uint rxBufferSize;
	uint8_t *rxBuffer;
};

void uart_handler_init();

struct uart_instance* init_usart(struct uart_peripheral_config config);

//TODO add callback
bool uart_start_send(struct uart_instance* instance, buffer_t data);

#ifdef __cplusplus
}
#endif
#endif