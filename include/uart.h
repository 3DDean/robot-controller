#ifndef UART_INCLUDE
#define UART_INCLUDE
#include <stdint.h>

#include <hardware/uart.h>

#ifdef __cplusplus
extern "C"{
#endif

struct uart_peripheral_config
{
	uint peripheral;
	uint baudrate;

	uint rxPin;
	uint txPin;

	uint rxBufferSize;
	uint8_t *rxBuffer;
	uint8_t *txBuffer;
};

void init_usart(struct uart_peripheral_config config);

#ifdef __cplusplus
}
#endif
#endif