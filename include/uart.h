#ifndef UART_INCLUDE
#define UART_INCLUDE
#include <stdint.h>

#include "buffer.h"
#include <hardware/uart.h>

#ifdef __cplusplus
extern "C"
{
#endif

struct uart_instance;

struct uart_peripheral_config
{
	uint peripheral;
	uint baudrate;

	uint rxPin;
	uint txPin;
};

typedef enum uart_reception_error
{
	uart_receiver_timeout,
	uart_framing_error,
	uart_parity_error
} uart_reception_error_t;

typedef void (*uart_address_match_callback)(void *userData);
typedef void (*uart_reception_error_callback)(void *userData, uart_reception_error_t errorType);

typedef struct uart_driver
{
	const uint8_t syncword;
	const uart_address_match_callback addressMatchCallback;
	const uart_reception_error_callback receptionError;
} uart_driver_t;

#define UART_INSTANCE_COUNT 2

void uart_handler_init();

struct uart_instance *init_usart(struct uart_peripheral_config config);
void uart_set_driver(struct uart_instance *instance, const uart_driver_t *driver, void *userData);

// TODO add callback
bool uart_start_send(struct uart_instance *instance, buffer_t data);

void uart_enable_address_match(struct uart_instance *instance);
void uart_disable_address_match(struct uart_instance *instance);

uart_hw_t *uart_get_hardware(struct uart_instance *instance);

uint uart_get_data_transfer_request_number(struct uart_instance *instance, bool isTx);
// void uart_set_receive_amount(struct uart_instance* instance, );

struct uart_instance *get_uart_instance(int);
#ifdef __cplusplus
}
#endif
#endif