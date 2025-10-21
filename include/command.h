#ifndef COMMAND_INCLUDE
#define COMMAND_INCLUDE

#include <stdint.h>

struct command_result_buffer
{
	uint8_t command;
	uint8_t state;
	uint8_t args[];
};

typedef struct command_result_buffer command_result_buffer_t;

typedef void (*command_finished_callback)(command_result_buffer_t *buffer, uint32_t size, void *usrPtr);

#endif