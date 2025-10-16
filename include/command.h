#ifndef COMMAND_INCLUDE
#define COMMAND_INCLUDE

#include <stdint.h>

typedef void (*command_finished_callback)(uint8_t *response, uint32_t size, void *userData);

struct command_data
{
	void (*callback)(struct command_data *, uint32_t command, uint32_t state, uint8_t *response, uint32_t size);
	void *userData;
	uint64_t startTime;
};

typedef struct command_data command_data_t;

void report_command_result(command_data_t cmd, uint32_t command, uint32_t state, uint8_t *response, uint32_t size)
{
	cmd.callback(&cmd, command, state, response, size);
}

#endif