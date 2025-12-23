#ifndef COMMAND_INCLUDE
#define COMMAND_INCLUDE

#include <stdint.h>

struct command_result_buffer
{
	uint8_t command;
	uint8_t state;
	uint8_t argSize;
	uint8_t args[];
};

typedef struct command_result_buffer command_result_buffer_t;

typedef void (*command_finished_callback)(command_result_buffer_t *buffer, uint32_t size, void *usrPtr);

/**
 * @brief Copy arguments to result buffer and set argsize
 * 
 * @param buffer Destination buffer
 * @param data Data to be copied
 * @param size Amount to copy
 */
void command_result_copy_args(command_result_buffer_t* buffer, void* data, uint32_t size);

struct command_callback_data
{
	uint32_t resultSize;
	command_result_buffer_t *results;
	command_finished_callback callback;
	void *userPtr;
};

typedef struct command_callback_data command_callback_data_t;
/**
 * @brief Initialize everything required for command callbacks
 * 
 */
void init_command_callback_slots();

/**
 * @brief Allocate data for helping with a command callback
 *
 * @param callbackSlot Returns the callback slot to be reserved
 * @param callback Callback function, must not be null
 * @param userPtr UserData it is nullable
 * @return int
 */
int allocate_command_callback(command_callback_data_t **callbackSlot, command_finished_callback callback, void *userPtr);

void set_command_callback_userargs(command_callback_data_t *callbackSlot, void* userArgs);
/**
 * @brief Release a callback data slot and deref it's buffer
 *
 * @param callbackSlot Slot to release
 * @return int
 */
void release_command_callback(command_callback_data_t *callbackSlot);

void run_callback(command_callback_data_t *callbackSlot);

void run_callback_with_args(command_callback_data_t *callbackSlot, uint8_t state, void *args, uint32_t argsSize);

#endif