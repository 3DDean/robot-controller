#include "command.h"
#include "assert.h"
#include "buffer.h"
#include "fifo_buffer.h"
#include "robot_hardware/motion_interface.h"
#include "system_config.h"
#include <stddef.h>

command_callback_data_t callbackSlots[CALLBACK_STORAGE_SLOTS];

command_callback_data_t *availableCallbackSlots[CALLBACK_STORAGE_SLOTS];

struct fifo_buffer availableCallbackSlotsBuffer = {
	0,
	CALLBACK_STORAGE_SLOTS,
	CALLBACK_STORAGE_SLOTS,
	sizeof(command_callback_data_t *),
	(uint8_t *)availableCallbackSlots};

void init_command_callback_slots()
{
	for (int i = 0; i < CALLBACK_STORAGE_SLOTS; i++)
	{
		availableCallbackSlots[i] = &callbackSlots[i];
	}
}

command_callback_data_t *reserve_callback_slot()
{
	command_callback_data_t *ptr = NULL;
	if (fifo_has_data(&availableCallbackSlotsBuffer))
	{
		FIFO_READ(availableCallbackSlotsBuffer, ptr);
	}

	return ptr;
}

void release_callback_slot(command_callback_data_t *data)
{
	assert(callbackSlots <= data && data < callbackSlots + CALLBACK_STORAGE_SLOTS);

	FIFO_WRITE(availableCallbackSlotsBuffer, data);
}

int allocate_command_callback(command_callback_data_t **callbackSlot, command_finished_callback callback, void *userPtr)
{
	assert(callback);
	command_callback_data_t *callbackSlotTemp = reserve_callback_slot();
	if (!callbackSlotTemp)
	{
		return command_failed_failed_to_reserve_callback_slot;
	}

	uint8_t *resultBuffer = (uint8_t *)get_available_buffer();
	if (!resultBuffer)
		return command_failed_to_reserve_result_buffer;

	callbackSlotTemp->results = (command_result_buffer_t *)resultBuffer;
	callbackSlotTemp->callback = callback;
	callbackSlotTemp->userPtr = userPtr;

	*callbackSlot = callbackSlotTemp;

	return command_ok;
}

void set_command_callback_userargs(command_callback_data_t *callbackSlot, void* userPtr)
{
	callbackSlot->userPtr = userPtr;
}

void release_command_callback(command_callback_data_t *callbackSlot)
{
	release_callback_slot(callbackSlot);
}

void run_callback(command_callback_data_t *callbackSlot)
{
	callbackSlot->callback(callbackSlot->results, callbackSlot->resultSize, callbackSlot->userPtr);
	release_command_callback(callbackSlot);
}

void run_callback_with_args(command_callback_data_t *callbackSlot, uint8_t state, void *args, uint32_t argsSize)
{
	callbackSlot->resultSize = sizeof(*callbackSlot->results) + argsSize;
	callbackSlot->results->state = state;
	if (args)
	{
		assert(argsSize);
		memcpy(callbackSlot->results->args, args, argsSize);
	}
	run_callback(callbackSlot);
}

void command_result_copy_args(command_result_buffer_t* buffer, const void* data, uint32_t size)
{
	assert(size < BUFFER_MAX_SIZE - sizeof(command_result_buffer_t));
	memcpy(buffer->args, data, size);
	buffer->argSize = size;
}