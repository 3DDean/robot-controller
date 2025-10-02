
#include "buffer.h"
#include "fifo_buffer.h"

uint8_t referenceCounter[BUFFER_COUNT];
uint8_t buffers[BUFFER_COUNT][PACKET_MAX_BUFFER_SIZE];
const uint8_t *bufferEnd = buffers[BUFFER_COUNT - 1] + PACKET_MAX_BUFFER_SIZE;

uint8_t *usbBuffer[BUFFER_COUNT];

struct fifo_buffer availableBuffers = {
	0,
	BUFFER_COUNT,
	BUFFER_COUNT,
	sizeof(uint8_t *),
	(uint8_t *)usbBuffer};

void assert_pointer_buffer_is_valid(uint8_t* ptr)
{
	assert(buffers[0] <= ptr && ptr < bufferEnd);
}

void init_buffer()
{
	memset(referenceCounter, 0, sizeof(referenceCounter));
	for (int i = 0; i < BUFFER_COUNT; i++)
	{
		usbBuffer[i] = buffers[i];
	}
}

void ref_buffer(uint8_t *ptr)
{
	assert(buffers[0] <= ptr && ptr < bufferEnd);

	uint32_t size = ptr - buffers[0];
	uint32_t bufferIndex = size / PACKET_MAX_BUFFER_SIZE;
	referenceCounter[bufferIndex]++;
}

void deref_buffer(uint8_t *ptr)
{
	assert(buffers[0] <= ptr && ptr < bufferEnd);
	uint32_t size = ptr - buffers[0];
	uint32_t bufferIndex = size / PACKET_MAX_BUFFER_SIZE;

	if (--referenceCounter[bufferIndex] == 0)
	{
		uint8_t *buffPtr = buffers[bufferIndex];
		FIFO_WRITE(availableBuffers, buffPtr);
	}
}

uint8_t *get_available_buffer()
{
	uint8_t *ptr = NULL;
	if (fifo_has_data(&availableBuffers))
	{
		FIFO_READ(availableBuffers, ptr);
		ref_buffer(ptr);
	}

	return ptr;
}

int reserve_buffers(uint8_t *buffers[], uint32_t size)
{
	if (size < fifo_space_available(&availableBuffers))
	{
		for (int i = 0; i < size; i++)
		{
			uint8_t *ptr = 0;
			FIFO_READ(availableBuffers, ptr);
			*(buffers + i) = ptr;
			ref_buffer(ptr);
		}
		return 1;
	}

	return 0;
}