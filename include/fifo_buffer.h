#ifndef FIFO_BUFFER_INCLUDE
#define FIFO_BUFFER_INCLUDE

#include <stdbool.h>
#include <stdint.h>
#include <assert.h>
#include "string.h"

struct fifo_buffer
{
	uint8_t head;
	uint8_t tail;
	const uint8_t size;
	const uint32_t stride;
	uint8_t *const data;
};

inline void fifo_push(struct fifo_buffer *buffer)
{
	buffer->tail++;
}
inline void fifo_pop(struct fifo_buffer *buffer)
{
	buffer->head++;
}

inline bool fifo_has_data(const struct fifo_buffer *buffer)
{
	return buffer->head != buffer->tail;
}

// inline uint8_t fifo_size(const struct fifo_buffer *buffer)
// {
// }

inline uint8_t *fifo_get_head(struct fifo_buffer *buffer)
{
	uint8_t maskedIndex = buffer->head & buffer->size;

	return buffer->data + buffer->stride * maskedIndex;
}

inline uint8_t *fifo_get_tail(struct fifo_buffer *buffer)
{
	uint8_t maskedIndex = buffer->tail & buffer->size;

	return buffer->data + buffer->stride * maskedIndex;
}

inline uint8_t *fifo_read(struct fifo_buffer *buffer)
{
	uint8_t *ptr = fifo_get_head(buffer);
	fifo_pop(buffer);
	return ptr;
}

// void fifo_write(struct fifo_buffer* buffer, uint8_t* data, uint8_t size)
// {
// 	// static_assert()
// }
#define FIFO_WRITE(buffer, object)                           \
	assert(sizeof(object) == buffer.stride);                 \
	memcpy(fifo_get_tail(&buffer), &object, sizeof(object)); \
	fifo_push(&buffer);

// (typeof(object) *)

#define FIFO_READ(buffer, object)            \
	assert(sizeof(object) == buffer.stride); \
	memcpy(fifo_get_head(&buffer), &object, sizeof(object));\
	fifo_pop(&buffer);

#endif