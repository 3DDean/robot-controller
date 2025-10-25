#ifndef FIFO_BUFFER_INCLUDE
#define FIFO_BUFFER_INCLUDE

#include <string.h>
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>

struct fifo_buffer
{
	uint8_t head;
	uint8_t tail;
	const uint8_t size;
	const uint32_t stride;
	uint8_t *const data;
};

typedef struct fifo_buffer fifo_buffer_t;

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

inline uint8_t fifo_size(const struct fifo_buffer *buffer)
{
	return buffer->tail - buffer->head;
}

inline uint8_t fifo_space_available(const struct fifo_buffer *buffer)
{
	return buffer->size - (buffer->tail - buffer->head);
}

inline uint8_t *fifo_get_head(struct fifo_buffer *buffer)
{
	uint8_t maskedIndex = buffer->head & buffer->size - 1;

	return buffer->data + buffer->stride * maskedIndex;
}

inline uint8_t *fifo_get_tail_with_offset(struct fifo_buffer *buffer, uint8_t offset)
{
	uint8_t maskedIndex = (offset + buffer->tail) & buffer->size - 1;

	return buffer->data + buffer->stride * maskedIndex;
}

inline uint8_t *fifo_get_tail(struct fifo_buffer *buffer)
{
	return fifo_get_tail_with_offset(buffer, 0);
}

inline uint8_t *fifo_read(struct fifo_buffer *buffer)
{
	uint8_t *ptr = fifo_get_head(buffer);
	fifo_pop(buffer);
	return ptr;
}

#define FIFO_WRITE(buffer, object)                           \
	assert(sizeof(object) == buffer.stride);                 \
	memcpy(fifo_get_tail(&buffer), &object, sizeof(object)); \
	fifo_push(&buffer);

#define FIFO_READ(buffer, object)                            \
	assert(sizeof(object) == buffer.stride);                 \
	memcpy(&object, fifo_get_head(&buffer), sizeof(object)); \
	fifo_pop(&buffer);

#endif