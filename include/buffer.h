#ifndef BUFFER_INCLUDE
#define BUFFER_INCLUDE
#include "system_config.h"
#include <stdint.h>

typedef struct buffer_t
{
	uint32_t size;
	uint8_t *data;
} buffer_t;

inline const uint8_t *buffer_end(const buffer_t *buffer)
{
	return buffer->data + buffer->size;
}

void init_buffer();

void ref_buffer(uint8_t *ptr);

void deref_buffer(uint8_t *ptr);

uint8_t *get_available_buffer();

int reserve_buffers(uint8_t *buffers[], uint32_t size);

/**
 * @brief A simple assert to make sure that a pointer belongs to the buffer system
 *
 * @param ptr
 */
void assert_pointer_buffer_is_valid(uint8_t *ptr);

struct buffer_iterator
{
	uint8_t *itt;
	const uint8_t *end;
};

typedef struct buffer_iterator buffer_iterator_t;
#define BUFFER_ITERATOR_INIT(buffer) {buffer.data, buffer.data + buffer.size};

inline uint8_t *buffer_iterator_read(buffer_iterator_t *iterator, uint32_t amount)
{
	uint8_t *itt = iterator->itt;
	uint8_t *next = iterator->itt + amount;

	if (next > iterator->end)
		return 0;

	iterator->itt = next;
	return itt;
}

#define READ_BUFFER(iteratorPtr, type) (type *)buffer_iterator_read(iteratorPtr, sizeof(type))

inline uint32_t iterator_remaining(const buffer_iterator_t * const iterator)
{
	return iterator->end - iterator->itt;
}

#endif