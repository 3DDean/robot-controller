#ifndef BUFFER_INCLUDE
#define BUFFER_INCLUDE
#include <stdint.h>

typedef struct buffer_t
{
	uint32_t size;
	uint8_t* data;
} buffer_t;

inline const uint8_t* buffer_end(const buffer_t* buffer)
{
	return buffer->data + buffer->size;
}

#endif