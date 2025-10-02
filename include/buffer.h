#ifndef BUFFER_INCLUDE
#define BUFFER_INCLUDE
#include <stdint.h>

#define PACKET_MAX_BUFFER_SIZE 64
#define BUFFER_COUNT		   16

typedef struct buffer_t
{
	uint32_t size;
	uint8_t* data;
} buffer_t;

inline const uint8_t* buffer_end(const buffer_t* buffer)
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
void assert_pointer_buffer_is_valid(uint8_t* ptr);

#endif