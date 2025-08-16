#ifndef PRIMARY_SYSTEM_INTERFACE_INCLUDE
#define PRIMARY_SYSTEM_INTERFACE_INCLUDE

#include "buffer.h"

void primary_system_interface_submit_usb_buffer(struct buffer_t);

/**
 * @brief Process system interface buffers
 * 
 */
void primary_system_interface_task();
#endif