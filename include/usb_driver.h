#ifndef USB_DRIVER_INCLUDE
#define USB_DRIVER_INCLUDE
#include "stdint.h"

void ref_usb_buffer(uint8_t *ptr);
void deref_usb_buffer(uint8_t *ptr);

#endif