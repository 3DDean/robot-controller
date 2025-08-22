#ifndef USB_DRIVER_INCLUDE
#define USB_DRIVER_INCLUDE
#include "stdint.h"

void submit_usb_buffer(uint8_t ep_addr, uint8_t* data, uint32_t size);

#endif