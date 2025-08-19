#ifndef MOTOR_BUS_INCLUDE
#define MOTOR_BUS_INCLUDE
#include <stdint.h>
#include "buffer.h"

void motor_init();

void motor_bus_submit_usb_buffer(buffer_t);

void motor_bus_task();

#endif