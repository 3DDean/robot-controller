#ifndef MOTOR_BUS_INCLUDE
#define MOTOR_BUS_INCLUDE
#include <stdint.h>
#include "buffer.h"

#define MOTOR_BUS_SYNCWORD '/'

#define MOTOR_BUS_PACKET_HEADER_SIZE 3
#define MOTOR_BUS_PACKET_TAIL_SIZE	 2

void motor_init();

void motor_bus_submit_usb_buffer(buffer_t);

void motor_bus_task();
void motor_bus_transmit_usb_buffer(uint8_t* ptr);

#endif