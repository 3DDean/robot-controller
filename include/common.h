#ifndef COMMON_INCLUDE
#define COMMON_INCLUDE
#include "hardware/irq.h"

void set_irq_handler(uint num, irq_handler_t handler);


#endif