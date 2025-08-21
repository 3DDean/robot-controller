
#include "common.h"

inline void set_irq_handler(uint num, irq_handler_t handler)
{
	irq_set_exclusive_handler(num, handler);
	irq_set_enabled(num, true);
}