#ifndef I2C_INCLUDE
#define I2C_INCLUDE
#include "stdint.h"

typedef struct i2c_instance i2c_instance;

i2c_instance* init_i2c(uint index, uint baudrate);

void schedule_transfer(i2c_instance *instance, void* ptr, uint32_t size);
void schedule_reception(i2c_instance *instance, void* ptr, uint32_t size);

#endif