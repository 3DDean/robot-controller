#ifndef I2C_INCLUDE
#define I2C_INCLUDE
#include "stdint.h"
#include <pico/types.h>

typedef struct i2c_instance i2c_instance;
typedef struct i2c_inst i2c_inst_t;

i2c_instance* init_i2c(uint index, uint baudrate);

i2c_inst_t* get_i2c_inst(i2c_instance*);

void schedule_transfer(i2c_instance *instance, void* ptr, uint32_t size);
void schedule_reception(i2c_instance *instance, void* ptr, uint32_t size);

#endif