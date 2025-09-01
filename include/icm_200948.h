// /*
// Single byte write
// 	Master send slave address + Write bit
// 	Device

// */
#ifndef ICM_200948_INCLUDE
#define ICM_200948_INCLUDE

#include "i2c.h"
#include <stdbool.h>
#include <stdint.h>

typedef struct icm200948 icm200948_t;

typedef enum icm200948_accelerometer_full_scale
{
	icm200948_accelerometer_full_scale_2g = 0,
	icm200948_accelerometer_full_scale_4g = 1,
	icm200948_accelerometer_full_scale_8g = 2,
	icm200948_accelerometer_full_scale_16g = 3,
} icm200948_accelerometer_full_scale;

typedef enum icm200948_gyroscope_full_scale
{
	icm200948_gyroscope_full_scale_250dps = 0,
	icm200948_gyroscope_full_scale_500dps = 1,
	icm200948_gyroscope_full_scale_1000dps = 2,
	icm200948_gyroscope_full_scale_2000dsp = 3,
} icm200948_gyroscope_full_scale;

icm200948_t *icm200949_init(i2c_inst_t *instance, uint8_t addr);

int icm200949_set_bank(icm200948_t *ptr, uint8_t bank);

int icm200949_reset_dmp(icm200948_t *ptr);

int icm200949_enable_dmp(icm200948_t *ptr);

int icm200949_reset_device(icm200948_t *ptr);

int icm200949_wake_device(icm200948_t *ptr);

int icm200949_set_gyro_divider(icm200948_t *ptr, uint8_t divider);

int icm200949_set_accelerometer_divider(icm200948_t *ptr, uint16_t divider);

int icm200949_set_accelerometer_config(icm200948_t *ptr, bool enableLowPassFilter, icm200948_accelerometer_full_scale scale, uint8_t lowpassConfig);
int icm200949_set_gyroscope_config(icm200948_t *ptr, bool enableLowPassFilter, icm200948_gyroscope_full_scale scale, uint8_t lowpassConfig);

typedef struct vec3_float
{
	float x, y, z;
} vec3_float_t;

vec3_float_t icm200948_get_gyroscope_data(icm200948_t *ptr);
vec3_float_t icm200948_get_accelerometer_data(icm200948_t *ptr);
vec3_float_t icm200948_get_magnetometer_data(icm200948_t *ptr);
float icm200948_get_temperature_data(icm200948_t *ptr);

// TODO get timer

int icm200948_read_sensor_data(icm200948_t *ptr);

#endif