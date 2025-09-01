#include "icm_200948.h"
#include "communication_driver.h"
#include "hardware/i2c.h"
#include "icm200948_regs.h"
#include <stdint.h>
#include <sys/types.h>

// //TODO setup dma interface
/*

*/

// Gyro scale factor GYRO_FS_SEL
const float icm200948_GyroScaleFactor[4] =
	{
		131,  // 0
		65.5, // 1
		32.8, // 2
		16.4, // 3
};
// Accelerometer Scale factor ACCEL_FS
const float icm200948_AccelerometerScaleFactor[4] =
	{
		16384, // 0
		8192,  // 1
		4092,  // 2
		2048,  // 3
};

typedef struct vec3_uint16_t
{
	int16_t x, y, z;
} vec3_int16_t;

typedef struct icm200948
{
	// TODO add const qualifiers
	//  communication_driver_t* commsDriver;
	i2c_inst_t *i2cInstance;
	uint8_t addr;

	float accelerometerFullScale;
	float gyroscopeFullScale;

	float roomTemperatureOffset;
	float tempSensitivity;
	// uint8_t activeBank;
	vec3_int16_t rawAccelerometer;
	vec3_int16_t rawGyroscope;

	uint16_t rawTemperature;
	vec3_int16_t rawMagnetometer;

} icm200948_t;

uint result = 0;
icm200948_t icmDevice;

int icm200949_set_bank(icm200948_t *ptr, uint8_t bank)
{
	uint8_t setBank[2] = {REG_BANK_SEL_REG_ADDR, (bank & REG_BANK_SEL_REG_USER_BANK_MASK) << REG_BANK_SEL_REG_USER_BANK_POS};
	return i2c_write_blocking(ptr->i2cInstance, ptr->addr, setBank, sizeof(setBank), false);
}

int icm200949_reset_dmp(icm200948_t *ptr)
{
	uint8_t dmpReset[2] = {USER_CTRL_REG_ADDR, USER_CTRL_REG_DMP_RST_BITS};
	return i2c_write_blocking(ptr->i2cInstance, ptr->addr, dmpReset, sizeof(dmpReset), false);
}

int icm200949_enable_dmp(icm200948_t *ptr)
{
	uint8_t dmpReset[2] = {USER_CTRL_REG_ADDR, USER_CTRL_REG_DMP_EN_BITS};
	return i2c_write_blocking(ptr->i2cInstance, ptr->addr, dmpReset, sizeof(dmpReset), false);
}

int icm200949_reset_device(icm200948_t *ptr)
{
	uint8_t powerManagement[2] = {PWR_MGMT_1_REG_ADDR, PWR_MGMT_1_REG_DEVICE_RESET_BITS};
	return i2c_write_blocking(ptr->i2cInstance, ptr->addr, powerManagement, sizeof(powerManagement), false);
}

int icm200949_wake_device(icm200948_t *ptr)
{
	uint8_t powerManagement[2] = {PWR_MGMT_1_REG_ADDR, 0};
	return i2c_write_blocking(ptr->i2cInstance, ptr->addr, powerManagement, sizeof(powerManagement), false);
}

int icm200949_set_gyro_divider(icm200948_t *ptr, uint8_t divider)
{
	uint8_t gyroDivider[2] = {GYRO_SMPLRT_DIV_REG_ADDR, divider};
	return i2c_write_blocking(ptr->i2cInstance, ptr->addr, gyroDivider, sizeof(gyroDivider), false);
}

int icm200949_set_accelerometer_divider(icm200948_t *ptr, uint16_t divider)
{
	uint16_t masked = divider & (1 << 12) - 1;

	uint8_t accelDivider[3] = {ACCEL_SMPLRT_DIV_1_REG_ADDR, 0, 1};
	*((uint16_t *)(accelDivider + 1)) = masked;

	return i2c_write_blocking(ptr->i2cInstance, ptr->addr, accelDivider, sizeof(accelDivider), false);
}

int icm200949_set_accelerometer_config(icm200948_t *ptr, bool enableLowPassFilter, icm200948_accelerometer_full_scale scale, uint8_t lowpassConfig)
{
	uint8_t accelConfig[2] = {ACCEL_CONFIG_REG_ADDR, 0};

	accelConfig[1] = enableLowPassFilter & ACCEL_CONFIG_REG_ACCEL_FCHOICE_MASK;
	accelConfig[1] |= (scale & ACCEL_CONFIG_REG_ACCEL_FS_SEL_MASK) << ACCEL_CONFIG_REG_ACCEL_FS_SEL_POS;
	accelConfig[1] |= (lowpassConfig & ACCEL_CONFIG_REG_ACCEL_DLPFCFG_MASK) << ACCEL_CONFIG_REG_ACCEL_DLPFCFG_POS;

	ptr->accelerometerFullScale = icm200948_AccelerometerScaleFactor[scale];

	return i2c_write_blocking(ptr->i2cInstance, ptr->addr, accelConfig, sizeof(accelConfig), false);
}

// 1125 / ( 1 + DivisionRate)
int icm200949_set_gyroscope_config(icm200948_t *ptr, bool enableLowPassFilter, icm200948_gyroscope_full_scale scale, uint8_t lowpassConfig)
{
	uint8_t gyroConfig[2] = {GYRO_CONFIG_1_REG_ADDR, 0};

	gyroConfig[1] = (enableLowPassFilter & GYRO_CONFIG_1_REG_GYRO_FCHOICE_POS) << GYRO_CONFIG_1_REG_GYRO_FCHOICE_POS;
	gyroConfig[1] |= (scale & GYRO_CONFIG_1_REG_GYRO_FS_SEL_MASK) << GYRO_CONFIG_1_REG_GYRO_FS_SEL_POS;
	gyroConfig[1] |= (lowpassConfig & GYRO_CONFIG_1_REG_GYRO_DLPFCFG_MASK) << GYRO_CONFIG_1_REG_GYRO_DLPFCFG_POS;

	ptr->gyroscopeFullScale = icm200948_GyroScaleFactor[scale];

	return i2c_write_blocking(ptr->i2cInstance, ptr->addr, gyroConfig, sizeof(gyroConfig), false);
}

int icm200948_read_sensor_data(icm200948_t *ptr)
{

	uint8_t buffer[14 + 9];

	uint8_t command = 45;
	result = i2c_write_blocking(ptr->i2cInstance, ptr->addr, &command, sizeof(command), true);
	result = i2c_read_blocking(ptr->i2cInstance, ptr->addr, (uint8_t *)buffer, sizeof(buffer), false);

	// Accelerometer
	ptr->rawAccelerometer.x = (int16_t)(buffer[0] << 8 | buffer[1]);
	ptr->rawAccelerometer.y = (int16_t)(buffer[2] << 8 | buffer[3]);
	ptr->rawAccelerometer.z = (int16_t)(buffer[4] << 8 | buffer[5]);

	// Gyroscope
	ptr->rawGyroscope.x = (int16_t)(buffer[6] << 8 | buffer[7]);
	ptr->rawGyroscope.y = (int16_t)(buffer[8] << 8 | buffer[9]);
	ptr->rawGyroscope.z = (int16_t)(buffer[10] << 8 | buffer[11]);

	// Temperature
	ptr->rawTemperature = buffer[12] << 8 | buffer[13];

	// Magnetometer
	ptr->rawMagnetometer.x = ((buffer[16] << 8) | (buffer[15] & 0xFF)); // Mag data is read little endian
	ptr->rawMagnetometer.y = ((buffer[18] << 8) | (buffer[17] & 0xFF));
	ptr->rawMagnetometer.z = ((buffer[20] << 8) | (buffer[19] & 0xFF));
}

vec3_float_t icm200948_get_gyroscope_data(icm200948_t *ptr)
{
	vec3_float_t output =
		{
			.x = ptr->rawGyroscope.x / ptr->gyroscopeFullScale,
			.y = ptr->rawGyroscope.y / ptr->gyroscopeFullScale,
			.z = ptr->rawGyroscope.z / ptr->gyroscopeFullScale,
		};
	return output;
}

vec3_float_t icm200948_get_accelerometer_data(icm200948_t *ptr)
{
	vec3_float_t output =
		{
			.x = ptr->rawAccelerometer.x / ptr->accelerometerFullScale,
			.y = ptr->rawAccelerometer.y / ptr->accelerometerFullScale,
			.z = ptr->rawAccelerometer.z / ptr->accelerometerFullScale,
		};
	return output;
}

vec3_float_t icm200948_get_magnetometer_data(icm200948_t *ptr)
{
	vec3_float_t output =
		{
			.x = ptr->rawMagnetometer.x * 0.15f,
			.y = ptr->rawMagnetometer.y * 0.15f,
			.z = ptr->rawMagnetometer.z * 0.15f,
		};
	return output;
}

float icm200948_get_temperature_data(icm200948_t *ptr)
{
	float tempature = (ptr->rawTemperature - ptr->roomTemperatureOffset) / ptr->tempSensitivity;
	return tempature;
}

// Initially used Adafruit's Adafruit_icm20x arduino library to get this working
icm200948_t *icm200949_init(i2c_inst_t *instance, uint8_t addr)
{
	icmDevice.i2cInstance = instance;
	icmDevice.addr = addr;
	icmDevice.tempSensitivity = 333.87;
	icmDevice.roomTemperatureOffset = 0;
	icm200948_t *ptr = &icmDevice;

	result = icm200949_reset_device(ptr);
	sleep_ms(20);

	// wake from sleep
	result = icm200949_wake_device(ptr);

	result = icm200949_reset_dmp(ptr);
	result = icm200949_enable_dmp(ptr);

	result = icm200949_set_bank(ptr, 2);

	result = icm200949_set_gyroscope_config(ptr, true, icm200948_gyroscope_full_scale_250dps, 1);

	result = icm200949_set_accelerometer_config(ptr, true, icm200948_accelerometer_full_scale_2g, 2);

	uint8_t gyroDivider = 1;
	result = icm200949_set_gyro_divider(ptr, gyroDivider);

	uint16_t accelDivider = 1;
	result = icm200949_set_accelerometer_divider(ptr, accelDivider);
	result = icm200949_set_bank(&icmDevice, 0);
	return ptr;
}

// void power_managment_
// void set