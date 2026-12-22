#ifndef IMU_DEVICE_H
#define IMU_DEVICE_H

#include <stdbool.h>
#include <stdint.h>

/* MPU-6050 raw values at +/-2 g and +/-250 deg/s. */
typedef struct
{
    int16_t accel_x;
    int16_t accel_y;
    int16_t accel_z;
    int16_t temperature;
    int16_t gyro_x;
    int16_t gyro_y;
    int16_t gyro_z;
} imu_raw_sample_t;

typedef struct
{
    uint32_t sequence, transfer_us, stage_us;
    uint16_t sr1, sr2, cr1, pin_levels;
    uint8_t operation, stage, reason, reg, detail;
} imu_i2c_failure_t;

typedef struct
{
    bool ready;
    imu_i2c_failure_t failure;
} imu_device_t;

/* Hardware I2C1 on PB6=SCL, PB7=SDA with 3.3 V pull-ups.
 * Call after board clock setup, before scheduling or from the sensor task. */
bool imu_device_init(imu_device_t *device);
/* A failed transfer clears device->ready until the next successful probe. */
bool imu_device_read(imu_device_t *device, imu_raw_sample_t *sample);

#endif /* IMU_DEVICE_H */
