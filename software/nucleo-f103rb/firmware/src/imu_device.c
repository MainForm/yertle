#include "imu_device.h"
#include "imu_i2c.h"

#include <stddef.h>

#define MPU_ADDRESS 0x68U
#define REG_SMPLRT_DIV 0x19U
#define REG_CONFIG 0x1AU
#define REG_GYRO_CONFIG 0x1BU
#define REG_ACCEL_CONFIG 0x1CU
#define REG_ACCEL_XOUT_H 0x3BU
#define REG_PWR_MGMT_1 0x6BU
#define REG_WHO_AM_I 0x75U

static int16_t unpack_be16(const uint8_t *data)
{
    return (int16_t)(((uint16_t)data[0] << 8U) | data[1]);
}

bool imu_device_init(imu_device_t *device)
{
    device->ready = false;
    if (!imu_i2c_init())
    {
        device->failure = imu_i2c_last_failure();
        return false;
    }

    uint8_t who_am_i = 0U;
    if (!imu_i2c_read(MPU_ADDRESS, REG_WHO_AM_I, &who_am_i, 1U))
    {
        device->failure = imu_i2c_last_failure();
        return false;
    }
    if (who_am_i != MPU_ADDRESS)
    {
        imu_i2c_unexpected_identity(who_am_i);
        device->failure = imu_i2c_last_failure();
        return false;
    }
    device->ready = imu_i2c_write(MPU_ADDRESS, REG_PWR_MGMT_1, 0x01U)
                    && imu_i2c_write(MPU_ADDRESS, REG_CONFIG, 0x03U)
                    && imu_i2c_write(MPU_ADDRESS, REG_SMPLRT_DIV, 0x09U)
                    && imu_i2c_write(MPU_ADDRESS, REG_GYRO_CONFIG, 0x00U)
                    && imu_i2c_write(MPU_ADDRESS, REG_ACCEL_CONFIG, 0x00U);
    if (!device->ready)
    {
        device->failure = imu_i2c_last_failure();
    }
    return device->ready;
}

bool imu_device_read(imu_device_t *device, imu_raw_sample_t *sample)
{
    uint8_t bytes[14];
    if (sample == NULL || !device->ready)
    {
        return false;
    }
    if (!imu_i2c_read(MPU_ADDRESS, REG_ACCEL_XOUT_H, bytes, sizeof(bytes)))
    {
        device->failure = imu_i2c_last_failure();
        device->ready = false;
        return false;
    }
    sample->accel_x = unpack_be16(&bytes[0]);
    sample->accel_y = unpack_be16(&bytes[2]);
    sample->accel_z = unpack_be16(&bytes[4]);
    sample->temperature = unpack_be16(&bytes[6]);
    sample->gyro_x = unpack_be16(&bytes[8]);
    sample->gyro_y = unpack_be16(&bytes[10]);
    sample->gyro_z = unpack_be16(&bytes[12]);
    return true;
}
