#include "sensor_task.h"

#include "FreeRTOS.h"
#include "semphr.h"
#include "task.h"

#ifdef NDEBUG
#undef NDEBUG
#endif
#include <assert.h>
#include <setjmp.h>
#include <string.h>

static TickType_t tick;
static unsigned cycles, initializations, services;
static bool cache_locked, missing_at_boot;
static bool imu_missing_at_boot, imu_fail_at_runtime;
static unsigned imu_retries;
static jmp_buf finished;

TickType_t xTaskGetTickCount(void)
{
    return tick;
}

SemaphoreHandle_t xSemaphoreCreateMutex(void)
{
    return &cache_locked;
}

int xSemaphoreTake(SemaphoreHandle_t handle, TickType_t timeout)
{
    (void)timeout;
    assert(handle == &cache_locked && !cache_locked);
    cache_locked = true;
    return pdTRUE;
}

int xSemaphoreGive(SemaphoreHandle_t handle)
{
    assert(handle == &cache_locked && cache_locked);
    cache_locked = false;
    return pdTRUE;
}

motor_device_status_t motor_device_read_feedback(motor_feedback_set_t *sample)
{
    assert(!cache_locked);
    ++cycles;
    sample->motor[0].valid = true;
    sample->motor[0].position = (int16_t)cycles;
    return MOTOR_DEVICE_OK;
}

static void check_feedback_during_imu(void)
{
    motor_feedback_set_t newest_motor, paired_motor;
    imu_feedback_t imu;
    pmw3901_feedback_t flow;
    assert(sensor_get_motor_feedback_snapshot(&newest_motor));
    assert(newest_motor.sequence == cycles && newest_motor.motor[0].position == (int16_t)cycles);
    assert(sensor_get_extended_feedback_snapshot(&paired_motor, &imu, &flow));
    assert(paired_motor.sequence == cycles - 1U && imu.sequence == paired_motor.sequence);
    assert(paired_motor.motor[0].position == (int16_t)(cycles - 1U));
    assert(imu.uptime_ms == (imu.valid ? paired_motor.uptime_ms + 1U : 0U));
}

bool imu_device_init(imu_device_t *device)
{
    assert(!cache_locked && !device->ready && imu_retries == 0U);
    assert(imu_missing_at_boot || imu_fail_at_runtime);
    assert(tick == (imu_missing_at_boot ? 1000U : 1020U));
    check_feedback_during_imu();
    ++imu_retries;
    device->ready = true;
    return true;
}

bool imu_device_read(imu_device_t *device, imu_raw_sample_t *sample)
{
    assert(!cache_locked && device->ready);
    check_feedback_during_imu();
    if (imu_fail_at_runtime && tick == 20U) {
        device->ready = false;
        return false;
    }
    sample->gyro_x = 123;
    ++tick; /* IMU I/O completes after the motor sample. */
    return true;
}

bool pmw3901_device_init(pmw3901_device_t *device)
{
    motor_feedback_set_t motor;
    imu_feedback_t imu;
    pmw3901_feedback_t flow;
    assert(sensor_get_extended_feedback_snapshot(&motor, &imu, &flow));
    assert(motor.sequence == cycles && motor.motor[0].valid);
    assert(imu.sequence == cycles && imu.valid);
    ++initializations;
    assert(initializations == 1U);
    assert(tick == (missing_at_boot ? 1001U : 1021U));
    assert(cycles == (missing_at_boot ? 51U : 52U));
    tick += 85U;  /* Synchronous initialization crosses four sensor periods. */
    ++device->feedback.epoch;
    device->feedback.state = PMW_READY;
    device->feedback.ready = true;
    return true;
}

bool pmw3901_device_service(pmw3901_device_t *device)
{
    assert(!cache_locked);
    ++services;
    if (services == 1U && !missing_at_boot) {
        assert(tick == (imu_missing_at_boot ? 0U : 1U));
        tick += 2U;
        device->feedback.ready = false;
        device->feedback.state = PMW_RETRY;
        return false;
    }
    assert(services == (missing_at_boot ? 1U : 2U));
    assert(tick == (missing_at_boot ? 1101U : 1121U));
    device->feedback.uptime_ms = ++tick;
    device->feedback.valid = true;
    return true;
}

void vTaskDelayUntil(TickType_t *previous, TickType_t increment)
{
    motor_feedback_set_t motor;
    imu_feedback_t imu;
    pmw3901_feedback_t flow;
    assert(increment == 20U && *previous + increment > tick);
    assert(sensor_get_extended_feedback_snapshot(&motor, &imu, &flow));
    assert(motor.sequence == cycles && imu.sequence == cycles);
    assert(motor.motor[0].position == (int16_t)cycles);
    const bool imu_expected = (!imu_missing_at_boot || tick >= 1000U) &&
                              (!imu_fail_at_runtime || tick < 20U || tick >= 1020U);
    assert(imu.ready == imu_expected && imu.valid == imu_expected);
    assert(imu.raw.gyro_x == (imu_expected ? 123 : 0));
    assert(imu.uptime_ms == (imu_expected ? motor.uptime_ms + 1U : 0U));
    if (initializations == 0U) {
        assert(!flow.ready && flow.state == PMW_RETRY);
    }
    if (flow.valid) {
        assert(flow.ready && flow.epoch == 2U);
        assert(flow.uptime_ms == imu.uptime_ms + 1U);
        longjmp(finished, 1);
    }
    *previous += increment;
    tick = *previous;
}

int main(int argc, char **argv)
{
    static sensor_devices_t devices;
    missing_at_boot = argc > 1 && strcmp(argv[1], "missing-at-boot") == 0;
    imu_missing_at_boot = argc > 1 && strcmp(argv[1], "imu-missing-at-boot") == 0;
    imu_fail_at_runtime = argc > 1 && strcmp(argv[1], "imu-fail-at-runtime") == 0;
    devices.imu.ready = !imu_missing_at_boot;
    devices.optical_flow.feedback.epoch = 1U;
    devices.optical_flow.feedback.ready = !missing_at_boot;
    devices.optical_flow.feedback.state = missing_at_boot ? PMW_RETRY : PMW_READY;
    assert(feedback_buffer_init(&devices));

    motor_feedback_set_t motor;
    imu_feedback_t imu;
    pmw3901_feedback_t flow;
    assert(sensor_get_extended_feedback_snapshot(&motor, &imu, &flow));
    assert(flow.epoch == 1U && flow.ready == devices.optical_flow.feedback.ready);
    assert(flow.state == devices.optical_flow.feedback.state);
    assert(imu.ready == devices.imu.ready && !imu.valid);

    if (setjmp(finished) == 0) {
        sensor_task(&devices);
        assert(0);
    }
    assert(cycles == (missing_at_boot ? 52U : 53U));
    assert(imu_retries == (imu_missing_at_boot || imu_fail_at_runtime ? 1U : 0U));
    return 0;
}
