#include "task_timing.h"

#include <assert.h>

static uint32_t now_cycles;
uint32_t task_timing_test_cycles(void) { return now_cycles; }

static void advance(uint32_t us) { now_cycles += 64U * us; }

static uint32_t u32(const uint8_t *p)
{
    return (uint32_t)p[0] | ((uint32_t)p[1] << 8U) |
           ((uint32_t)p[2] << 16U) | ((uint32_t)p[3] << 24U);
}

int main(void)
{
    static int sensor, actuator;
    uint8_t frame[TASK_TIMING_PAYLOAD_SIZE];
    task_timing_register(TIMING_SENSOR, &sensor);
    task_timing_register(TIMING_ACTUATOR, &actuator);
    assert(!task_timing_encode(TIMING_SENSOR, false, 0U, frame));

    now_cycles = UINT32_MAX - 1000U;
    task_timing_switched_in(&sensor);
    task_timing_begin(TIMING_SENSOR, SENSOR_MOTOR);
    advance(10U);
    task_timing_phase(TIMING_SENSOR, SENSOR_IMU_READ);
    advance(5U);
    task_timing_switched_out();
    task_timing_switched_in(&actuator);
    task_timing_begin(TIMING_ACTUATOR, ACTUATOR_DISPATCH);
    advance(400U);
    task_timing_end(TIMING_ACTUATOR, 0U);
    task_timing_switched_out();
    task_timing_switched_in(&sensor);
    advance(40U);
    task_timing_phase(TIMING_SENSOR, SENSOR_MOTOR);
    advance(2U);
    task_timing_end(TIMING_SENSOR, TIMING_IMU_FAILURE);
    assert(task_timing_encode(TIMING_SENSOR, true, 0U, frame) == 1U);
    assert(frame[0] == 1U && frame[1] == TIMING_SENSOR && frame[2] == 0x81U);
    assert(frame[3] == ((1U << SENSOR_MOTOR) | (1U << SENSOR_IMU_READ)));
    assert(u32(frame + 8) == 457U && u32(frame + 12) == 57U);
    assert(u32(frame + 16) == 12U && u32(frame + 20) == 12U);
    assert(u32(frame + 40) == 445U && u32(frame + 44) == 45U);
    assert(task_timing_encode(TIMING_ACTUATOR, false, 0U, frame) == 1U);
    assert(u32(frame + 8) == 400U && u32(frame + 12) == 400U);
    task_timing_begin(TIMING_SENSOR, SENSOR_MOTOR);
    advance(5U);
    task_timing_end(TIMING_SENSOR, 0U);
    assert(task_timing_encode(TIMING_SENSOR, false, 1U, frame) == 2U);
    assert(task_timing_encode(TIMING_SENSOR, true, 0U, frame) == 1U);
    assert(!task_timing_encode(TIMING_SENSOR, true, 1U, frame));
    return 0;
}
