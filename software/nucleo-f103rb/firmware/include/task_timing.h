#ifndef TASK_TIMING_H
#define TASK_TIMING_H

#include <stdbool.h>
#include <stdint.h>

#define TASK_TIMING_MESSAGE 0x94U
#define TASK_TIMING_PAYLOAD_SIZE 64U
#define TASK_TIMING_REQUEST 0x04U
#define TASK_TIMING_CAPABILITY 0x00020000UL
#define TASK_TIMING_PHASES 6U

typedef enum
{
    TIMING_SENSOR,
    TIMING_ACTUATOR,
    TIMING_HOST,
    TIMING_TASK_COUNT
} task_timing_id_t;
enum
{
    TIMING_IMU_FAILURE = 1U,
    TIMING_OPTICAL_FAILURE = 2U
};
enum
{
    SENSOR_MOTOR,
    SENSOR_MOTOR_CACHE,
    SENSOR_IMU_INIT,
    SENSOR_IMU_READ,
    SENSOR_IMU_CACHE,
    SENSOR_OPTICAL
};
enum
{
    ACTUATOR_DISPATCH,
    ACTUATOR_BOOT,
    ACTUATOR_FEEDBACK,
    ACTUATOR_PID,
    ACTUATOR_OUTPUT,
    ACTUATOR_STOP
};
enum
{
    HOST_SAFETY,
    HOST_RESULT_TX,
    HOST_RX,
    HOST_REGISTER,
    HOST_CONTROL,
    HOST_REPORT
};

#if defined(STM32F103xB) || defined(TASK_TIMING_TEST)
void task_timing_register(task_timing_id_t id, const void *handle);
void task_timing_switched_in(const void *handle);
void task_timing_switched_out(void);
void task_timing_begin(task_timing_id_t id, unsigned phase);
void task_timing_phase(task_timing_id_t id, unsigned phase);
void task_timing_end(task_timing_id_t id, uint8_t failure_flags);
/* Directly encodes a stable snapshot. Zero denotes unavailable/no new sample. */
uint32_t task_timing_encode(task_timing_id_t id, bool failure, uint32_t after,
                            uint8_t payload[TASK_TIMING_PAYLOAD_SIZE]);
#else
static inline void task_timing_begin(task_timing_id_t id, unsigned phase)
{
    (void)id;
    (void)phase;
}
static inline void task_timing_phase(task_timing_id_t id, unsigned phase)
{
    (void)id;
    (void)phase;
}
static inline void task_timing_end(task_timing_id_t id, uint8_t flags)
{
    (void)id;
    (void)flags;
}
static inline uint32_t task_timing_encode(task_timing_id_t id, bool failure, uint32_t after,
                                          uint8_t payload[TASK_TIMING_PAYLOAD_SIZE])
{
    (void)id;
    (void)failure;
    (void)after;
    (void)payload;
    return 0U;
}
#endif

#endif
