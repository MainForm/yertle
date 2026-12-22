#ifndef YERTLE_PWM_CONTRACT_H
#define YERTLE_PWM_CONTRACT_H
/* Shared byte contract mirrored by the active policy bundle API header.
 * No packed structs, host endianness, implicit arming or motor I/O. */
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#define YPWM_ENTER_REGISTER_WRITE_MESSAGE 0x10U
#define YPWM_EXIT_REGISTER_WRITE_MESSAGE 0x11U
#define YPWM_REGISTER_WRITE_CAPABILITY 0x00004000UL
#define YPWM_DIRECT_MESSAGE 0x0fU
#define YPWM_DIRECT_LENGTH 24U
#define YPWM_DIRECT_CAPABILITY 0x00000020UL
#define YPWM_CALIBRATED_POSITION_CAPABILITY 0x00000400UL
#define YPWM_CAPABILITY 0x00000008UL
#define YPWM_REGISTER_MODE_CAPABILITY 0x00002000UL
#define YPWM_IDLE_MONITOR_CAPABILITY 0x00000010UL
/* EVENT7 detail v2 keeps six64-byte ID-pair payloads. Header18B:
 * event7,version2,sensor_sequence u32,output_uptime_ms u32,target_sequence u16,
 * first_id u8,count2 u8,actual_PID_dt_ms u32. Two23B axis records:
 * reference,error,P,I,D float32 LE; PWM i16 LE; flags u8, no padding.
 * Legacy v1 used16B header (dt u8+reserved) and two24B axis records.
 * Contributions precede polarity. Flags: valid1, duty-clipped2, reserved4,
 * I-clamped8, antiwindup16, negative-polarity32, reset64. Invalid axes zero.
 * EVENT8 stats remains version1/length28: uptime,published,coalesced,
 * completed,TXfailures,last_sensor_sequence u32 LE. These are software
 * commands, not measured motor torque/current/PWM. No extra traffic length. */
#define YPWM_PID_DETAIL_EVENT 7U
/* EVENT10/v1: result u8, reserved u8, cycle/sample/sensor_ms u32,
 * target_sequence/motor_mask u16, dt/calculated_ms/output_done_ms/dropped u32,
 * then 12 signed, post-polarity PWM values in motor ID order (i16 LE).
 * Result is the drive attempt status, not a servo readback. */
#define YPWM_PID_OUTPUT_EVENT 10U
#define YPWM_PID_OUTPUT_SCHEMA 1U
#define YPWM_PID_OUTPUT_LENGTH 60U
#define YPWM_PID_OUTPUT_DUTY_OFFSET 36U
#define YPWM_PID_STATS_EVENT 8U
#define YPWM_PID_DETAIL_SCHEMA 2U
#define YPWM_PID_DETAIL_LENGTH 64U
#define YPWM_PID_STATS_LENGTH 28U
#define YPWM_PID_DETAIL_CAPABILITY 0x00000800UL
#define YPWM_EVENT_CODE 4U
#define YPWM_SCHEMA 3U
#define YPWM_STATUS_LENGTH 38U
#define YPWM_MOTOR_COUNT 12U
#define YPWM_ALL_MASK 0x0fffU
#define YPWM_POSITION 0U
#define YPWM_PID 1U
/* Untuned controller output ceiling, not calibrated torque/current. */
#define YPWM_DUTY_LIMIT 1000
/* Status field: zero indicates that following-error shutdown is disabled. */
#define YPWM_FOLLOWING_ERROR_LIMIT 0U
#define YPWM_STATUS_PERIOD_MS 100U
#define YPWM_STATUS_PHASE_FAILED 6U
/* Wire phase 1 reports position READY/ACTIVE. */
enum motor_control_phase
{
    MOTOR_CONTROL_BOOT = 0,
    MOTOR_CONTROL_READY = 3,
    MOTOR_CONTROL_ACTIVE,
    MOTOR_CONTROL_STOPPING,
    MOTOR_CONTROL_FAILED = YPWM_STATUS_PHASE_FAILED,
    MOTOR_CONTROL_REGISTER_WRITE = 10
};
enum ypwm_reason
{
    YPWM_REASON_NONE,
    YPWM_REASON_RELEASE,
    YPWM_REASON_TTL,
    YPWM_REASON_SENSOR,
    YPWM_REASON_CURRENT,
    YPWM_REASON_TRAVEL,
    YPWM_REASON_SPEED,
    YPWM_REASON_DRIVER,
    YPWM_REASON_LINK,
    YPWM_REASON_SESSION,
    YPWM_REASON_MODE,
    YPWM_REASON_THERMAL_VOLTAGE,
    YPWM_REASON_DEADLINE,
    YPWM_REASON_FLASH_READ,
    YPWM_REASON_ROLLBACK_FAILED,
    YPWM_REASON_CALIBRATION,
    YPWM_REASON_MODE_MIXED,
    YPWM_REASON_MODE_UNVERIFIED
};
enum ypwm_error
{
    YPWM_OK = 0,
    YPWM_INVALID_STATE = 5,
    YPWM_INVALID_PAYLOAD = 8,
    YPWM_BUSY = 11,
    YPWM_MODE_FAILED = 14,
    YPWM_STALE_EPOCH = 18,
    YPWM_OLD_COMMAND = 19,
    YPWM_FLASH_READ_FAILED = 20,
    YPWM_ROLLBACK_FAILED = 21,
    YPWM_PWM_MODE_REQUIRED = 22,
    YPWM_REGISTER_WRITE_ACTIVE = 23,
    YPWM_REGISTER_WRITE_REQUIRED = 24,
    YPWM_TORQUE_OFF_UNVERIFIED = 25
};
static inline uint16_t ypwm_u16(const uint8_t *p)
{
    return (uint16_t)p[0] | (uint16_t)((uint16_t)p[1] << 8);
}
static inline uint32_t ypwm_u32(const uint8_t *p)
{
    return (uint32_t)ypwm_u16(p) | ((uint32_t)ypwm_u16(p + 2) << 16);
}
static inline void ypwm_put16(uint8_t *p, uint16_t v)
{
    p[0] = (uint8_t)v;
    p[1] = (uint8_t)(v >> 8);
}
static inline void ypwm_put32(uint8_t *p, uint32_t v)
{
    ypwm_put16(p, (uint16_t)v);
    ypwm_put16(p + 2, (uint16_t)(v >> 16));
}
static inline bool ypwm_single(uint16_t m)
{
    return m && !(m & (uint16_t)(m - 1U)) && !(m & ~YPWM_ALL_MASK);
}
static inline bool ypwm_mask(uint16_t m)
{
    return m && !(m & ~YPWM_ALL_MASK);
}
static inline bool ypwm_motor_selected(uint16_t mask, uint8_t id)
{
    return id >= 1U && id <= YPWM_MOTOR_COUNT && (mask & (1U << (id - 1U)));
}
/* Expected 0x21 value for the selected robot control backend. */
static inline uint8_t ypwm_expected_servo_mode(uint8_t backend)
{
    return backend == YPWM_PID ? 2U : 0U;
}
/* Host int16 two's complement is NOT the servo's signed-magnitude wire value. */
static inline uint16_t ypwm_servo_word(int16_t v)
{
    const int32_t w = v;
    return (uint16_t)(w < 0 ? (-w) | 0x0400 : w);
}
#endif
