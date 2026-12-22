#include "pwm_control.h"
#include "motor_control.h"
#include "task_timing.h"
#include "motor_safe_stop.h"
#include "position_pid.h"
#include "calibration_store.h"
#include "sensor_task.h"
#include "host_protocol.h"
#include "FreeRTOS.h"
#include "task.h"
#include <string.h>
typedef struct
{
    motor_target_set_t targets;
    uint32_t accepted_ms;
} motor_position_target_t;

typedef struct
{
    uint8_t backend, phase, reason, result, register_write_id;
    uint16_t mask, verified, unknown, torque, feedback_age_ms;
    uint16_t position_modes, pwm_modes;
    uint32_t generation, command_count, raw_accepted_ms, status_ms;
    motor_position_target_t position_target;
    int16_t sent[12];
    int16_t raw[12];
    uint16_t raw_request;
    uint8_t raw_result;
    bool direct, raw_pending, raw_result_pending, raw_preview, pid_restart;
    bool arm_allowed, dirty, ever_command, register_check_pending;
} control_context;
static control_context p;
/* These numerical states belong exclusively to the actuator task. */
static position_pid_t axes[12];
static uint32_t last_sample, last_feedback_ms;
static uint8_t tx_failures;
/* Actuator-owned: one snapshot cannot count as several hot samples. */
static uint32_t thermal_sequence;
static uint8_t hot_samples[12];
/* Actuator-owned shutdown. Repeated host/fault requests must not restart it. */
static motor_safe_stop_t returning;
static int16_t return_pwm[YERTLE_MOTOR_COUNT];
static int16_t return_prev_position[YERTLE_MOTOR_COUNT];
static bool return_velocity_ready;
/* EVENT9/v1: stage1 returning,2 centered,3 ineligible,4 feedback,
 * 5 voltage,6 repeated-hot,7 stalled,8 timeout,9 PID,10 motor TX.
 * Existing EVENT envelope, no new command message or motor transaction. */
static uint8_t stop_detail[20];
static bool stop_detail_pending;
static uint32_t stop_detail_ms;
/* Failure details persist independently of coalescing v1 status updates. */
static uint8_t stop_snapshot[3][YPWM_STOP_SNAPSHOT_LENGTH];
static uint8_t stop_snapshot_next, stop_snapshot_count;
static uint16_t stop_snapshot_dropped;
bool pwm_control_stop_snapshot(uint8_t out[YPWM_STOP_SNAPSHOT_LENGTH])
{
    taskENTER_CRITICAL();
    bool ready = stop_snapshot_count != 0;
    if (ready)
    {
        (void)memcpy(out, stop_snapshot[stop_snapshot_next], YPWM_STOP_SNAPSHOT_LENGTH);
    }
    taskEXIT_CRITICAL();
    return ready;
}
void pwm_control_stop_snapshot_result(bool sent)
{
    if (!sent)
    {
        return;
    }
    taskENTER_CRITICAL();
    if (stop_snapshot_count)
    {
        ++stop_snapshot_next;
        --stop_snapshot_count;
    }
    taskEXIT_CRITICAL();
}
static uint16_t stop_saturate_ms(uint32_t value)
{
    return value > 65535U ? 65535U : (uint16_t)value;
}
static void capture_stop_failure(const motor_safe_stop_t *stop, uint32_t now_ms, const void *mode)
{
    const control_context *s = mode;
    taskENTER_CRITICAL();
    if (stop_snapshot_count)
    {
        if (stop_snapshot_dropped != UINT16_MAX)
        {
            ++stop_snapshot_dropped;
        }
        taskEXIT_CRITICAL();
        return;
    }
    for (unsigned part = 0; part < 3; ++part)
    {
        uint8_t *b = stop_snapshot[part];
        (void)memset(b, 0, YPWM_STOP_SNAPSHOT_LENGTH);
        b[0] = 9;
        b[1] = 2;
        b[2] = (uint8_t)stop->outcome;
        b[3] = (uint8_t)part;
        b[4] = stop->failure_motor;
        b[5] = stop->diagnostic_valid ? 1U : 0U;
        ypwm_put32(b + 6, stop->started_ms);
        ypwm_put16(b + 10, stop_saturate_ms(now_ms - stop->started_ms));
        ypwm_put16(b + 12, stop_snapshot_dropped);
        ypwm_put16(b + 14, stop->diagnostic_valid
                               ? stop_saturate_ms(now_ms - stop->diagnostic_sample_ms)
                               : UINT16_MAX);
        for (unsigned n = 0; n < 4; ++n)
        {
            unsigned i = part * 4 + n;
            uint8_t *v = b + 16 + n * 12;
            ypwm_put16(v, stop->diagnostic_valid ? (uint16_t)stop->diagnostic_position[i]
                                                 : UINT16_MAX);
            ypwm_put16(v + 2, stop->best_error[i]);
            ypwm_put16(v + 4, stop_saturate_ms(now_ms - stop->last_progress_ms[i]));
            ypwm_put16(v + 6, UINT16_MAX);
            ypwm_put16(v + 8, s->backend == YPWM_PID ? (uint16_t)s->sent[i] : 0x8000U);
            v[10] = stop->diagnostic_valid ? stop->diagnostic_voltage[i] : 0xffU;
            v[11] = stop->diagnostic_valid ? stop->diagnostic_temperature[i] : 0xffU;
        }
    }
    stop_snapshot_next = 0;
    stop_snapshot_count = 3;
    taskEXIT_CRITICAL();
}
static void publish_stop(uint8_t reason, uint16_t torque, uint16_t unknown, uint32_t now_ms,
                         bool force)
{
    if (!force && now_ms - stop_detail_ms < 200U)
    {
        return;
    }
    taskENTER_CRITICAL();
    stop_detail_ms = now_ms;
    stop_detail[0] = 9;
    stop_detail[1] = 1;
    stop_detail[2] = (uint8_t)returning.outcome;
    stop_detail[3] = reason;
    ypwm_put32(stop_detail + 4, now_ms);
    ypwm_put32(stop_detail + 8, now_ms - returning.started_ms);
    ypwm_put16(stop_detail + 12, returning.max_error);
    stop_detail[14] = returning.settled;
    stop_detail[15] = 0;
    ypwm_put16(stop_detail + 16, torque);
    ypwm_put16(stop_detail + 18, unknown);
    stop_detail_pending = true;
    taskEXIT_CRITICAL();
}
bool pwm_control_stop_detail(uint8_t b[20])
{
    taskENTER_CRITICAL();
    const bool available = stop_detail_pending;
    if (available)
    {
        (void)memcpy(b, stop_detail, 20);
        stop_detail_pending = false;
    }
    taskEXIT_CRITICAL();
    return available;
}
static bool temperature_trip(const motor_feedback_set_t *f)
{
    const bool new_sample = f->sequence != thermal_sequence;
    if (new_sample && (!thermal_sequence || f->sequence - thermal_sequence != 1U))
    {
        (void)memset(hot_samples, 0, sizeof hot_samples);
    }
    thermal_sequence = f->sequence;
    bool trip = false;
    for (unsigned i = 0; i < 12; ++i)
    {
        if (f->motor[i].temperature < 60U)
        {
            hot_samples[i] = 0;
        }
        else if (new_sample && hot_samples[i] < 3U)
        {
            ++hot_samples[i];
        }
        if (hot_samples[i] >= 3U)
        {
            trip = true;
        }
    }
    return trip;
}
static uint32_t milliseconds(void)
{
    return (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
}
/* A compact record for each complete PID calculation, independent of detailed
 * trace coalescing. The actuator never waits for the host or reads the bus here. */
#define PID_OUTPUT_QUEUE_CAPACITY 4U
static uint8_t pid_output_queue[PID_OUTPUT_QUEUE_CAPACITY][YPWM_PID_OUTPUT_LENGTH];
static unsigned pid_output_head, pid_output_count;
static uint32_t pid_output_cycle, pid_output_dropped;

static void publish_pid_output(const control_context *s, const motor_feedback_set_t *feedback,
                               uint32_t dt_ms, const int16_t duty[YERTLE_MOTOR_COUNT],
                               uint32_t calculated_ms, uint32_t output_done_ms, uint8_t result)
{
    taskENTER_CRITICAL();
    ++pid_output_cycle;
    if (pid_output_count == PID_OUTPUT_QUEUE_CAPACITY)
    {
        ++pid_output_dropped;
        taskEXIT_CRITICAL();
        return;
    }

    const unsigned tail = (pid_output_head + pid_output_count) % PID_OUTPUT_QUEUE_CAPACITY;
    uint8_t *b = pid_output_queue[tail];
    b[0] = YPWM_PID_OUTPUT_EVENT;
    b[1] = YPWM_PID_OUTPUT_SCHEMA;
    b[2] = result;
    b[3] = 0U;
    ypwm_put32(b + 4, pid_output_cycle);
    ypwm_put32(b + 8, feedback->sequence);
    ypwm_put32(b + 12, feedback->uptime_ms);
    ypwm_put16(b + 16, (uint16_t)s->position_target.targets.sequence);
    ypwm_put16(b + 18, s->mask);
    ypwm_put32(b + 20, dt_ms);
    ypwm_put32(b + 24, calculated_ms);
    ypwm_put32(b + 28, output_done_ms);
    for (unsigned i = 0; i < YERTLE_MOTOR_COUNT; ++i)
    {
        ypwm_put16(b + YPWM_PID_OUTPUT_DUTY_OFFSET + 2U * i, (uint16_t)duty[i]);
    }
    ++pid_output_count;
    taskEXIT_CRITICAL();
}

bool pwm_control_take_pid_output(uint8_t b[YPWM_PID_OUTPUT_LENGTH])
{
    taskENTER_CRITICAL();
    const bool available = pid_output_count != 0U;
    if (available)
    {
        (void)memcpy(b, pid_output_queue[pid_output_head], YPWM_PID_OUTPUT_LENGTH);
        ypwm_put32(b + 32, pid_output_dropped);
        pid_output_head = (pid_output_head + 1U) % PID_OUTPUT_QUEUE_CAPACITY;
        --pid_output_count;
    }
    taskEXIT_CRITICAL();
    return available;
}

void pwm_control_pid_output_tx_failed(void)
{
    taskENTER_CRITICAL();
    ++pid_output_dropped;
    taskEXIT_CRITICAL();
}

/* Two bounded snapshots: actuator publishes latest, host drains a frozen set.
 * No allocation, motor queries, queue wait or host UART from the actuator.
 * Slow host consumes newest pending set; counted coalescing cannot stop PID. */
typedef struct
{
    uint8_t frame[6][YPWM_PID_DETAIL_LENGTH];
} pid_trace_set;
static pid_trace_set trace_latest, trace_active;
static bool trace_pending, trace_draining;
static uint8_t trace_chunk;
static uint32_t trace_published, trace_coalesced, trace_completed, trace_tx_failed, trace_stats_ms;
static void trace_float(uint8_t *b, float value)
{
    uint32_t word;
    (void)memcpy(&word, &value, 4);
    ypwm_put32(b, word);
}
/* Called under the existing successful-output commit critical section. */
static void publish_pid_trace(const control_context *s, const motor_feedback_set_t *f,
                              uint32_t now_ms, uint32_t dt_ms)
{
    if (trace_pending)
    {
        ++trace_coalesced;
    }
    for (unsigned pair = 0; pair < 6; ++pair)
    {
        uint8_t *b = trace_latest.frame[pair];
        (void)memset(b, 0, 64);
        b[0] = YPWM_PID_DETAIL_EVENT;
        b[1] = YPWM_PID_DETAIL_SCHEMA;
        ypwm_put32(b + 2, f->sequence);
        ypwm_put32(b + 6, now_ms);
        ypwm_put16(b + 10, (uint16_t)s->position_target.targets.sequence);
        b[12] = (uint8_t)(pair * 2U + 1U);
        b[13] = 2;
        ypwm_put32(b + 14, dt_ms);
        for (unsigned j = 0; j < 2; ++j)
        {
            const unsigned i = pair * 2U + j;
            if (!(s->mask & (1U << i)))
            {
                continue;
            }
            uint8_t *r = b + 18 + j * 23;
            const position_pid_t *a = &axes[i];
            trace_float(r, a->reference);
            trace_float(r + 4, a->trace_error);
            trace_float(r + 8, a->trace_p);
            trace_float(r + 12, a->integral);
            trace_float(r + 16, a->trace_d);
            ypwm_put16(r + 20, (uint16_t)p.sent[i]);
            r[22] = a->trace_flags;
        }
    }
    ++trace_published;
    trace_pending = true;
}
bool pwm_control_pid_detail(uint8_t b[YPWM_PID_DETAIL_LENGTH])
{
    taskENTER_CRITICAL();
    if (!trace_draining && trace_pending)
    {
        trace_active = trace_latest;
        trace_pending = false;
        trace_draining = true;
        trace_chunk = 0;
    }
    const bool available = trace_draining;
    if (available)
    {
        (void)memcpy(b, trace_active.frame[trace_chunk], 64);
    }
    taskEXIT_CRITICAL();
    return available;
}
void pwm_control_pid_detail_result(bool sent)
{
    taskENTER_CRITICAL();
    if (trace_draining)
    {
        if (!sent)
        {
            ++trace_tx_failed;
            trace_draining = false;
        } /* discard incomplete set, never retry stale logs */
        else if (++trace_chunk == 6)
        {
            ++trace_completed;
            trace_draining = false;
        }
    }
    taskEXIT_CRITICAL();
}
bool pwm_control_pid_stats(uint8_t b[YPWM_PID_STATS_LENGTH])
{
    const uint32_t now_ms = milliseconds();
    taskENTER_CRITICAL();
    if (!trace_published || now_ms - trace_stats_ms < 1000U)
    {
        taskEXIT_CRITICAL();
        return false;
    }
    trace_stats_ms = now_ms;
    b[0] = YPWM_PID_STATS_EVENT;
    b[1] = 1;
    b[2] = b[3] = 0; /* stats layout remains version1 */
    ypwm_put32(b + 4, now_ms);
    ypwm_put32(b + 8, trace_published);
    ypwm_put32(b + 12, trace_coalesced);
    ypwm_put32(b + 16, trace_completed);
    ypwm_put32(b + 20, trace_tx_failed);
    ypwm_put32(b + 24, last_sample);
    taskEXIT_CRITICAL();
    return true;
}

static control_context snapshot(void)
{
    control_context s;
    taskENTER_CRITICAL();
    s = p;
    taskEXIT_CRITICAL();
    return s;
}
/* Output guards must not copy the goal/PWM arrays onto nested task stacks. */
static bool raw_current(uint8_t phase, uint16_t request)
{
    taskENTER_CRITICAL();
    const bool ok = p.phase == phase && p.raw_pending && p.raw_request == request;
    taskEXIT_CRITICAL();
    return ok;
}
static bool phase_current(uint8_t phase)
{
    taskENTER_CRITICAL();
    const bool ok = p.phase == phase;
    taskEXIT_CRITICAL();
    return ok;
}
void motor_control_init(void)
{
    (void)memset(axes, 0, sizeof axes);
    last_sample = last_feedback_ms = 0;
    tx_failures = 0U;
    thermal_sequence = 0;
    (void)memset(hot_samples, 0, sizeof hot_samples);
    (void)memset(&returning, 0, sizeof returning);
    stop_detail_pending = false;
    stop_detail_ms = 0;
    pid_output_head = pid_output_count = 0U;
    pid_output_cycle = pid_output_dropped = 0U;
    trace_pending = trace_draining = false;
    trace_chunk = 0;
    trace_published = trace_coalesced = trace_completed = trace_tx_failed = trace_stats_ms = 0;
    taskENTER_CRITICAL();
    (void)memset(&p, 0, sizeof p);
    p.phase = MOTOR_CONTROL_BOOT;
    p.backend = YPWM_POSITION;
    p.mask = p.unknown = YPWM_ALL_MASK;
    p.dirty = true;
    taskEXIT_CRITICAL();
}
void motor_control_on_armed(void)
{
    taskENTER_CRITICAL();
    if (p.phase == MOTOR_CONTROL_READY && p.register_write_id == 0U)
    {
        p.ever_command = false;
        p.pid_restart = p.backend == YPWM_PID;
    }
    taskEXIT_CRITICAL();
}

bool motor_control_position_ready(void)
{
    taskENTER_CRITICAL();
    const bool ready =
        p.backend == YPWM_POSITION && p.phase == MOTOR_CONTROL_READY && p.register_write_id == 0U;
    taskEXIT_CRITICAL();
    return ready;
}

/* Caller holds the critical section. */
static bool accepts_targets(void)
{
    return p.register_write_id == 0U && p.arm_allowed
           && (p.phase == MOTOR_CONTROL_READY || p.phase == MOTOR_CONTROL_ACTIVE);
}

bool motor_control_accepts_targets(void)
{
    taskENTER_CRITICAL();
    const bool accepted = accepts_targets();
    taskEXIT_CRITICAL();
    return accepted;
}

static bool calibration_ready(uint16_t mask)
{
    uint16_t raw;
    int16_t steps;
    for (unsigned i = 0; i < 12; ++i)
    {
        if ((mask & (1U << i)) && !calibration_cache_get((uint8_t)(i + 1U), &raw, &steps))
        {
            return false;
        }
    }
    return true;
}
bool motor_control_can_arm(void)
{
    const control_context s = snapshot();
    return s.phase == MOTOR_CONTROL_READY && s.register_write_id == 0U && s.arm_allowed
           && !s.unknown && (s.backend == YPWM_POSITION || calibration_ready(s.mask));
}
/* Called with the critical section held after confirming torque OFF. */
static void publish_uniform_mode(void)
{
    const bool uniform = p.position_modes == YPWM_ALL_MASK || p.pwm_modes == YPWM_ALL_MASK;
    p.verified = p.position_modes | p.pwm_modes;
    p.arm_allowed = uniform && p.unknown == 0U;
    p.phase = p.arm_allowed ? MOTOR_CONTROL_READY : MOTOR_CONTROL_FAILED;
    if (uniform)
    {
        p.backend = p.pwm_modes == YPWM_ALL_MASK ? YPWM_PID : YPWM_POSITION;
    }
    p.result = p.arm_allowed ? YPWM_OK : YPWM_MODE_FAILED;
    p.reason = p.arm_allowed                 ? YPWM_REASON_NONE
               : p.unknown                   ? YPWM_REASON_MODE
               : p.verified == YPWM_ALL_MASK ? YPWM_REASON_MODE_MIXED
                                             : YPWM_REASON_MODE_UNVERIFIED;
    p.dirty = true;
}

static void begin_stop(uint8_t reason)
{
    taskENTER_CRITICAL();
    if (p.raw_pending)
    {
        p.raw_pending = false;
        p.raw_result_pending = true;
        p.raw_result = YPWM_INVALID_STATE;
    }
    p.arm_allowed = false;
    if (p.phase != MOTOR_CONTROL_STOPPING && p.phase != MOTOR_CONTROL_REGISTER_WRITE)
    {
        p.phase = MOTOR_CONTROL_STOPPING;
        p.reason = reason;
        ++p.generation;
        p.ever_command = false;
        p.direct = p.raw_preview = p.pid_restart = false;
    }
    p.dirty = true;
    taskEXIT_CRITICAL();
}

void motor_control_stop(uint8_t reason)
{
    begin_stop(reason);
    host_protocol_request_motor_stop();
}

void motor_control_connection_reset(void)
{
    taskENTER_CRITICAL();
    pid_output_dropped += pid_output_count;
    pid_output_head = pid_output_count = 0U;
    taskEXIT_CRITICAL();
    const control_context s = snapshot();
    if (s.phase == MOTOR_CONTROL_REGISTER_WRITE)
    {
        (void)motor_control_set_register_write(false);
        return;
    }
    if (s.phase == MOTOR_CONTROL_ACTIVE
        || (s.phase == MOTOR_CONTROL_READY && (host_protocol_is_armed() || s.unknown)))
    {
        motor_control_stop(YPWM_REASON_LINK);
    }
}

bool motor_control_register_write_active(void)
{
    return phase_current(MOTOR_CONTROL_REGISTER_WRITE);
}

uint8_t motor_control_set_register_write(bool enter)
{
    taskENTER_CRITICAL();
    if (host_protocol_get_state() != HOST_FSM_DISARMED || host_protocol_is_stop_requested())
    {
        taskEXIT_CRITICAL();
        return YPWM_INVALID_STATE;
    }
    if (p.register_check_pending || p.register_write_id || p.raw_pending || p.raw_result_pending)
    {
        taskEXIT_CRITICAL();
        return YPWM_BUSY;
    }
    const bool writing = p.phase == MOTOR_CONTROL_REGISTER_WRITE;
    const bool idle = p.phase == MOTOR_CONTROL_READY || p.phase == MOTOR_CONTROL_FAILED;
    if (!writing && !idle)
    {
        taskEXIT_CRITICAL();
        return YPWM_INVALID_STATE;
    }
    if (enter == writing)
    {
        const uint8_t result = p.unknown ? YPWM_TORQUE_OFF_UNVERIFIED : YPWM_OK;
        taskEXIT_CRITICAL();
        return result;
    }
    if (enter)
    {
        p.phase = MOTOR_CONTROL_REGISTER_WRITE;
        p.arm_allowed = false;
        p.ever_command = false;
        p.direct = p.raw_preview = false;
        ++p.generation;
        p.dirty = true;
    }
    p.register_check_pending = true;
    taskEXIT_CRITICAL();

    uint16_t unknown = YPWM_ALL_MASK;
    const bool off = motor_device_verify_torque_off(&unknown);
    taskENTER_CRITICAL();
    p.register_check_pending = false;
    uint8_t result = YPWM_INVALID_STATE;
    if (p.phase == MOTOR_CONTROL_REGISTER_WRITE)
    {
        p.unknown = unknown;
        if (!off)
        {
            publish_uniform_mode();
            result = YPWM_TORQUE_OFF_UNVERIFIED;
        }
        else
        {
            p.torque = 0U;
            if (!host_protocol_is_stop_requested())
            {
                if (!enter)
                {
                    ++p.generation;
                    publish_uniform_mode();
                }
                result = YPWM_OK;
            }
        }
    }
    taskEXIT_CRITICAL();
    return result;
}

bool motor_control_begin_register_write(uint8_t id)
{
    if (id < 1U || id > YPWM_MOTOR_COUNT)
    {
        return false;
    }
    taskENTER_CRITICAL();
    const bool allowed = host_protocol_get_state() == HOST_FSM_DISARMED
                         && !host_protocol_is_stop_requested() && !p.unknown && !p.torque
                         && !p.raw_pending && !p.raw_result_pending && !p.register_write_id
                         && !p.register_check_pending && p.phase == MOTOR_CONTROL_REGISTER_WRITE;
    if (allowed)
    {
        p.register_write_id = id;
        p.arm_allowed = false;
    }
    taskEXIT_CRITICAL();
    return allowed;
}

void motor_control_finish_register_write(uint8_t address,
                                         const motor_register_write_report_t *report)
{
    taskENTER_CRITICAL();
    if (p.register_write_id)
    {
        const uint16_t bit = (uint16_t)(1U << (p.register_write_id - 1U));
        /* Calibration writes the torque register. A failed verification can
         * leave torque unconfirmed, as can a failed initial torque read. */
        if (!report->torque_off_confirmed && report->status != MOTOR_WRITE_OK
            && ((report->failure_stage == MOTOR_WRITE_STAGE_TORQUE
                 && report->last_read_address == MOTOR_REGISTER_CALIBRATION_COMMAND)
                || (address == MOTOR_REGISTER_CALIBRATION_COMMAND
                    && report->target_write_attempted)))
        {
            p.unknown |= bit;
        }
        if (address == 0x21U)
        {
            p.position_modes &= (uint16_t)~bit;
            p.pwm_modes &= (uint16_t)~bit;
            if (report->status == MOTOR_WRITE_OK)
            {
                if (report->verified_value == 0U)
                {
                    p.position_modes |= bit;
                }
                if (report->verified_value == 2U)
                {
                    p.pwm_modes |= bit;
                }
            }
            ++p.generation;
            p.ever_command = false;
            p.direct = p.raw_preview = false;
            p.pid_restart = true;
            p.verified = p.position_modes | p.pwm_modes;
        }
        p.register_write_id = 0U;
        p.dirty = true;
    }
    taskEXIT_CRITICAL();
}

bool motor_control_submit_targets(const motor_target_set_t *targets)
{
    if (!targets || !motor_device_validate_targets(targets))
    {
        return false;
    }

    taskENTER_CRITICAL();
    if (!host_protocol_is_armed() || host_protocol_is_stop_requested() || !accepts_targets()
        || p.raw_pending || p.raw_result_pending)
    {
        taskEXIT_CRITICAL();
        return false;
    }

    /* Only switching back from direct PWM resets the PID history. */
    if (p.direct)
    {
        p.pid_restart = true;
    }
    p.direct = false;
    p.position_target.targets = *targets;
    p.position_target.accepted_ms = milliseconds();
    p.ever_command = true;
    ++p.command_count;
    p.dirty = true;
    taskEXIT_CRITICAL();
    return true;
}

uint8_t pwm_control_submit_raw(const int16_t duty[12], uint16_t sequence)
{
    if (!duty)
    {
        return YPWM_INVALID_PAYLOAD;
    }
    const bool armed = host_protocol_is_armed();
    bool zero = true;
    taskENTER_CRITICAL();
    if (p.phase == MOTOR_CONTROL_REGISTER_WRITE)
    {
        taskEXIT_CRITICAL();
        return YPWM_REGISTER_WRITE_ACTIVE;
    }
    if (p.backend != YPWM_PID || p.verified != YPWM_ALL_MASK || p.phase == MOTOR_CONTROL_FAILED)
    {
        taskEXIT_CRITICAL();
        return YPWM_PWM_MODE_REQUIRED;
    }
    for (unsigned i = 0; i < 12; ++i)
    {
        if (duty[i] < -YPWM_DUTY_LIMIT || duty[i] > YPWM_DUTY_LIMIT)
        {
            taskEXIT_CRITICAL();
            return YPWM_INVALID_PAYLOAD;
        }
        if (duty[i])
        {
            zero = false;
        }
    }
    if (p.register_write_id || p.raw_pending || p.raw_result_pending)
    {
        taskEXIT_CRITICAL();
        return YPWM_BUSY;
    }
    const bool preview = !armed && zero && host_protocol_get_state() == HOST_FSM_DISARMED
                         && p.phase == MOTOR_CONTROL_READY;
    if (host_protocol_is_stop_requested()
        || (!preview
            && (!armed || !p.arm_allowed
                || (p.phase != MOTOR_CONTROL_READY && p.phase != MOTOR_CONTROL_ACTIVE))))
    {
        taskEXIT_CRITICAL();
        return YPWM_INVALID_STATE;
    }
    (void)memcpy(p.raw, duty, sizeof p.raw);
    p.raw_request = sequence;
    p.raw_pending = true;
    p.raw_preview = preview;
    if (preview)
    {
        p.arm_allowed = false; /* PWM0 is not proof that torque stayed OFF. */
    }
    else
    {
        p.direct = true;
        p.ever_command = true;
        p.raw_accepted_ms = milliseconds();
    }
    p.dirty = true;
    taskEXIT_CRITICAL();
    return YPWM_OK;
}
bool pwm_control_take_raw_result(uint16_t *sequence, uint8_t *result)
{
    taskENTER_CRITICAL();
    const bool ready = p.raw_result_pending;
    if (ready)
    {
        *sequence = p.raw_request;
        *result = p.raw_result;
        p.raw_result_pending = false;
    }
    taskEXIT_CRITICAL();
    return ready;
}
bool pwm_control_status(uint8_t b[YPWM_STATUS_LENGTH], bool force)
{
    const uint32_t now_ms = milliseconds();
    taskENTER_CRITICAL();
    if (p.register_write_id
        || (!force && (!p.dirty || now_ms - p.status_ms < YPWM_STATUS_PERIOD_MS)))
    {
        taskEXIT_CRITICAL();
        return false;
    }
    const control_context s = p;
    p.dirty = false;
    p.status_ms = now_ms;
    taskEXIT_CRITICAL();
    (void)memset(b, 0, YPWM_STATUS_LENGTH);
    b[0] = YPWM_EVENT_CODE;
    b[1] = YPWM_SCHEMA;
    b[2] = s.backend;
    b[3] = s.phase;
    if (s.backend == YPWM_POSITION
        && (s.phase == MOTOR_CONTROL_READY || s.phase == MOTOR_CONTROL_ACTIVE))
    {
        b[3] = 1U;
    }
    b[6] = s.result;
    b[7] = s.reason;
    ypwm_put32(b + 8, s.generation);
    ypwm_put16(b + 12, s.mask);
    ypwm_put16(b + 14, s.verified);
    ypwm_put16(b + 16, s.torque);
    ypwm_put16(b + 18, s.unknown);
    ypwm_put32(b + 20, s.command_count);
    ypwm_put16(b + 24, YPWM_DUTY_LIMIT);
    ypwm_put16(b + 26, MOTOR_CONTROL_TARGET_TIMEOUT_MS);
    ypwm_put16(b + 28, YPWM_FOLLOWING_ERROR_LIMIT);
    ypwm_put16(b + 30, s.feedback_age_ms);
    for (unsigned i = 0; i < 12; ++i)
    {
        if (s.mask & (1U << i))
        {
            ypwm_put16(b + 32, (uint16_t)s.sent[i]);
            break;
        }
    }
    ypwm_put32(b + 34, now_ms);
    return true;
}
static motor_stop_outcome_t feedback_limits(const motor_feedback_set_t *feedback)
{
    for (unsigned i = 0U; i < YERTLE_MOTOR_COUNT; ++i)
    {
        if (feedback->motor[i].voltage <= 40U || feedback->motor[i].voltage > 74U)
        {
            return MOTOR_STOP_VOLTAGE;
        }
    }
    return temperature_trip(feedback) ? MOTOR_STOP_TEMPERATURE : MOTOR_STOP_NONE;
}

static motor_stop_outcome_t prepare_stop_feedback(const void *mode,
                                                  const motor_feedback_set_t *feedback,
                                                  int16_t position[YERTLE_MOTOR_COUNT])
{
    const motor_stop_outcome_t limits = feedback_limits(feedback);
    if (limits != MOTOR_STOP_NONE)
    {
        return limits;
    }

    const control_context *s = mode;
    if (s->backend == YPWM_PID)
    {
        for (unsigned i = 0U; i < YERTLE_MOTOR_COUNT; ++i)
        {
            if ((s->mask & (1U << i))
                && !calibration_cache_position((uint8_t)(i + 1U), position[i], &position[i]))
            {
                return MOTOR_STOP_FEEDBACK;
            }
        }
    }
    return MOTOR_STOP_NONE;
}

static motor_stop_outcome_t
send_position_return(const void *mode, const int16_t position[YERTLE_MOTOR_COUNT], uint32_t dt_ms)
{
    (void)mode;
    (void)position;
    (void)dt_ms;
    motor_target_set_t targets = {0};
    for (unsigned i = 0U; i < YERTLE_MOTOR_COUNT; ++i)
    {
        targets.motor[i].position = MOTOR_STOP_CENTER;
        targets.motor[i].speed = 200U;
        targets.motor[i].acceleration = 10U;
    }
    return motor_device_write_targets(&targets) == MOTOR_DEVICE_OK ? MOTOR_STOP_NONE
                                                                   : MOTOR_STOP_TX;
}

#define MOTOR_STOP_RETURN_BASE_PWM (YPWM_DUTY_LIMIT / 10)
#define MOTOR_STOP_RETURN_MIN_PWM (YPWM_DUTY_LIMIT / 20)
#define MOTOR_STOP_RETURN_MAX_PWM (YPWM_DUTY_LIMIT / 2)
#define MOTOR_STOP_RETURN_PWM_INC 15
#define MOTOR_STOP_RETURN_PWM_DEC 25
#define MOTOR_STOP_RETURN_MIN_VEL_RAW_S 100.0f
#define MOTOR_STOP_RETURN_MAX_VEL_RAW_S 250.0f

static int16_t clamp_return_pwm(int value)
{
    if (value < MOTOR_STOP_RETURN_MIN_PWM)
    {
        return MOTOR_STOP_RETURN_MIN_PWM;
    }
    if (value > MOTOR_STOP_RETURN_MAX_PWM)
    {
        return MOTOR_STOP_RETURN_MAX_PWM;
    }
    return (int16_t)value;
}

static uint16_t pwm_return_stall_armed_mask(const void *mode)
{
    const control_context *s = mode;
    uint16_t mask = 0U;
    for (unsigned i = 0U; i < YERTLE_MOTOR_COUNT; ++i)
    {
        if ((s->mask & (1U << i)) && return_pwm[i] >= MOTOR_STOP_RETURN_MAX_PWM)
        {
            mask |= (uint16_t)(1U << i);
        }
    }
    return mask;
}

static motor_stop_outcome_t
send_pwm_return(const void *mode, const int16_t position[YERTLE_MOTOR_COUNT], uint32_t dt_ms)
{
    const control_context *s = mode;
    int16_t out[YERTLE_MOTOR_COUNT] = {0};
    const float dt_s = dt_ms > 0U ? (float)dt_ms * 0.001f : 0.02f;
    for (unsigned i = 0U; i < YERTLE_MOTOR_COUNT; ++i)
    {
        if (!(s->mask & (1U << i)))
        {
            continue;
        }
        const int error = MOTOR_STOP_CENTER - position[i];
        const int abs_error = error < 0 ? -error : error;
        if (abs_error > MOTOR_STOP_TOLERANCE)
        {
            if (return_velocity_ready)
            {
                const int prev_err = MOTOR_STOP_CENTER - return_prev_position[i];
                const int prev_abs_err = prev_err < 0 ? -prev_err : prev_err;
                const float approach_vel = (float)(prev_abs_err - abs_error) / dt_s;
                if (approach_vel < MOTOR_STOP_RETURN_MIN_VEL_RAW_S)
                {
                    return_pwm[i] = clamp_return_pwm(return_pwm[i] + MOTOR_STOP_RETURN_PWM_INC);
                }
                else if (approach_vel > MOTOR_STOP_RETURN_MAX_VEL_RAW_S)
                {
                    return_pwm[i] = clamp_return_pwm(return_pwm[i] - MOTOR_STOP_RETURN_PWM_DEC);
                }
            }
            const int8_t polarity = position_pid_motor_polarity((uint8_t)(i + 1U));
            out[i] = error > 0 ? (int16_t)(polarity * return_pwm[i])
                               : (int16_t)(-polarity * return_pwm[i]);
        }
        else
        {
            return_pwm[i] = MOTOR_STOP_RETURN_BASE_PWM;
        }
        return_prev_position[i] = position[i];
    }
    return_velocity_ready = true;
    if (!phase_current(MOTOR_CONTROL_STOPPING)
        || motor_device_write_pwm(s->mask, out) != MOTOR_DEVICE_OK)
    {
        return MOTOR_STOP_TX;
    }
    taskENTER_CRITICAL();
    (void)memcpy(p.sent, out, sizeof(out));
    p.dirty = true;
    taskEXIT_CRITICAL();
    return MOTOR_STOP_NONE;
}

static bool pause_pwm_return(const void *mode)
{
    const control_context *s = mode;
    const int16_t zero[YERTLE_MOTOR_COUNT] = {0};
    if (!phase_current(MOTOR_CONTROL_STOPPING)
        || motor_device_write_pwm(s->mask, zero) != MOTOR_DEVICE_OK)
    {
        return false;
    }
    taskENTER_CRITICAL();
    (void)memset(p.sent, 0, sizeof(p.sent));
    p.dirty = true;
    taskEXIT_CRITICAL();
    return true;
}

static void zero_pwm_before_off(const void *mode)
{
    const control_context *s = mode;
    if (s->backend == YPWM_PID && ypwm_mask(s->mask) && (s->verified & s->mask) == s->mask)
    {
        (void)pause_pwm_return(s);
    }
}

static const motor_safe_stop_ops_t position_stop_ops = {.prepare_feedback = prepare_stop_feedback,
                                                        .send_return = send_position_return,
                                                        .failure_snapshot = capture_stop_failure};

static const motor_safe_stop_ops_t pwm_stop_ops = {.prepare_feedback = prepare_stop_feedback,
                                                   .send_return = send_pwm_return,
                                                   .pause_return = pause_pwm_return,
                                                   .before_off = zero_pwm_before_off,
                                                   .failure_snapshot = capture_stop_failure,
                                                   .stall_armed_mask = pwm_return_stall_armed_mask};

static void service_stop(const control_context *s, uint32_t now_ms)
{
    const bool pwm = s->backend == YPWM_PID;
    const bool verified = s->position_modes == YPWM_ALL_MASK || s->pwm_modes == YPWM_ALL_MASK;
    if (returning.outcome == MOTOR_STOP_NONE)
    {
        const bool eligible = verified && s->torque && (!pwm || calibration_ready(s->mask));
        motor_safe_stop_begin(&returning, now_ms, eligible);
        return_velocity_ready = false;
        for (unsigned i = 0U; i < YERTLE_MOTOR_COUNT; ++i)
        {
            return_pwm[i] = MOTOR_STOP_RETURN_BASE_PWM;
        }
        publish_stop(s->reason, s->torque, s->unknown, now_ms, true);
        (void)memset(axes, 0, sizeof axes);
    }

    const motor_safe_stop_ops_t *ops = pwm ? &pwm_stop_ops : &position_stop_ops;
    motor_safe_stop_service(&returning, now_ms, s->mask, ops, s);
    if (returning.outcome == MOTOR_STOP_RETURNING)
    {
        publish_stop(s->reason, s->torque, s->unknown, now_ms, false);
        return;
    }

    const bool off = returning.off_confirmed;
    const bool complete = off && !host_protocol_is_armed();
    uint16_t position = 0U, pwm_modes = 0U;
    if (complete)
    {
        motor_device_read_modes(&position, &pwm_modes);
    }
    taskENTER_CRITICAL();
    p.unknown = returning.unknown_torque;
    if (off)
    {
        p.torque = 0U;
    }
    p.dirty = true;
    if (complete)
    {
        p.position_modes = position;
        p.pwm_modes = pwm_modes;
        publish_uniform_mode();
    }
    taskEXIT_CRITICAL();

    /* Preserve the completed stop reason in its diagnostic even after READY. */
    publish_stop(s->reason, off ? 0U : s->torque, returning.unknown_torque, now_ms, true);
    if (complete)
    {
        last_sample = last_feedback_ms = 0U;
        tx_failures = 0U;
        host_protocol_complete_safe_stop();
    }
}

static bool output_is_current(const control_context *s)
{
    taskENTER_CRITICAL();
    const bool current = p.phase == s->phase && p.generation == s->generation
                         && p.direct == s->direct
                         && (!s->direct || (p.raw_pending && p.raw_request == s->raw_request))
                         && host_protocol_is_armed() && !host_protocol_is_stop_requested();
    taskEXIT_CRITICAL();
    return current;
}

static uint8_t send_drive_output(const control_context *s, const int16_t duty[YERTLE_MOTOR_COUNT])
{
    if (!output_is_current(s))
    {
        return YPWM_INVALID_STATE;
    }
    if (s->phase == MOTOR_CONTROL_READY)
    {
        taskENTER_CRITICAL();
        p.unknown |= s->mask;
        taskEXIT_CRITICAL();
    }

    motor_device_status_t status = duty ? motor_device_write_pwm(s->mask, duty)
                                        : motor_device_write_targets(&s->position_target.targets);
    if (status == MOTOR_DEVICE_OK && s->phase == MOTOR_CONTROL_READY)
    {
        if (!output_is_current(s))
        {
            return YPWM_INVALID_STATE;
        }
        status = motor_device_torque_mask(s->mask, true);
        if (status == MOTOR_DEVICE_OK)
        {
            taskENTER_CRITICAL();
            p.torque = s->mask;
            taskEXIT_CRITICAL();
        }
    }
    if (status != MOTOR_DEVICE_OK)
    {
        return YPWM_MODE_FAILED;
    }
    return output_is_current(s) ? YPWM_OK : YPWM_INVALID_STATE;
}

static void record_drive_result(uint8_t result)
{
    if (result == YPWM_OK)
    {
        tx_failures = 0U;
    }
    else if (result == YPWM_MODE_FAILED && host_protocol_is_armed()
             && !host_protocol_is_stop_requested()
             && ++tx_failures >= MOTOR_CONTROL_TX_FAILURE_LIMIT)
    {
        begin_stop(YPWM_REASON_DRIVER);
        host_protocol_latch_fault(HOST_FAULT_SERVO);
    }
}

/* Called with the critical section held after a successful output. */
static bool mark_active(const control_context *s, const int16_t *duty)
{
    if (!output_is_current(s))
    {
        return false;
    }
    p.phase = MOTOR_CONTROL_ACTIVE;
    p.torque = s->mask;
    p.unknown = s->mask;
    if (duty)
    {
        (void)memcpy(p.sent, duty, sizeof p.sent);
    }
    p.dirty = true;
    return true;
}

static void service_pid(const control_context *s, const motor_feedback_set_t *feedback,
                        uint32_t now_ms)
{
    /* Sample each measurement once, including when a UART write fails. */
    if (!s->pid_restart && feedback->sequence == last_sample)
    {
        return;
    }
    task_timing_phase(TIMING_ACTUATOR, ACTUATOR_PID);
    if (s->pid_restart)
    {
        (void)memset(axes, 0, sizeof axes);
        taskENTER_CRITICAL();
        p.pid_restart = false;
        taskEXIT_CRITICAL();
    }
    const uint32_t dt_ms =
        !last_sample || s->pid_restart ? 20U : feedback->uptime_ms - last_feedback_ms;
    if (!dt_ms || (dt_ms & 0x80000000UL))
    {
        motor_control_stop(YPWM_REASON_SENSOR);
        return;
    }

    int16_t duty[YERTLE_MOTOR_COUNT] = {0};
    for (unsigned i = 0U; i < YERTLE_MOTOR_COUNT; ++i)
    {
        if (!(s->mask & (1U << i)))
        {
            continue;
        }
        int16_t measured;
        if (!calibration_cache_position((uint8_t)(i + 1U), feedback->motor[i].position, &measured))
        {
            motor_control_stop(YPWM_REASON_CALIBRATION);
            return;
        }
        position_pid_config_t config = position_pid_default_config();
        config.polarity = position_pid_motor_polarity((uint8_t)(i + 1U));
        if (!position_pid_step(&axes[i], &config, s->position_target.targets.motor[i].position,
                               measured, (float)dt_ms * 0.001f, &duty[i]))
        {
            motor_control_stop(YPWM_REASON_TRAVEL);
            return;
        }
    }

    last_sample = feedback->sequence;
    last_feedback_ms = feedback->uptime_ms;
    task_timing_phase(TIMING_ACTUATOR, ACTUATOR_OUTPUT);
    const uint32_t calculated_ms = milliseconds();
    const uint8_t result = send_drive_output(s, duty);
    const uint32_t output_done_ms = milliseconds();
    publish_pid_output(s, feedback, dt_ms, duty, calculated_ms, output_done_ms, result);
    task_timing_phase(TIMING_ACTUATOR, ACTUATOR_DISPATCH);
    record_drive_result(result);
    if (result != YPWM_OK)
    {
        return;
    }

    taskENTER_CRITICAL();
    if (mark_active(s, duty))
    {
        const uint32_t age_ms = now_ms - feedback->uptime_ms;
        p.feedback_age_ms = (uint16_t)(age_ms > UINT16_MAX ? UINT16_MAX : age_ms);
        publish_pid_trace(s, feedback, milliseconds(), dt_ms);
    }
    taskEXIT_CRITICAL();
}

static void service_raw(const control_context *s)
{
    if (!s->raw_pending)
    {
        return;
    }
    task_timing_phase(TIMING_ACTUATOR, ACTUATOR_OUTPUT);
    uint8_t result;
    if (!s->raw_preview)
    {
        result = send_drive_output(s, s->raw);
    }
    else
    {
        uint16_t verified = 0U;
        if (host_protocol_get_state() != HOST_FSM_DISARMED || host_protocol_is_stop_requested())
        {
            result = YPWM_INVALID_STATE;
        }
        else if (!motor_device_verify_modes(YPWM_PID, s->mask, &verified))
        {
            result = YPWM_PWM_MODE_REQUIRED;
        }
        else if (!raw_current(s->phase, s->raw_request) || host_protocol_is_stop_requested())
        {
            result = YPWM_INVALID_STATE;
        }
        else
        {
            taskENTER_CRITICAL();
            p.unknown |= s->mask; /* PWM 0 can enable torque, even on partial TX. */
            taskEXIT_CRITICAL();
            result = motor_device_write_pwm(s->mask, s->raw) == MOTOR_DEVICE_OK ? YPWM_OK
                                                                                : YPWM_MODE_FAILED;
        }
    }

    taskENTER_CRITICAL();
    if (p.raw_pending && p.raw_request == s->raw_request)
    {
        if (result == YPWM_OK)
        {
            if (!s->raw_preview)
            {
                if (!mark_active(s, s->raw))
                {
                    result = YPWM_INVALID_STATE;
                }
            }
            else
            {
                (void)memcpy(p.sent, s->raw, sizeof p.sent);
                p.raw_preview = false;
            }
        }
        p.raw_pending = false;
        p.raw_result = result;
        p.raw_result_pending = true;
        p.dirty = true;
    }
    taskEXIT_CRITICAL();
    if (!s->raw_preview)
    {
        record_drive_result(result);
    }
}

static void service_drive(const control_context *s, uint32_t now_ms)
{
    if (!s->ever_command || !host_protocol_is_armed())
    {
        return;
    }
    const uint32_t accepted_ms = s->direct ? s->raw_accepted_ms : s->position_target.accepted_ms;
    if (now_ms - accepted_ms >= MOTOR_CONTROL_TARGET_TIMEOUT_MS)
    {
        begin_stop(YPWM_REASON_TTL);
        host_protocol_request_target_timeout();
        return;
    }

    task_timing_phase(TIMING_ACTUATOR, ACTUATOR_FEEDBACK);
    motor_feedback_set_t feedback;
    if (!sensor_get_motor_feedback_snapshot(&feedback)
        || motor_feedback_status(&feedback) != MOTOR_FEEDBACK_VALID)
    {
        motor_control_stop(YPWM_REASON_SENSOR);
        return;
    }
    if (feedback_limits(&feedback) != MOTOR_STOP_NONE)
    {
        motor_control_stop(YPWM_REASON_THERMAL_VOLTAGE);
        return;
    }

    task_timing_phase(TIMING_ACTUATOR, ACTUATOR_DISPATCH);
    if (s->backend == YPWM_POSITION)
    {
        task_timing_phase(TIMING_ACTUATOR, ACTUATOR_OUTPUT);
        const uint8_t result = send_drive_output(s, NULL);
        task_timing_phase(TIMING_ACTUATOR, ACTUATOR_DISPATCH);
        record_drive_result(result);
        if (result != YPWM_OK)
        {
            return;
        }
        taskENTER_CRITICAL();
        (void)mark_active(s, NULL);
        taskEXIT_CRITICAL();
    }
    else if (s->direct)
    {
        service_raw(s);
    }
    else
    {
        service_pid(s, &feedback, now_ms);
    }
}

static void service_motor_boot(void)
{
    /* Wait for the host task to publish its initial safe-stop request. */
    if (host_protocol_get_state() == HOST_FSM_BOOT)
    {
        return;
    }
    uint16_t unknown = YPWM_ALL_MASK;
    const bool off = motor_device_set_torque(false) == MOTOR_DEVICE_OK
                     && motor_device_verify_torque_off(&unknown);
    if (!off || host_protocol_is_stop_requested())
    {
        taskENTER_CRITICAL();
        p.unknown = unknown;
        p.dirty = true;
        taskEXIT_CRITICAL();
        if (off && !host_protocol_is_armed())
        {
            host_protocol_complete_safe_stop();
        }
        return;
    }

    uint16_t position, pwm_modes;
    motor_device_read_modes(&position, &pwm_modes);
    (void)motor_device_verify_torque_off(&unknown);
    taskENTER_CRITICAL();
    p.position_modes = position;
    p.pwm_modes = pwm_modes;
    p.unknown = unknown;
    publish_uniform_mode();
    taskEXIT_CRITICAL();
}

static void service_register_write_stop(void)
{
    taskENTER_CRITICAL();
    if (p.phase != MOTOR_CONTROL_REGISTER_WRITE || p.register_check_pending || p.register_write_id
        || !host_protocol_is_stop_requested() || host_protocol_is_armed())
    {
        taskEXIT_CRITICAL();
        return;
    }
    if (!p.unknown && !p.torque)
    {
        host_protocol_complete_safe_stop();
        taskEXIT_CRITICAL();
        return;
    }
    p.register_check_pending = true;
    taskEXIT_CRITICAL();

    /* The drive stop path can send PWM zero, which may enable torque. */
    uint16_t unknown = YPWM_ALL_MASK;
    const bool off = motor_device_set_torque(false) == MOTOR_DEVICE_OK
                     && motor_device_verify_torque_off(&unknown);

    taskENTER_CRITICAL();
    p.register_check_pending = false;
    p.unknown = unknown;
    p.dirty = true;
    if (off)
    {
        p.torque = 0U;
        host_protocol_complete_safe_stop();
    }
    taskEXIT_CRITICAL();
}

void motor_control_service(void)
{
    control_context s = snapshot();
    const uint32_t now_ms = milliseconds();
    if (s.phase != MOTOR_CONTROL_STOPPING)
    {
        returning.outcome = MOTOR_STOP_NONE;
    }
    if (s.phase == MOTOR_CONTROL_BOOT)
    {
        task_timing_phase(TIMING_ACTUATOR, ACTUATOR_BOOT);
        service_motor_boot();
        return;
    }
    if (s.phase == MOTOR_CONTROL_REGISTER_WRITE)
    {
        task_timing_phase(TIMING_ACTUATOR, ACTUATOR_STOP);
        service_register_write_stop();
        return;
    }
    if (s.raw_pending && s.raw_preview)
    {
        service_raw(&s);
        return;
    }
    if (s.phase == MOTOR_CONTROL_READY || s.phase == MOTOR_CONTROL_ACTIVE)
    {
        if (host_protocol_is_stop_requested() || host_protocol_get_state() == HOST_FSM_FAULT)
        {
            if (s.phase == MOTOR_CONTROL_READY && !s.unknown && !s.ever_command)
            {
                if (!host_protocol_is_armed())
                {
                    host_protocol_complete_safe_stop();
                }
                return;
            }
            begin_stop(YPWM_REASON_LINK);
        }
        else if (s.phase == MOTOR_CONTROL_ACTIVE && !host_protocol_is_armed())
        {
            motor_control_stop(YPWM_REASON_LINK);
        }
        else
        {
            service_drive(&s, now_ms);
            return;
        }
        s = snapshot();
    }
    if (s.phase == MOTOR_CONTROL_STOPPING)
    {
        task_timing_phase(TIMING_ACTUATOR, ACTUATOR_STOP);
        service_stop(&s, now_ms);
    }
    else if (s.phase == MOTOR_CONTROL_FAILED && s.unknown)
    {
        task_timing_phase(TIMING_ACTUATOR, ACTUATOR_STOP);
        if (host_protocol_get_state() == HOST_FSM_BOOT)
        {
            return;
        }
        (void)motor_device_torque_mask(YPWM_ALL_MASK, false);
        uint16_t unknown = YPWM_ALL_MASK;
        (void)motor_device_verify_torque_off(&unknown);
        taskENTER_CRITICAL();
        p.unknown = unknown;
        p.dirty = true;
        taskEXIT_CRITICAL();
        if (!unknown && !host_protocol_is_armed())
        {
            host_protocol_complete_safe_stop();
        }
    }
    else if (s.phase == MOTOR_CONTROL_FAILED && !host_protocol_is_armed()
             && host_protocol_is_stop_requested())
    {
        host_protocol_complete_safe_stop();
    }
}
