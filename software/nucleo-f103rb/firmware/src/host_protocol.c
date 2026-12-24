#include "optical_flow_wire.h"
#include "host_protocol.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#include "FreeRTOS.h"
#include "task.h"

#include "host_uart.h"
#include "motor_control.h"
#include "sensor_task.h"
#include "motor_uart.h"
#include "uart_diagnostics.h"
#include "pmw3901_spi_diagnostic.h"
#include "register_write_diagnostics.h"
#include "pwm_control.h"
#include "task_timing.h"

#define YERTLE_PROTOCOL_VERSION 1U
#define YERTLE_PROTOCOL_MAX_PAYLOAD 64U
#define YERTLE_PROTOCOL_HEADER_SIZE 7U
#define YERTLE_PROTOCOL_CRC_SIZE 2U
#define YERTLE_PROTOCOL_MAX_RAW                                                                    \
    (YERTLE_PROTOCOL_HEADER_SIZE + YERTLE_PROTOCOL_MAX_PAYLOAD + YERTLE_PROTOCOL_CRC_SIZE)
#define YERTLE_PROTOCOL_MAX_ENCODED (YERTLE_PROTOCOL_MAX_RAW + 2U)
#define YERTLE_HEARTBEAT_PERIOD_MS 1000U
#define YERTLE_HOST_TIMEOUT_MS 1000U
#define YERTLE_RX_BYTES_PER_CYCLE 128U
#define YERTLE_RX_FRAMES_PER_CYCLE 2U
#define YERTLE_RX_BUDGET_MS 8U
#define YERTLE_RESULT_QUEUE_CAPACITY 8U
#define YERTLE_RESULT_MAX_ATTEMPTS 3U
#define YERTLE_RESULT_RETRY_MS 10U
#define YERTLE_RESULT_MAX_AGE_MS 250U
#define YERTLE_WRITE_CACHE_CAPACITY 4U
#define YERTLE_WRITE_CACHE_LIFETIME_MS 60000U
#define YERTLE_OFFSET_ATTEMPT_PERIOD_MS 20U
#define YERTLE_OFFSET_MAX_ATTEMPTS 5U
#define YERTLE_REGISTER_WRITE_PAYLOAD_MAX (4U + MOTOR_REGISTER_MAX_LENGTH)

enum message_type
{
    MESSAGE_HELLO = 0x01U,
    MESSAGE_HEARTBEAT = 0x02U,
    MESSAGE_SET_JOINT_TARGETS = 0x06U,
    MESSAGE_GET_UART_STATS = 0x08U,
    MESSAGE_GET_SENSOR_FEEDBACK = 0x09U,
    MESSAGE_GET_FSM_STATE = 0x0AU,
    MESSAGE_GET_POSITION_OFFSETS = 0x0BU,
    MESSAGE_GET_MOTOR_REGISTER = 0x0CU,
    MESSAGE_SET_MOTOR_REGISTER = 0x0DU,
    MESSAGE_SET_MOTOR_PWM = YPWM_DIRECT_MESSAGE,
    MESSAGE_ENTER_REGISTER_WRITE = YPWM_ENTER_REGISTER_WRITE_MESSAGE,
    MESSAGE_EXIT_REGISTER_WRITE = YPWM_EXIT_REGISTER_WRITE_MESSAGE,
    MESSAGE_ACK = 0x80U,
    MESSAGE_NACK = 0x81U,
    MESSAGE_HELLO_ACK = 0x82U,
    MESSAGE_EVENT = 0x83U,
    MESSAGE_F103_HEARTBEAT = 0x84U,
    MESSAGE_MOTOR_FEEDBACK = 0x8BU,
    MESSAGE_IMU_FEEDBACK = 0x8CU,
    MESSAGE_FSM_STATE = 0x8DU,
    MESSAGE_POSITION_OFFSETS = 0x8EU,
    MESSAGE_MOTOR_REGISTER = 0x8FU
};

enum error_code
{
    ERROR_UNKNOWN_MESSAGE = 1U,
    ERROR_INVALID_LENGTH = 2U,
    ERROR_NOT_CONNECTED = 3U,
    ERROR_UNSUPPORTED_VERSION = 4U,
    ERROR_INVALID_STATE = 5U,
    ERROR_INVALID_FLAGS = 7U,
    ERROR_INVALID_TARGET = 8U,
    ERROR_TARGET_BUSY = 9U,
    ERROR_FEEDBACK_UNAVAILABLE = 10U,
    ERROR_QUERY_BUSY = 11U,
    ERROR_INVALID_REGISTER = 12U
};

enum event_code
{
    EVENT_STATE_CHANGED = 1U,
    EVENT_HOST_LINK_CHANGED = 2U
};

enum state_cause
{
    STATE_CAUSE_BOOT_COMPLETE = 1U,
    STATE_CAUSE_HEARTBEAT_TIMEOUT = 5U,
    STATE_CAUSE_LEASE_READY = 6U,
    STATE_CAUSE_TARGET_TIMEOUT = 7U,
    STATE_CAUSE_FAULT = 8U,
    STATE_CAUSE_SAFE_STOP_COMPLETE = 9U,
    STATE_CAUSE_MOTOR_STOP = 10U
};

typedef struct
{
    uint8_t type;
    uint8_t payload[4];
    uint8_t attempts;
    uint16_t sequence;
    TickType_t created_tick;
    TickType_t last_attempt_tick;
} pending_result_t;

typedef struct
{
    bool valid, complete;
    uint16_t sequence;
    uint8_t length, code;
    uint8_t payload[YERTLE_REGISTER_WRITE_PAYLOAD_MAX];
    uint8_t diagnostic[REGISTER_WRITE_DIAGNOSTICS_LENGTH];
    TickType_t completed_tick;
} register_write_cache_t;

typedef struct
{
    uint16_t request_sequence;
    uint32_t uptime_ms;
    uint16_t valid_mask;
    motor_position_offset_t motor[YERTLE_MOTOR_COUNT];
    motor_device_status_t status[YERTLE_MOTOR_COUNT];
} motor_position_offsets_t;

typedef struct
{
    uint16_t request_sequence;
    uint8_t motor_id, address, length;
    motor_register_status_t status;
    motor_register_data_t reading;
} motor_register_result_t;

typedef struct
{
    uint8_t encoded[YERTLE_PROTOCOL_MAX_ENCODED];
    size_t encoded_length;
    uint8_t decoded[YERTLE_PROTOCOL_MAX_RAW];
    bool host_connected;
    bool lease_established;
    bool register_job_active;
    bool offsets_job_active;
    uint8_t active_write_slot_plus_one; /* zero means GET/no active SET */
    motor_register_result_t register_read;
    motor_position_offsets_t offsets;
    uint8_t offset_index, offset_attempts;
    TickType_t next_offset_attempt_tick;
    register_write_cache_t write_cache[YERTLE_WRITE_CACHE_CAPACITY];
    bool has_write_diagnostic;
    uint8_t last_write_diagnostic[REGISTER_WRITE_DIAGNOSTICS_LENGTH];
    uint32_t writes_completed, writes_failed;
    host_fsm_state_t state;
    TickType_t last_host_heartbeat_tick;
    TickType_t last_idle_monitor_tick;
    TickType_t task_timing_requested_tick, task_timing_sent_tick;
    bool task_timing_enabled;
    uint8_t task_timing_next;
    uint32_t task_timing_seq[TIMING_TASK_COUNT], task_timing_failure_seq;
    bool idle_monitor_seen;
    TickType_t last_f103_heartbeat_tick;
    uint16_t tx_sequence;
    /* Host-task owned: response retries never re-execute a request. */
    pending_result_t results[YERTLE_RESULT_QUEUE_CAPACITY];
    uint8_t result_head, result_count;
    uint32_t result_tx_failures, result_retry_attempts, result_retry_successes;
    uint32_t result_dropped;
} protocol_context_t;

static volatile host_fsm_state_t published_state = HOST_FSM_BOOT;
static volatile host_fault_reason_t requested_fault_reason = HOST_FAULT_NONE;
static volatile host_safety_action_t pending_safety_action = HOST_SAFETY_ACTION_NONE;
static volatile bool safe_stop_completed = false;
static volatile bool requested_target_timeout = false;
static volatile bool requested_motor_stop = false;

static uint16_t crc16_ccitt(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;

    for (size_t index = 0U; index < length; ++index)
    {
        crc ^= (uint16_t)data[index] << 8U;
        for (uint8_t bit = 0U; bit < 8U; ++bit)
        {
            crc = (crc & 0x8000U) != 0U ? (uint16_t)((crc << 1U) ^ 0x1021U) : (uint16_t)(crc << 1U);
        }
    }
    return crc;
}

static bool cobs_decode(const uint8_t *input, size_t input_length, uint8_t *output,
                        size_t *output_length)
{
    size_t read_index = 0U;
    size_t write_index = 0U;

    while (read_index < input_length)
    {
        const uint8_t code = input[read_index++];
        if ((code == 0U) || ((size_t)(code - 1U) > (input_length - read_index)))
        {
            return false;
        }
        for (uint8_t copy = 1U; copy < code; ++copy)
        {
            if (write_index >= YERTLE_PROTOCOL_MAX_RAW)
            {
                return false;
            }
            output[write_index++] = input[read_index++];
        }
        if ((code != 0xFFU) && (read_index < input_length))
        {
            if (write_index >= YERTLE_PROTOCOL_MAX_RAW)
            {
                return false;
            }
            output[write_index++] = 0U;
        }
    }

    *output_length = write_index;
    return true;
}

static size_t cobs_encode(const uint8_t *input, size_t input_length, uint8_t *output)
{
    size_t read_index = 0U;
    size_t write_index = 1U;
    size_t code_index = 0U;
    uint8_t code = 1U;

    while (read_index < input_length)
    {
        if (input[read_index] == 0U)
        {
            output[code_index] = code;
            code = 1U;
            code_index = write_index++;
            ++read_index;
        }
        else
        {
            output[write_index++] = input[read_index++];
            ++code;
            if (code == 0xFFU)
            {
                output[code_index] = code;
                code = 1U;
                code_index = write_index++;
            }
        }
    }
    output[code_index] = code;
    return write_index;
}

static bool send_frame_sequence(uint16_t sequence, uint8_t type, const uint8_t *payload,
                                uint16_t payload_length)
{
    uint8_t raw[YERTLE_PROTOCOL_MAX_RAW];
    uint8_t wire[YERTLE_PROTOCOL_MAX_ENCODED + 2U];
    const size_t raw_length =
        YERTLE_PROTOCOL_HEADER_SIZE + payload_length + YERTLE_PROTOCOL_CRC_SIZE;

    if (payload_length > YERTLE_PROTOCOL_MAX_PAYLOAD)
    {
        return false;
    }

    raw[0] = YERTLE_PROTOCOL_VERSION;
    raw[1] = type;
    raw[2] = 0U;
    raw[3] = (uint8_t)sequence;
    raw[4] = (uint8_t)(sequence >> 8U);
    raw[5] = (uint8_t)payload_length;
    raw[6] = (uint8_t)(payload_length >> 8U);
    for (uint16_t index = 0U; index < payload_length; ++index)
    {
        raw[YERTLE_PROTOCOL_HEADER_SIZE + index] = payload[index];
    }

    const uint16_t crc = crc16_ccitt(raw, raw_length - YERTLE_PROTOCOL_CRC_SIZE);
    raw[raw_length - 2U] = (uint8_t)crc;
    raw[raw_length - 1U] = (uint8_t)(crc >> 8U);

    wire[0] = 0U;
    const size_t encoded_length = cobs_encode(raw, raw_length, wire + 1U);
    wire[encoded_length + 1U] = 0U;
    return host_uart_write_bytes(wire, encoded_length + 2U);
}

static bool send_frame(protocol_context_t *context, uint8_t type, const uint8_t *payload,
                       uint16_t payload_length)
{
    return send_frame_sequence(context->tx_sequence++, type, payload, payload_length);
}

static void remove_result(protocol_context_t *context)
{
    context->result_head = (uint8_t)((context->result_head + 1U) % YERTLE_RESULT_QUEUE_CAPACITY);
    --context->result_count;
}

static void service_result_tx(protocol_context_t *context)
{
    if (context->result_count == 0U)
    {
        return;
    }
    pending_result_t *result = &context->results[context->result_head];
    const TickType_t now_tick = xTaskGetTickCount();
    if ((TickType_t)(now_tick - result->created_tick) >= pdMS_TO_TICKS(YERTLE_RESULT_MAX_AGE_MS))
    {
        ++context->result_dropped;
        remove_result(context);
        return;
    }
    if (result->attempts != 0U
        && (TickType_t)(now_tick - result->last_attempt_tick)
               < pdMS_TO_TICKS(YERTLE_RESULT_RETRY_MS))
    {
        return;
    }
    if (result->attempts != 0U)
    {
        ++context->result_retry_attempts;
    }
    ++result->attempts;
    /* One bounded TX attempt per service call; no delay/retry loop here.
     * Reuse the complete frame's sequence and original request result. */
    const bool sent = send_frame_sequence(result->sequence, result->type, result->payload,
                                          sizeof(result->payload));
    result->last_attempt_tick = xTaskGetTickCount();
    if (sent)
    {
        if (result->attempts > 1U)
        {
            ++context->result_retry_successes;
        }
        remove_result(context);
    }
    else
    {
        ++context->result_tx_failures;
        if (result->attempts >= YERTLE_RESULT_MAX_ATTEMPTS)
        {
            ++context->result_dropped;
            remove_result(context);
        }
    }
}

static void send_result(protocol_context_t *context, uint8_t result_type, uint8_t request_type,
                        uint16_t request_sequence, uint8_t code)
{
    /* process_host_rx reserves space before consuming the next request. */
    if (context->result_count == YERTLE_RESULT_QUEUE_CAPACITY)
    {
        ++context->result_dropped;
        return;
    }
    const bool was_empty = context->result_count == 0U;
    const unsigned tail =
        (context->result_head + context->result_count) % YERTLE_RESULT_QUEUE_CAPACITY;
    context->results[tail] =
        (pending_result_t){.type = result_type,
                           .payload = {request_type, (uint8_t)request_sequence,
                                       (uint8_t)(request_sequence >> 8U), code},
                           .sequence = context->tx_sequence++,
                           .created_tick = xTaskGetTickCount()};
    ++context->result_count;
    if (was_empty)
    {
        service_result_tx(context);
    }
}

static void send_diagnostic_frame(void *context, uint8_t type, const uint8_t *payload,
                                  uint16_t length)
{
    (void)send_frame((protocol_context_t *)context, type, payload, length);
}

static void send_hello_ack(protocol_context_t *context)
{
    const uint8_t payload[] = {
        1U,
        0U,
        0U, /* firmware semantic version */
        YERTLE_PROTOCOL_VERSION,
        0x01U | YPWM_CAPABILITY | YPWM_IDLE_MONITOR_CAPABILITY | YPWM_DIRECT_CAPABILITY,
        14U | ((YPWM_REGISTER_MODE_CAPABILITY | YPWM_REGISTER_WRITE_CAPABILITY) >> 8U),
        1U | (TASK_TIMING_CAPABILITY >> 16U),
        0U /* IMU failures and optional task timings */
    };
    (void)send_frame(context, MESSAGE_HELLO_ACK, payload, sizeof(payload));
}

static void send_f103_heartbeat(protocol_context_t *context)
{
    const uint32_t uptime_ms = (uint32_t)xTaskGetTickCount();
    const uint8_t payload[] = {(uint8_t)uptime_ms,
                               (uint8_t)(uptime_ms >> 8U),
                               (uint8_t)(uptime_ms >> 16U),
                               (uint8_t)(uptime_ms >> 24U),
                               (uint8_t)context->state,
                               context->host_connected ? 1U : 0U,
                               (uint8_t)pending_safety_action,
                               0U, /* Reserved v1 unsafe-reason byte. */
                               (uint8_t)requested_fault_reason};
    (void)send_frame(context, MESSAGE_F103_HEARTBEAT, payload, sizeof(payload));
}

static void send_fsm_state(protocol_context_t *context, uint16_t request_sequence)
{
    const uint8_t payload[] = {(uint8_t)request_sequence, (uint8_t)(request_sequence >> 8U),
                               (uint8_t)context->state};
    (void)send_frame(context, MESSAGE_FSM_STATE, payload, sizeof(payload));
}

static void send_position_offsets(protocol_context_t *context,
                                  const motor_position_offsets_t *offsets)
{
    uint8_t payload[8U + YERTLE_MOTOR_COUNT * 4U] = {0};
    payload[0] = (uint8_t)offsets->request_sequence;
    payload[1] = (uint8_t)(offsets->request_sequence >> 8U);
    for (uint8_t b = 0U; b < 4U; ++b)
    {
        payload[2U + b] = (uint8_t)(offsets->uptime_ms >> (8U * b));
    }
    payload[6] = (uint8_t)offsets->valid_mask;
    payload[7] = (uint8_t)(offsets->valid_mask >> 8U);
    for (uint8_t i = 0U; i < YERTLE_MOTOR_COUNT; ++i)
    {
        const size_t p = 8U + (size_t)i * 4U;
        payload[p] = (uint8_t)offsets->motor[i].raw;
        payload[p + 1U] = (uint8_t)(offsets->motor[i].raw >> 8U);
        payload[p + 2U] = offsets->motor[i].servo_error;
        payload[p + 3U] = (uint8_t)offsets->status[i];
    }
    (void)send_frame(context, MESSAGE_POSITION_OFFSETS, payload, sizeof(payload));
}

static void send_motor_register(protocol_context_t *context, const motor_register_result_t *result)
{
    uint8_t payload[7U + MOTOR_REGISTER_MAX_LENGTH] = {(uint8_t)result->request_sequence,
                                                       (uint8_t)(result->request_sequence >> 8U),
                                                       result->motor_id,
                                                       result->address,
                                                       result->length,
                                                       (uint8_t)result->status,
                                                       result->reading.servo_error};
    const uint16_t length = result->status == MOTOR_REGISTER_OK ? result->length : 0U;
    for (uint16_t i = 0U; i < length; ++i)
    {
        payload[7U + i] = result->reading.data[i];
    }
    (void)send_frame(context, MESSAGE_MOTOR_REGISTER, payload, 7U + length);
}

static bool register_access_allowed(void)
{
    return host_protocol_get_state() == HOST_FSM_DISARMED && !host_protocol_is_stop_requested();
}

static bool register_write_allowed(void)
{
    return register_access_allowed() && motor_control_register_write_active();
}

static bool start_position_offsets(protocol_context_t *context, uint16_t sequence)
{
    if (context->register_job_active || context->offsets_job_active)
    {
        return false;
    }
    context->offsets = (motor_position_offsets_t){.request_sequence = sequence};
    for (unsigned i = 0; i < YERTLE_MOTOR_COUNT; ++i)
    {
        context->offsets.status[i] = MOTOR_DEVICE_BUSY;
    }
    context->offset_index = 0U;
    context->offset_attempts = 0U;
    context->next_offset_attempt_tick = xTaskGetTickCount();
    context->offsets_job_active = true;
    return true;
}

static void service_position_offsets(protocol_context_t *context)
{
    if (!context->offsets_job_active)
    {
        return;
    }

    /* A safety change aborts remaining reads. Keep completed IDs and mark
     * unread IDs busy in the correlated partial result. */
    if (register_access_allowed() && motor_control_position_ready())
    {
        const TickType_t now_tick = xTaskGetTickCount();
        if ((int32_t)(now_tick - context->next_offset_attempt_tick) < 0)
        {
            return;
        }
        context->next_offset_attempt_tick =
            now_tick + pdMS_TO_TICKS(YERTLE_OFFSET_ATTEMPT_PERIOD_MS);
        const uint8_t index = context->offset_index;
        motor_position_offset_t *offset = &context->offsets.motor[index];
        const motor_device_status_t status = motor_device_read_position_offset(index + 1U, offset);
        context->offsets.status[index] = status;
        ++context->offset_attempts;
        if (status == MOTOR_DEVICE_OK)
        {
            context->offsets.valid_mask |= (uint16_t)(1U << index);
        }
        if (status == MOTOR_DEVICE_OK || context->offset_attempts >= YERTLE_OFFSET_MAX_ATTEMPTS)
        {
            ++context->offset_index;
            context->offset_attempts = 0U;
        }
        if (context->offset_index < YERTLE_MOTOR_COUNT)
        {
            return;
        }
    }

    context->offsets.uptime_ms = (uint32_t)(xTaskGetTickCount() * portTICK_PERIOD_MS);
    send_position_offsets(context, &context->offsets);
    context->offsets_job_active = false;
}

static void service_motor_register(protocol_context_t *context)
{
    if (!context->register_job_active || context->active_write_slot_plus_one != 0U)
    {
        return;
    }
    motor_register_result_t *result = &context->register_read;
    result->status = register_access_allowed()
                         ? motor_device_read_register(result->motor_id, result->address,
                                                      result->length, &result->reading)
                         : MOTOR_REGISTER_BUSY;
    send_motor_register(context, result);
    context->register_job_active = false;
}

static motor_register_write_request_t decode_register_write(const uint8_t *payload)
{
    motor_register_write_request_t request = {
        .motor_id = payload[0], .address = payload[1], .length = payload[2], .options = payload[3]};
    (void)memcpy(request.data, payload + 4U, request.length);
    return request;
}

static void service_motor_register_write(protocol_context_t *context)
{
    if (context->active_write_slot_plus_one == 0U
        || context->result_count == YERTLE_RESULT_QUEUE_CAPACITY)
    {
        return;
    }

    register_write_cache_t *cached =
        &context->write_cache[context->active_write_slot_plus_one - 1U];
    const motor_register_write_request_t request = decode_register_write(cached->payload);
    motor_register_write_report_t report = motor_register_initial_report();

    /* The motor-control reservation prevents ARM during a mode write. */
    if (!register_write_allowed())
    {
        report.status = report.primary_status = MOTOR_WRITE_INVALID_STATE;
    }
    else if (motor_control_begin_register_write(request.motor_id))
    {
        if (request.address == 0x21U)
        {
            context->lease_established = false;
        }
        report = motor_device_write_register(&request, register_write_allowed);
        motor_control_finish_register_write(request.address, &report);
    }
    else
    {
        report.status = report.primary_status = MOTOR_WRITE_INVALID_STATE;
    }

    cached->code = (uint8_t)report.status;
    cached->complete = true;
    cached->completed_tick = xTaskGetTickCount();
    ++context->writes_completed;
    if (cached->code != 0U)
    {
        ++context->writes_failed;
    }
    register_write_diag_encode(cached->diagnostic, cached->sequence, &request, &report,
                               context->writes_completed, context->writes_failed);
    (void)memcpy(context->last_write_diagnostic, cached->diagnostic,
                 REGISTER_WRITE_DIAGNOSTICS_LENGTH);
    context->has_write_diagnostic = true;
    /* Send detail before ACK/NACK so clients can correlate the outcome. */
    (void)send_frame(context, REGISTER_WRITE_DIAGNOSTICS_TYPE, cached->diagnostic,
                     REGISTER_WRITE_DIAGNOSTICS_LENGTH);
    send_result(context, cached->code == 0U ? MESSAGE_ACK : MESSAGE_NACK,
                MESSAGE_SET_MOTOR_REGISTER, cached->sequence, cached->code);
    context->active_write_slot_plus_one = 0U;
    context->register_job_active = false;
}

static void handle_motor_register_write(protocol_context_t *context, uint16_t sequence,
                                        const uint8_t *payload, uint16_t length)
{
    if (length < 4U || length != 4U + payload[2])
    {
        send_result(context, MESSAGE_NACK, MESSAGE_SET_MOTOR_REGISTER, sequence,
                    ERROR_INVALID_LENGTH);
        return;
    }
    if (length > YERTLE_REGISTER_WRITE_PAYLOAD_MAX)
    {
        send_result(context, MESSAGE_NACK, MESSAGE_SET_MOTOR_REGISTER, sequence,
                    ERROR_INVALID_REGISTER);
        return;
    }
    if (!motor_control_register_write_active())
    {
        send_result(context, MESSAGE_NACK, MESSAGE_SET_MOTOR_REGISTER, sequence,
                    YPWM_REGISTER_WRITE_REQUIRED);
        return;
    }
    int free_slot = -1;
    const TickType_t now_tick = xTaskGetTickCount();
    for (unsigned i = 0U; i < YERTLE_WRITE_CACHE_CAPACITY; ++i)
    {
        register_write_cache_t *cached = &context->write_cache[i];
        if (cached->valid && cached->complete
            && (TickType_t)(now_tick - cached->completed_tick)
                   >= pdMS_TO_TICKS(YERTLE_WRITE_CACHE_LIFETIME_MS))
        {
            cached->valid = false;
        }
        if (!cached->valid)
        {
            if (free_slot < 0)
            {
                free_slot = (int)i;
            }
            continue;
        }
        if (cached->sequence != sequence)
        {
            continue;
        }
        if (cached->length != length || memcmp(cached->payload, payload, length) != 0)
        {
            send_result(context, MESSAGE_NACK, MESSAGE_SET_MOTOR_REGISTER, sequence,
                        ERROR_INVALID_REGISTER);
        }
        else if (cached->complete)
        {
            (void)send_frame(context, REGISTER_WRITE_DIAGNOSTICS_TYPE, cached->diagnostic,
                             REGISTER_WRITE_DIAGNOSTICS_LENGTH);
            send_result(context, cached->code == 0U ? MESSAGE_ACK : MESSAGE_NACK,
                        MESSAGE_SET_MOTOR_REGISTER, sequence, cached->code);
        } /* Identical in-flight duplicate: no ACK and no second job. */
        return;
    }
    /* Up to twelve mode writes may use the four-entry recent replay cache. */
    if (free_slot < 0 && payload[1] == 0x21)
    {
        for (unsigned i = 0; i < YERTLE_WRITE_CACHE_CAPACITY; ++i)
        {
            if (context->write_cache[i].complete
                && (free_slot < 0
                    || (TickType_t)(now_tick - context->write_cache[i].completed_tick)
                           > (TickType_t)(now_tick
                                          - context->write_cache[free_slot].completed_tick)))
            {
                free_slot = (int)i;
            }
        }
    }
    const motor_register_write_request_t request = decode_register_write(payload);
    const motor_register_write_status_t status = motor_register_validate_write(&request);
    if (status != MOTOR_WRITE_OK)
    {
        send_result(context, MESSAGE_NACK, MESSAGE_SET_MOTOR_REGISTER, sequence, (uint8_t)status);
        return;
    }
    if (context->state != HOST_FSM_DISARMED || host_protocol_is_stop_requested())
    {
        send_result(context, MESSAGE_NACK, MESSAGE_SET_MOTOR_REGISTER, sequence,
                    ERROR_INVALID_STATE);
        return;
    }
    if (context->register_job_active || context->offsets_job_active || free_slot < 0)
    {
        send_result(context, MESSAGE_NACK, MESSAGE_SET_MOTOR_REGISTER, sequence, ERROR_QUERY_BUSY);
        return;
    }
    register_write_cache_t *cached = &context->write_cache[free_slot];
    *cached =
        (register_write_cache_t){.valid = true, .sequence = sequence, .length = (uint8_t)length};
    (void)memcpy(cached->payload, payload, length);
    context->active_write_slot_plus_one = (uint8_t)(free_slot + 1);
    context->register_job_active = true;
}

static void send_motor_feedback(protocol_context_t *context, const motor_feedback_set_t *feedback)
{
    for (uint8_t first = 0U; first < YERTLE_MOTOR_COUNT; first += 4U)
    {
        uint8_t payload[56] = {0};
        const uint32_t sequence = feedback->sequence, uptime = feedback->uptime_ms;
        for (uint8_t b = 0U; b < 4U; ++b)
        {
            payload[b] = (uint8_t)(sequence >> (8U * b));
            payload[4U + b] = (uint8_t)(uptime >> (8U * b));
        }
        payload[8] = (uint8_t)feedback->valid_mask;
        payload[9] = (uint8_t)(feedback->valid_mask >> 8U);
        payload[10] = first + 1U;
        payload[11] = 4U;
        for (uint8_t j = 0U; j < 4U; ++j)
        {
            const motor_feedback_t *m = &feedback->motor[first + j];
            const size_t p = 12U + (size_t)j * 11U;
            payload[p] = (uint8_t)m->position;
            payload[p + 1U] = (uint8_t)((uint16_t)m->position >> 8U);
            payload[p + 2U] = (uint8_t)m->speed;
            payload[p + 3U] = (uint8_t)((uint16_t)m->speed >> 8U);
            payload[p + 4U] = (uint8_t)m->load;
            payload[p + 5U] = (uint8_t)((uint16_t)m->load >> 8U);
            payload[p + 6U] = (uint8_t)m->current;
            payload[p + 7U] = (uint8_t)((uint16_t)m->current >> 8U);
            payload[p + 8U] = m->voltage;
            payload[p + 9U] = m->temperature;
            payload[p + 10U] = m->servo_error;
        }
        (void)send_frame(context, MESSAGE_MOTOR_FEEDBACK, payload, sizeof(payload));
    }
}

/* GET_SENSOR_FEEDBACK can opt in to readiness without changing the legacy reply. */
#define SENSOR_FEEDBACK_REQUEST_IMU_READY 0x01U
#define SENSOR_FEEDBACK_REQUEST_IMU_FAILURE 0x02U

static void send_imu_feedback(protocol_context_t *context, const imu_feedback_t *feedback,
                              uint32_t snapshot_uptime_ms, uint8_t options)
{
    uint8_t payload[53] = {0};
    const int16_t values[7] = {feedback->raw.accel_x, feedback->raw.accel_y,
                               feedback->raw.accel_z, feedback->raw.temperature,
                               feedback->raw.gyro_x,  feedback->raw.gyro_y,
                               feedback->raw.gyro_z};
    for (uint8_t b = 0U; b < 4U; ++b)
    {
        payload[b] = (uint8_t)(feedback->sequence >> (8U * b));
        /* Existing hosts assemble motor and IMU frames by this shared snapshot key. */
        payload[4U + b] = (uint8_t)(snapshot_uptime_ms >> (8U * b));
    }
    payload[8] = feedback->valid ? 1U : 0U;
    if (options & SENSOR_FEEDBACK_REQUEST_IMU_READY)
    {
        payload[9] = feedback->ready ? 2U : 1U;
    }
    if (feedback->valid)
    {
        for (uint8_t i = 0U; i < 7U; ++i)
        {
            payload[10U + i * 2U] = (uint8_t)values[i];
            payload[11U + i * 2U] = (uint8_t)((uint16_t)values[i] >> 8U);
        }
    }
    const imu_i2c_failure_t *failure = &feedback->failure;
    uint16_t length = 24U;
    if ((options & SENSOR_FEEDBACK_REQUEST_IMU_FAILURE) && failure->sequence != 0U)
    {
        ypwm_put32(payload + 24, failure->sequence);
        ypwm_put32(payload + 28, feedback->failure_uptime_ms);
        ypwm_put32(payload + 32, failure->transfer_us);
        ypwm_put32(payload + 36, failure->stage_us);
        ypwm_put16(payload + 40, failure->sr1);
        ypwm_put16(payload + 42, failure->sr2);
        ypwm_put16(payload + 44, failure->cr1);
        ypwm_put16(payload + 46, failure->pin_levels);
        payload[48] = failure->operation;
        payload[49] = failure->stage;
        payload[50] = failure->reason;
        payload[51] = failure->reg;
        payload[52] = failure->detail;
        length = sizeof(payload);
    }
    (void)send_frame(context, MESSAGE_IMU_FEEDBACK, payload, length);
}

static void transition_state(protocol_context_t *context, host_fsm_state_t next, uint8_t cause,
                             bool announce)
{
    const host_fsm_state_t previous = context->state;

    if (previous == next)
    {
        return;
    }
    context->state = next;
    published_state = next;
    if (announce)
    {
        const uint8_t payload[] = {EVENT_STATE_CHANGED, (uint8_t)previous, (uint8_t)next, cause};
        (void)send_frame(context, MESSAGE_EVENT, payload, sizeof(payload));
    }
}

static void request_safe_stop(void)
{
    safe_stop_completed = false;
    pending_safety_action = HOST_SAFETY_ACTION_SAFE_STOP;
}

static void enter_safe_stop(protocol_context_t *context, host_fsm_state_t next, uint8_t cause)
{
    context->lease_established = false;
    /* Publish the safety request BEFORE the state or any blocking event TX.
     * The higher-priority actuator must never see DISARMED without its stop. */
    request_safe_stop();
    transition_state(context, next, cause, true);
}

static void set_host_connected(protocol_context_t *context, bool connected)
{
    if (context->host_connected == connected)
    {
        return;
    }
    context->host_connected = connected;
    if (!connected)
    {
        context->lease_established = false;
        context->idle_monitor_seen = false;
        context->task_timing_enabled = false;
        motor_control_connection_reset();
    }
    const uint8_t payload[] = {EVENT_HOST_LINK_CHANGED, connected ? 1U : 0U};
    (void)send_frame(context, MESSAGE_EVENT, payload, sizeof(payload));
}

static bool can_arm(const protocol_context_t *context)
{
    /* Only a connected PC can establish a lease; disconnect revokes it. */
    return context->lease_established && (context->state == HOST_FSM_DISARMED)
           && !host_protocol_is_stop_requested() && !context->register_job_active
           && !context->offsets_job_active && !motor_control_register_write_active()
           && motor_control_can_arm() && motor_device_register_lock_uncertain_mask() == 0U
           && (TickType_t)(xTaskGetTickCount() - context->last_host_heartbeat_tick)
                  < pdMS_TO_TICKS(YERTLE_HOST_TIMEOUT_MS);
}

static void try_enter_control_ready(protocol_context_t *context)
{
    if (can_arm(context))
    {
        motor_control_on_armed();
        transition_state(context, HOST_FSM_ARMED, STATE_CAUSE_LEASE_READY, true);
    }
}

static void expire_host_link(protocol_context_t *context)
{
    const TickType_t now_tick = xTaskGetTickCount();
    /* An ARMED/leased controller requires accepted heartbeat RX. Idle monitor
     * queries may keep the link alive, but NEVER establish/renew an ARM lease.
     * Expire before telemetry; local TX cannot prove host liveness. */
    TickType_t age_ticks = (TickType_t)(now_tick - context->last_host_heartbeat_tick);
    if (context->state == HOST_FSM_DISARMED && !context->lease_established
        && context->idle_monitor_seen)
    {
        const TickType_t monitor_age_ticks =
            (TickType_t)(now_tick - context->last_idle_monitor_tick);
        if (monitor_age_ticks < age_ticks)
        {
            age_ticks = monitor_age_ticks;
        }
    }
    if (context->host_connected && age_ticks >= pdMS_TO_TICKS(YERTLE_HOST_TIMEOUT_MS))
    {
        if (context->state == HOST_FSM_ARMED)
        {
            enter_safe_stop(context, HOST_FSM_DISARMED, STATE_CAUSE_HEARTBEAT_TIMEOUT);
        }
        set_host_connected(context, false);
    }
}

static void service_safety_state(protocol_context_t *context)
{
    if (requested_motor_stop)
    {
        requested_motor_stop = false;
        enter_safe_stop(context, HOST_FSM_DISARMED, STATE_CAUSE_MOTOR_STOP);
    }
    if (safe_stop_completed)
    {
        safe_stop_completed = false;
        /* A heartbeat received during STOPPING keeps the link alive only. */
        context->lease_established = false;
        pending_safety_action = HOST_SAFETY_ACTION_NONE;
        if (context->state == HOST_FSM_FAULT)
        {
            requested_fault_reason = HOST_FAULT_NONE;
            requested_target_timeout = false;
            transition_state(context, HOST_FSM_DISARMED, STATE_CAUSE_SAFE_STOP_COMPLETE, true);
        }
    }

    if ((requested_fault_reason != HOST_FAULT_NONE) && (context->state != HOST_FSM_FAULT))
    {
        enter_safe_stop(context, HOST_FSM_FAULT, STATE_CAUSE_FAULT);
    }
    if (requested_target_timeout)
    {
        if (context->state == HOST_FSM_ARMED)
        {
            enter_safe_stop(context, HOST_FSM_DISARMED, STATE_CAUSE_TARGET_TIMEOUT);
        }
        /* Do not clear the request before publishing its replacement stop. */
        requested_target_timeout = false;
    }
}

static void service_link_heartbeat(protocol_context_t *context)
{
    service_safety_state(context);
    expire_host_link(context);

    const TickType_t attempted_at = xTaskGetTickCount();
    if ((TickType_t)(attempted_at - context->last_f103_heartbeat_tick)
        >= pdMS_TO_TICKS(YERTLE_HEARTBEAT_PERIOD_MS))
    {
        context->last_f103_heartbeat_tick = attempted_at;
        send_f103_heartbeat(context);
    }
}

static bool validate_frame(const uint8_t *raw, size_t raw_length, uint8_t *type, uint16_t *sequence)
{
    if (raw_length < (YERTLE_PROTOCOL_HEADER_SIZE + YERTLE_PROTOCOL_CRC_SIZE))
    {
        return false;
    }

    const uint16_t payload_length = (uint16_t)raw[5] | ((uint16_t)raw[6] << 8U);
    const size_t expected_length =
        YERTLE_PROTOCOL_HEADER_SIZE + payload_length + YERTLE_PROTOCOL_CRC_SIZE;
    if ((payload_length > YERTLE_PROTOCOL_MAX_PAYLOAD) || (expected_length != raw_length))
    {
        return false;
    }
    if (crc16_ccitt(raw, raw_length - YERTLE_PROTOCOL_CRC_SIZE)
        != ((uint16_t)raw[raw_length - 2U] | ((uint16_t)raw[raw_length - 1U] << 8U)))
    {
        return false;
    }

    *type = raw[1];
    *sequence = (uint16_t)raw[3] | ((uint16_t)raw[4] << 8U);
    return true;
}

static void handle_frame(protocol_context_t *context, const uint8_t *raw, size_t raw_length)
{
    uint8_t type;
    uint16_t sequence;
    if (!validate_frame(raw, raw_length, &type, &sequence))
    {
        return;
    }
    if (raw[0] != YERTLE_PROTOCOL_VERSION)
    {
        send_result(context, MESSAGE_NACK, type, sequence, ERROR_UNSUPPORTED_VERSION);
        return;
    }
    if (raw[2] != 0U)
    {
        send_result(context, MESSAGE_NACK, type, sequence, ERROR_INVALID_FLAGS);
        return;
    }
    const bool extended_sensor_feedback =
        type == MESSAGE_GET_SENSOR_FEEDBACK && raw[5] == 1U && raw[6] == 0U;
    if (type != MESSAGE_SET_JOINT_TARGETS && type != MESSAGE_GET_MOTOR_REGISTER
        && type != MESSAGE_SET_MOTOR_REGISTER && type != MESSAGE_SET_MOTOR_PWM
        && !extended_sensor_feedback && ((raw[5] != 0U) || (raw[6] != 0U)))
    {
        send_result(context, MESSAGE_NACK, type, sequence, ERROR_INVALID_LENGTH);
        return;
    }

    const uint8_t sensor_options = extended_sensor_feedback ? raw[YERTLE_PROTOCOL_HEADER_SIZE] : 0U;
    if (extended_sensor_feedback && sensor_options != SENSOR_FEEDBACK_REQUEST_IMU_READY
        && sensor_options
               != (SENSOR_FEEDBACK_REQUEST_IMU_READY | SENSOR_FEEDBACK_REQUEST_IMU_FAILURE)
        && sensor_options
               != (SENSOR_FEEDBACK_REQUEST_IMU_READY | SENSOR_FEEDBACK_REQUEST_IMU_FAILURE
                   | TASK_TIMING_REQUEST))
    {
        send_result(context, MESSAGE_NACK, type, sequence, ERROR_INVALID_FLAGS);
        return;
    }

    /* Safety and link freshness precede every valid request, even when RX
     * remains nonempty or a previous response took time to transmit. */
    service_safety_state(context);
    expire_host_link(context);

    /* Idle monitor requests keep the connection alive without creating an ARM lease. */
    if (context->host_connected && context->state == HOST_FSM_DISARMED
        && !context->lease_established
        && (type == MESSAGE_GET_SENSOR_FEEDBACK || type == MESSAGE_GET_FSM_STATE
            || type == MESSAGE_GET_UART_STATS || type == MESSAGE_ENTER_REGISTER_WRITE
            || type == MESSAGE_EXIT_REGISTER_WRITE || type == MESSAGE_SET_MOTOR_REGISTER
            || (type == MESSAGE_GET_MOTOR_REGISTER && raw[5] == 3U && raw[6] == 0U
                && motor_register_request_valid(raw[7], raw[8], raw[9]))))
    {
        context->last_idle_monitor_tick = xTaskGetTickCount();
        context->idle_monitor_seen = true;
    }

    if (motor_control_register_write_active()
        && (type == MESSAGE_SET_JOINT_TARGETS || type == MESSAGE_SET_MOTOR_PWM
            || type == MESSAGE_HEARTBEAT))
    {
        send_result(context, MESSAGE_NACK, type, sequence, YPWM_REGISTER_WRITE_ACTIVE);
        return;
    }

    switch (type)
    {
    case MESSAGE_SET_MOTOR_PWM:
    {
        if (raw[5] != YPWM_DIRECT_LENGTH || raw[6])
        {
            send_result(context, MESSAGE_NACK, type, sequence, ERROR_INVALID_LENGTH);
            break;
        }
        if (!context->host_connected)
        {
            send_result(context, MESSAGE_NACK, type, sequence, ERROR_NOT_CONNECTED);
            break;
        }
        if (context->register_job_active || context->offsets_job_active)
        {
            send_result(context, MESSAGE_NACK, type, sequence, ERROR_TARGET_BUSY);
            break;
        }
        int16_t duty[12];
        for (unsigned i = 0; i < 12; ++i)
        {
            const uint16_t word = ypwm_u16(raw + 7 + 2 * i);
            duty[i] = (int16_t)(word < 32768U ? (int32_t)word : (int32_t)word - 65536);
        }
        const uint8_t error = pwm_control_submit_raw(duty, sequence);
        if (error)
        {
            send_result(context, MESSAGE_NACK, type, sequence, error);
        }
        /* Success is acknowledged by service_pwm after actuator UART TX. */
        break;
    }
    case MESSAGE_ENTER_REGISTER_WRITE:
    case MESSAGE_EXIT_REGISTER_WRITE:
    {
        uint8_t result;
        if (!context->host_connected)
        {
            result = ERROR_NOT_CONNECTED;
        }
        else if (context->register_job_active || context->offsets_job_active)
        {
            result = ERROR_QUERY_BUSY;
        }
        else
        {
            result = motor_control_set_register_write(type == MESSAGE_ENTER_REGISTER_WRITE);
        }
        if (result == YPWM_OK)
        {
            context->lease_established = false;
            context->last_idle_monitor_tick = xTaskGetTickCount();
            context->idle_monitor_seen = true;
        }
        send_result(context, result == YPWM_OK ? MESSAGE_ACK : MESSAGE_NACK, type, sequence,
                    result);
        break;
    }
    case MESSAGE_SET_MOTOR_REGISTER:
        handle_motor_register_write(context, sequence, raw + YERTLE_PROTOCOL_HEADER_SIZE,
                                    (uint16_t)raw[5] | ((uint16_t)raw[6] << 8U));
        break;
    case MESSAGE_GET_MOTOR_REGISTER:
    {
        if (raw[5] != 3U || raw[6] != 0U)
        {
            send_result(context, MESSAGE_NACK, type, sequence, ERROR_INVALID_LENGTH);
            break;
        }
        const uint8_t id = raw[7], address = raw[8], length = raw[9];
        if (!motor_register_request_valid(id, address, length))
        {
            send_result(context, MESSAGE_NACK, type, sequence, ERROR_INVALID_REGISTER);
            break;
        }
        if (context->state != HOST_FSM_DISARMED || host_protocol_is_stop_requested())
        {
            send_result(context, MESSAGE_NACK, type, sequence, ERROR_INVALID_STATE);
            break;
        }
        motor_register_result_t request = {.request_sequence = sequence,
                                           .motor_id = id,
                                           .address = address,
                                           .length = length,
                                           .status = MOTOR_REGISTER_BUSY};
        if (context->register_job_active || context->offsets_job_active)
        {
            send_motor_register(context, &request);
        }
        else
        {
            context->register_read = request;
            context->register_job_active = true;
        }
        break;
    }
    case MESSAGE_GET_POSITION_OFFSETS:
    {
        /* Motor-read-only; successful values also persist to F103 Flash while DISARMED. */
        const bool accepted =
            context->state == HOST_FSM_DISARMED && !host_protocol_is_stop_requested()
            && motor_control_position_ready() && start_position_offsets(context, sequence);
        send_result(context, accepted ? MESSAGE_ACK : MESSAGE_NACK, type, sequence,
                    accepted ? 0U : ERROR_QUERY_BUSY);
        break;
    }
    case MESSAGE_GET_FSM_STATE:
        /* Read-only: never refreshes the host lease or changes the FSM. */
        send_fsm_state(context, sequence);
        break;
    case MESSAGE_GET_SENSOR_FEEDBACK:
    {
        context->task_timing_enabled = (sensor_options & TASK_TIMING_REQUEST) != 0U;
        if (context->task_timing_enabled)
        {
            context->task_timing_requested_tick = xTaskGetTickCount();
        }
        motor_feedback_set_t feedback;
        imu_feedback_t imu;
        pmw3901_feedback_t flow;
        if (!sensor_get_extended_feedback_snapshot(&feedback, &imu, &flow)
            || feedback.sequence == 0U)
        {
            send_result(context, MESSAGE_NACK, type, sequence, ERROR_FEEDBACK_UNAVAILABLE);
        }
        else
        {
            /* Optional flow precedes the unchanged required frames. Old hosts
             * ignore this type; new hosts never wait for it separately. */
            uint8_t optical_payload[OPTICAL_FLOW_PAYLOAD_SIZE];
            optical_encode(optical_payload, sequence, feedback.sequence, feedback.uptime_ms, &flow);
            (void)send_frame(context, OPTICAL_FLOW_MESSAGE_TYPE, optical_payload,
                             sizeof optical_payload);
            send_motor_feedback(context, &feedback);
            send_imu_feedback(context, &imu, feedback.uptime_ms, sensor_options);
        }
        break;
    }
    case MESSAGE_SET_JOINT_TARGETS:
    {
        if (raw[5] != YERTLE_MOTOR_COUNT * 5U || raw[6] != 0U)
        {
            send_result(context, MESSAGE_NACK, type, sequence, ERROR_INVALID_LENGTH);
            break;
        }
        if (!motor_control_accepts_targets() || !context->host_connected
            || context->state != HOST_FSM_ARMED || host_protocol_is_stop_requested())
        {
            send_result(context, MESSAGE_NACK, type, sequence, ERROR_INVALID_STATE);
            break;
        }
        motor_target_set_t targets = {0};
        targets.sequence = sequence;
        for (uint8_t i = 0U; i < YERTLE_MOTOR_COUNT; ++i)
        {
            const size_t offset = YERTLE_PROTOCOL_HEADER_SIZE + (size_t)i * 5U;
            targets.motor[i].position = (uint16_t)raw[offset] | ((uint16_t)raw[offset + 1U] << 8U);
            targets.motor[i].speed =
                (uint16_t)raw[offset + 2U] | ((uint16_t)raw[offset + 3U] << 8U);
            targets.motor[i].acceleration = raw[offset + 4U];
        }
        if (!motor_device_validate_targets(&targets))
        {
            send_result(context, MESSAGE_NACK, type, sequence, ERROR_INVALID_TARGET);
        }
        else if (!motor_control_submit_targets(&targets))
        {
            send_result(context, MESSAGE_NACK, type, sequence, ERROR_TARGET_BUSY);
        }
        else
        {
            send_result(context, MESSAGE_ACK, type, sequence, 0U);
        }
        break;
    }
    case MESSAGE_GET_UART_STATS:
    {
        /* Read-only diagnostic: does not refresh the control lease or ARM. */
        uart_diagnostics_send(context, send_diagnostic_frame);
        /* Extra diagnostic frames are restricted to disarmed operation: a
         * legacy host can issue GET_UART_STATS while control is active. */
        if (!host_protocol_is_armed())
        {
            uart_diagnostics_send_motor_buses(context, send_diagnostic_frame, sequence);
            pmw3901_spi_send_diagnostics(context, send_diagnostic_frame, sequence);
        }
        if (context->has_write_diagnostic)
        {
            (void)send_frame(context, REGISTER_WRITE_DIAGNOSTICS_TYPE,
                             context->last_write_diagnostic, REGISTER_WRITE_DIAGNOSTICS_LENGTH);
        }
        uint8_t status[YPWM_STATUS_LENGTH];
        if (pwm_control_status(status, true))
        {
            (void)send_frame(context, MESSAGE_EVENT, status, sizeof status);
        }
        break;
    }
    case MESSAGE_HELLO:
    {
        motor_control_connection_reset();
        /* New connection gets a first-heartbeat grace period. Repeated HELLO
         * on an established link must not refresh the heartbeat watchdog. */
        if (!context->host_connected)
        {
            context->last_host_heartbeat_tick = xTaskGetTickCount();
        }
        set_host_connected(context, true);
        send_hello_ack(context);
        send_result(context, MESSAGE_ACK, type, sequence, 0U);
        break;
    }
    case MESSAGE_HEARTBEAT:
        if (!context->host_connected)
        {
            send_result(context, MESSAGE_NACK, type, sequence, ERROR_NOT_CONNECTED);
            break;
        }
        context->last_host_heartbeat_tick = xTaskGetTickCount();
        context->idle_monitor_seen = false;
        context->lease_established = true;
        send_result(context, MESSAGE_ACK, type, sequence, 0U);
        break;
    default:
        send_result(context, MESSAGE_NACK, type, sequence, ERROR_UNKNOWN_MESSAGE);
        break;
    }
}

static void process_host_rx(protocol_context_t *context)
{
    const TickType_t started_tick = xTaskGetTickCount();
    unsigned bytes = 0U, frames = 0U;
    while (context->result_count < YERTLE_RESULT_QUEUE_CAPACITY && bytes < YERTLE_RX_BYTES_PER_CYCLE
           && frames < YERTLE_RX_FRAMES_PER_CYCLE
           && (TickType_t)(xTaskGetTickCount() - started_tick) < pdMS_TO_TICKS(YERTLE_RX_BUDGET_MS))
    {
        uint8_t byte;
        bool discontinuity = false;
        const bool available = host_uart_try_read(&byte, &discontinuity);
        if (discontinuity)
        {
            context->encoded_length = 0U;
        }
        if (!available)
        {
            break;
        }
        ++bytes;
        if (byte == 0U)
        {
            if (context->encoded_length > 0U)
            {
                ++frames;
                size_t decoded_length = 0U;
                if (cobs_decode(context->encoded, context->encoded_length, context->decoded,
                                &decoded_length))
                {
                    handle_frame(context, context->decoded, decoded_length);
                }
            }
            context->encoded_length = 0U;
        }
        else if (context->encoded_length < sizeof(context->encoded))
        {
            context->encoded[context->encoded_length++] = byte;
        }
        else
        {
            context->encoded_length = 0U;
        }
    }
}

static void service_pwm(protocol_context_t *context)
{
    uint16_t raw_sequence;
    uint8_t raw_result;
    if (pwm_control_take_raw_result(&raw_sequence, &raw_result))
    {
        send_result(context, raw_result ? MESSAGE_NACK : MESSAGE_ACK, MESSAGE_SET_MOTOR_PWM,
                    raw_sequence, raw_result);
    }
    uint8_t status[YPWM_STATUS_LENGTH];
    if (pwm_control_status(status, false))
    {
        (void)send_frame(context, MESSAGE_EVENT, status, sizeof status);
    }
}

/* Best-effort low priority diagnostics. At most one 76-byte wire frame per
 * 2ms pass (~0.76ms at1Mbps). Always service safety, RX, queued ACKs, sensors,
 * mode results and heartbeat first. A failed critical TX suppresses logging. */
static void service_pid_detail(protocol_context_t *context)
{
    if (!context->host_connected || context->result_count || context->register_job_active)
    {
        return;
    }
    uint8_t bytes[YPWM_PID_DETAIL_LENGTH];
    if (pwm_control_stop_detail(bytes))
    {
        (void)send_frame(context, MESSAGE_EVENT, bytes, 20);
        return;
    }
    uint8_t snapshot[YPWM_STOP_SNAPSHOT_LENGTH];
    if (pwm_control_stop_snapshot(snapshot))
    {
        const bool sent = send_frame(context, MESSAGE_EVENT, snapshot, sizeof snapshot);
        pwm_control_stop_snapshot_result(sent);
        return;
    }
    if (pwm_control_take_pid_output(bytes))
    {
        if (!send_frame(context, MESSAGE_EVENT, bytes, YPWM_PID_OUTPUT_LENGTH))
        {
            pwm_control_pid_output_tx_failed();
        }
        return;
    }
    if (pwm_control_pid_detail(bytes))
    {
        pwm_control_pid_detail_result(send_frame(context, MESSAGE_EVENT, bytes, sizeof bytes));
    }
    if (pwm_control_pid_stats(bytes))
    {
        (void)send_frame(context, MESSAGE_EVENT, bytes, YPWM_PID_STATS_LENGTH);
    }
}

static bool service_optical_failure(protocol_context_t *context)
{
    static TickType_t next;
    static bool paced;
    const TickType_t now_tick = xTaskGetTickCount();
    if (!context->host_connected || context->result_count || context->register_job_active
        || (paced && (int32_t)(now_tick - next) < 0))
    {
        return false;
    }
    uint8_t payload[64];
    if (!pmw3901_spi_auto_payload(payload))
    {
        return false;
    }
    const bool sent = send_frame(context, PMW_SPI_DIAGNOSTIC_TYPE, payload, sizeof payload);
    pmw3901_spi_auto_result(sent);
    next = xTaskGetTickCount() + pdMS_TO_TICKS(sent ? 20U : 100U);
    paced = true;
    return true;
}

static void report_host_state(protocol_context_t *context)
{
    service_link_heartbeat(context);
    if (!service_optical_failure(context))
    {
        service_pid_detail(context);
    }
}

static void service_task_timing(protocol_context_t *context)
{
    const TickType_t now_tick = xTaskGetTickCount();
    if (!context->host_connected || !context->task_timing_enabled || context->result_count
        || now_tick - context->task_timing_requested_tick >= pdMS_TO_TICKS(500U)
        || now_tick - context->task_timing_sent_tick < pdMS_TO_TICKS(100U))
    {
        return;
    }

    context->task_timing_sent_tick = now_tick;
    uint8_t payload[TASK_TIMING_PAYLOAD_SIZE];
    uint32_t sequence =
        task_timing_encode(TIMING_SENSOR, true, context->task_timing_failure_seq, payload);
    if (sequence)
    {
        if (send_frame(context, TASK_TIMING_MESSAGE, payload, sizeof payload))
        {
            context->task_timing_failure_seq = sequence;
        }
        return;
    }

    const task_timing_id_t id = (task_timing_id_t)context->task_timing_next;
    context->task_timing_next = (uint8_t)((id + 1U) % TIMING_TASK_COUNT);
    sequence = task_timing_encode(id, false, context->task_timing_seq[id], payload);
    if (sequence && send_frame(context, TASK_TIMING_MESSAGE, payload, sizeof payload))
    {
        context->task_timing_seq[id] = sequence;
    }
}

void host_protocol_task(void *argument)
{
    /* One host task owns the replay/diagnostic cache. Keep it off the 2 KiB
     * task stack, especially when serializing nested UART diagnostic frames. */
    static protocol_context_t context;
    (void)memset(&context, 0, sizeof(context));

    (void)argument;
    context.last_host_heartbeat_tick = xTaskGetTickCount();
    context.last_f103_heartbeat_tick = context.last_host_heartbeat_tick;
    /* Publish the boot stop before DISARMED: the higher-priority actuator
     * must not verify a persisted mode in the gap between these operations. */
    request_safe_stop();
    transition_state(&context, HOST_FSM_DISARMED, STATE_CAUSE_BOOT_COMPLETE, false);

    for (;;)
    {
        task_timing_begin(TIMING_HOST, HOST_SAFETY);
        service_safety_state(&context);
        expire_host_link(&context);
        task_timing_phase(TIMING_HOST, HOST_RESULT_TX);
        service_result_tx(&context);
        /* A failed TX can consume 20 ms; recheck safety before accepting RX. */
        task_timing_phase(TIMING_HOST, HOST_SAFETY);
        service_safety_state(&context);
        expire_host_link(&context);
        task_timing_phase(TIMING_HOST, HOST_RX);
        process_host_rx(&context);
        task_timing_phase(TIMING_HOST, HOST_SAFETY);
        service_safety_state(&context);
        expire_host_link(&context);

        if (context.offsets_job_active || context.register_job_active)
        {
            task_timing_phase(TIMING_HOST, HOST_REGISTER);
            service_position_offsets(&context);
            service_motor_register(&context);
            service_motor_register_write(&context);
            task_timing_phase(TIMING_HOST, HOST_SAFETY);
            service_safety_state(&context);
            expire_host_link(&context);
        }

        /* Safety and link checks above precede the transition and reporting. */
        task_timing_phase(TIMING_HOST, HOST_CONTROL);
        try_enter_control_ready(&context);
        service_pwm(&context);
        task_timing_phase(TIMING_HOST, HOST_REPORT);
        report_host_state(&context);
        service_task_timing(&context);
        task_timing_end(TIMING_HOST, 0U);

        vTaskDelay(pdMS_TO_TICKS(2));
    }
}

void host_protocol_complete_safe_stop(void)
{
    safe_stop_completed = true;
}

void host_protocol_latch_fault(host_fault_reason_t reason)
{
    if (reason != HOST_FAULT_NONE)
    {
        requested_fault_reason = reason;
    }
}

void host_protocol_request_target_timeout(void)
{
    requested_target_timeout = true;
}
void host_protocol_request_motor_stop(void)
{
    requested_motor_stop = true;
}

host_fsm_state_t host_protocol_get_state(void)
{
    return published_state;
}

bool host_protocol_is_armed(void)
{
    return published_state == HOST_FSM_ARMED;
}

bool host_protocol_is_stop_requested(void)
{
    return pending_safety_action != HOST_SAFETY_ACTION_NONE
           || requested_fault_reason != HOST_FAULT_NONE || requested_target_timeout
           || requested_motor_stop;
}
