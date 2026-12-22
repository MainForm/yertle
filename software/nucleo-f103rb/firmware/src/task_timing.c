#include "task_timing.h"

#if defined(TASK_TIMING_TEST)
extern uint32_t task_timing_test_cycles(void);
#define TIMING_CYCLES() task_timing_test_cycles()
static uint32_t lock_timing(void)
{
    return 0U;
}
static void unlock_timing(uint32_t saved)
{
    (void)saved;
}
#define CYCLES_PER_US() 64U
#else
#include "stm32f1xx.h"

#define TIMING_CYCLES() (DWT->CYCCNT)
#define CYCLES_PER_US() (SystemCoreClock / 1000000U)
static uint32_t lock_timing(void)
{
    const uint32_t mask = __get_PRIMASK();
    __disable_irq();
    return mask;
}
static void unlock_timing(uint32_t mask)
{
    __set_PRIMASK(mask);
}
#endif

typedef struct
{
    uint32_t wall, scheduled;
} times_t;
typedef struct
{
    uint32_t sequence;
    uint8_t visited, failure_flags;
    times_t total, phase[TASK_TIMING_PHASES];
} timing_record_t;
typedef struct
{
    const void *handle;
    volatile uint32_t scheduled;
    unsigned phase;
    times_t cycle_started, phase_started;
    timing_record_t working, latest;
} task_profile_t;

static task_profile_t tasks[TIMING_TASK_COUNT];
static timing_record_t sensor_failure;
static volatile task_timing_id_t current = TIMING_TASK_COUNT;
static volatile uint32_t slice_started;

void task_timing_register(task_timing_id_t id, const void *handle)
{
    tasks[id].handle = handle;
}

void task_timing_switched_in(const void *handle)
{
    for (unsigned i = 0U; i < TIMING_TASK_COUNT; ++i)
    {
        if (tasks[i].handle == handle)
        {
            slice_started = TIMING_CYCLES();
            current = (task_timing_id_t)i;
            return;
        }
    }
}

void task_timing_switched_out(void)
{
    if (current != TIMING_TASK_COUNT)
    {
        tasks[current].scheduled += TIMING_CYCLES() - slice_started;
        current = TIMING_TASK_COUNT;
    }
}

static times_t stamp(task_timing_id_t id)
{
    const uint32_t saved = lock_timing();
    const uint32_t now = TIMING_CYCLES();
    const times_t t = {now, tasks[id].scheduled + (current == id ? now - slice_started : 0U)};
    unlock_timing(saved);
    return t;
}

void task_timing_begin(task_timing_id_t id, unsigned phase)
{
    task_profile_t *task = &tasks[id];
    task->working = (timing_record_t){.sequence = task->working.sequence + 1U};
    if (!task->working.sequence)
    {
        ++task->working.sequence;
    }
    task->phase = phase;
    task->cycle_started = task->phase_started = stamp(id);
}

static void finish_phase(task_profile_t *task, times_t now)
{
    times_t *time = &task->working.phase[task->phase];
    time->wall += now.wall - task->phase_started.wall;
    time->scheduled += now.scheduled - task->phase_started.scheduled;
    task->working.visited |= (uint8_t)(1U << task->phase);
}

void task_timing_phase(task_timing_id_t id, unsigned phase)
{
    task_profile_t *task = &tasks[id];
    if (task->phase == phase)
    {
        return;
    }
    const times_t now = stamp(id);
    finish_phase(task, now);
    task->phase = phase;
    task->phase_started = now;
}

void task_timing_end(task_timing_id_t id, uint8_t failure_flags)
{
    task_profile_t *task = &tasks[id];
    const times_t now = stamp(id);
    finish_phase(task, now);
    task->working.total = (times_t){now.wall - task->cycle_started.wall,
                                    now.scheduled - task->cycle_started.scheduled};
    task->working.failure_flags = failure_flags;

    const uint32_t saved = lock_timing();
    task->latest = task->working;
    if (id == TIMING_SENSOR && failure_flags)
    {
        sensor_failure = task->working;
    }
    unlock_timing(saved);
}

static void pack32(uint8_t *out, uint32_t value)
{
    for (unsigned i = 0; i < 4U; ++i)
    {
        out[i] = (uint8_t)(value >> (8U * i));
    }
}

static void pack_time(uint8_t *out, times_t time)
{
    pack32(out, time.wall / CYCLES_PER_US());
    pack32(out + 4, time.scheduled / CYCLES_PER_US());
}

uint32_t task_timing_encode(task_timing_id_t id, bool failure, uint32_t after,
                            uint8_t payload[TASK_TIMING_PAYLOAD_SIZE])
{
    const uint32_t saved = lock_timing();
    const timing_record_t record = failure ? sensor_failure : tasks[id].latest;
    unlock_timing(saved);
    if (!record.sequence || record.sequence == after)
    {
        return 0U;
    }

    payload[0] = 1U;
    payload[1] = (uint8_t)id;
    payload[2] = record.failure_flags | (failure ? 0x80U : 0U);
    payload[3] = record.visited;
    pack32(payload + 4, record.sequence);
    pack_time(payload + 8, record.total);
    for (unsigned i = 0; i < TASK_TIMING_PHASES; ++i)
    {
        pack_time(payload + 16 + 8U * i, record.phase[i]);
    }
    return record.sequence;
}
