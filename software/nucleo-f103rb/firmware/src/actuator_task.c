#include "actuator_task.h"

#include "FreeRTOS.h"
#include "task.h"

#include "motor_control.h"
#include "task_timing.h"

#define ACTUATOR_PERIOD_MS 10U

void actuator_task(void *argument)
{
    (void)argument;
    TickType_t last_wake_tick = xTaskGetTickCount();

    for (;;)
    {
        task_timing_begin(TIMING_ACTUATOR, ACTUATOR_DISPATCH);
        motor_control_service();
        task_timing_end(TIMING_ACTUATOR, 0U);
        vTaskDelayUntil(&last_wake_tick, pdMS_TO_TICKS(ACTUATOR_PERIOD_MS));
    }
}
