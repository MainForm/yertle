#include "FreeRTOS.h"
#include "task.h"

#include "host_uart.h"
#include "host_protocol.h"
#include "actuator_task.h"
#include "motor_control.h"
#include "board_clock.h"
#include "motor_device.h"
#include "sensor_task.h"
#include "task_timing.h"

/* Required by newlib-nano when the vendor startup invokes __libc_init_array. */
void _init(void)
{
}

void _fini(void)
{
}

/*
 * Application startup. Hardware drivers and shared RTOS objects are created
 * before the scheduler so no task can observe a partially initialized device.
 */
int main(void)
{
    static sensor_devices_t sensors;
    BaseType_t created;
    TaskHandle_t handle;

    board_clock_init();
    (void) pmw3901_device_init(&sensors.optical_flow);
    (void) imu_device_init(&sensors.imu);
    host_uart_init();
    configASSERT(motor_device_init());
    motor_control_init();
    configASSERT(feedback_buffer_init(&sensors));

    created = xTaskCreate(host_protocol_task,
                          "host-proto",
                          /* Result FIFO, diagnostic serialization and register driver calls. */
                          configMINIMAL_STACK_SIZE * 4U,
                          NULL,
                          tskIDLE_PRIORITY + 3U,
                          &handle);
    configASSERT(created == pdPASS);
    task_timing_register(TIMING_HOST, handle);

    created = xTaskCreate(actuator_task,
                          "actuator",
                          /* ARM .su: actuator376 + service440 + PID344/raw256;
                           * reserve nested motor driver/RTOS calls + margin. */
                          configMINIMAL_STACK_SIZE * 5U,
                          NULL,
                          tskIDLE_PRIORITY + 4U,
                          &handle);
    configASSERT(created == pdPASS);
    task_timing_register(TIMING_ACTUATOR, handle);

    created = xTaskCreate(sensor_task,
                          "sensors",
                          /* Motor, IMU and optical acquisition, diagnostics and RTOS headroom. */
                          configMINIMAL_STACK_SIZE * 3U,
                          &sensors,
                          tskIDLE_PRIORITY + 2U,
                          &handle);
    configASSERT(created == pdPASS);
    task_timing_register(TIMING_SENSOR, handle);

    vTaskStartScheduler();

    for (;;) {
        /* Scheduler starts only if heap allocation and port setup succeed. */
    }
}

void vApplicationStackOverflowHook(TaskHandle_t task, char *task_name)
{
    (void) task;
    (void) task_name;

    taskDISABLE_INTERRUPTS();
    for (;;) {
    }
}
