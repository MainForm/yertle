#ifndef TEST_FREERTOS_H
#define TEST_FREERTOS_H
#include <stdint.h>
#define portTICK_PERIOD_MS 1U
typedef uint32_t TickType_t;
#define pdMS_TO_TICKS(ms) ((TickType_t)(ms))
#define portMAX_DELAY UINT32_MAX
#ifdef HOST_TX_DMA_TEST
typedef int BaseType_t;
typedef void *TaskHandle_t;
#define pdTRUE 1
#define pdFALSE 0
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5U
void test_tx_enter(void);
void test_tx_exit(void);
#define taskENTER_CRITICAL() test_tx_enter()
#define taskEXIT_CRITICAL() test_tx_exit()
#define portYIELD_FROM_ISR(woken) ((void)(woken))
#else
/* Reintroducing diagnostic critical sections must fail the test build. */
#define taskENTER_CRITICAL() DIAGNOSTICS_MUST_NOT_MASK_INTERRUPTS
#define taskEXIT_CRITICAL() DIAGNOSTICS_MUST_NOT_MASK_INTERRUPTS
#endif
#endif
