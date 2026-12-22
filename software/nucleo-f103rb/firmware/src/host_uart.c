#include "host_uart.h"

#include "stm32f1xx.h"
#include "FreeRTOS.h"
#include "task.h"

#include "board_clock.h"
#include "uart_diagnostics.h"
#include "host_rx_dma.h"
#include "host_tx_dma.h"

#define HOST_TX_TIMEOUT_MS 20U
#define HOST_TX_DMA_FLAGS (DMA_ISR_TCIF7 | DMA_ISR_TEIF7)

typedef enum
{
    TX_IDLE,
    TX_DMA_ACTIVE,
    TX_WAIT_TC,
    TX_DONE,
    TX_DMA_ERROR
} tx_state_t;
static volatile tx_state_t tx_state;
static TaskHandle_t volatile tx_owner;
static volatile uart_isr_stats_t *tx_stats;

static void clear_tx_dma_flags(void)
{
    DMA1->IFCR = DMA_IFCR_CGIF7;
#ifdef HOST_TX_DMA_TEST
    DMA1->ISR &= ~HOST_TX_DMA_FLAGS;
#endif
}

static void disable_tx_dma(void)
{
    USART2->CR3 &= ~USART_CR3_DMAT;
    DMA1_Channel7->CCR &= ~DMA_CCR_EN;
    clear_tx_dma_flags();
}

void host_uart_init(void)
{
    RCC->APB2ENR |= RCC_APB2ENR_IOPAEN;
    RCC->APB1ENR |= RCC_APB1ENR_USART2EN;
    RCC->AHBENR |= RCC_AHBENR_DMA1EN;
    (void)RCC->AHBENR;

    /* PA2: USART2_TX, alternate-function push-pull, 50 MHz. */
    GPIOA->CRL = (GPIOA->CRL & ~(GPIO_CRL_MODE2 | GPIO_CRL_CNF2)) | GPIO_CRL_MODE2_0
                 | GPIO_CRL_MODE2_1 | GPIO_CRL_CNF2_1;
    /* PA3: USART2_RX, floating input. */
    GPIOA->CRL = (GPIOA->CRL & ~(GPIO_CRL_MODE3 | GPIO_CRL_CNF3)) | GPIO_CRL_CNF3_0;

    USART2->BRR = (board_apb1_clock_hz() + (HOST_UART_BAUD_BPS / 2U)) / HOST_UART_BAUD_BPS;
    USART2->CR3 = 0U;
    USART2->CR1 = USART_CR1_TE | USART_CR1_UE;
    tx_stats = uart_diagnostics_port(1U);
    disable_tx_dma();
    NVIC_ClearPendingIRQ(DMA1_Channel7_IRQn);
    NVIC_SetPriority(DMA1_Channel7_IRQn, configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY);
    NVIC_EnableIRQ(DMA1_Channel7_IRQn);
    host_rx_dma_init();
}

/* Also called by the task at the deadline with both USART2 and DMA7 IRQs masked. */
static void take_dma_result(void)
{
    const uint32_t flags = DMA1->ISR & HOST_TX_DMA_FLAGS;
    if (tx_state != TX_DMA_ACTIVE || !flags)
    {
        return;
    }
    disable_tx_dma();
    if (flags & DMA_ISR_TEIF7)
    {
        tx_state = TX_DMA_ERROR;
    }
    else
    {
        /* DMA complete only means the final byte reached DR. */
        tx_state = TX_WAIT_TC;
        USART2->CR1 |= USART_CR1_TCIE;
    }
}

static void take_wire_result(uint32_t status)
{
    if (tx_state == TX_WAIT_TC && (status & USART_SR_TC))
    {
        USART2->CR1 &= ~USART_CR1_TCIE;
        tx_state = TX_DONE;
    }
}

static void notify_tx_owner(void)
{
    BaseType_t wake = pdFALSE;
    vTaskNotifyGiveFromISR(tx_owner, &wake);
    portYIELD_FROM_ISR(wake);
}

void DMA1_Channel7_IRQHandler(void)
{
    const uint32_t started_cycle = DWT->CYCCNT;
    /* Spurious pending IRQ after abort has no owner and cannot complete a frame. */
    if (tx_state == TX_DMA_ACTIVE)
    {
        take_dma_result();
        take_wire_result(USART2->SR);
        if (tx_state == TX_DONE || tx_state == TX_DMA_ERROR)
        {
            notify_tx_owner();
        }
    }
    uart_isr_timing_finish(tx_stats, started_cycle);
}

void host_uart_tx_irq(uint32_t status)
{
    if (tx_state != TX_WAIT_TC)
    {
        return;
    }
    take_wire_result(status);
    if (tx_state == TX_DONE)
    {
        notify_tx_owner();
    }
}

bool host_uart_write_bytes(const uint8_t *data, size_t length)
{
    if (length == 0U)
    {
        return true;
    }
    if (data == NULL || length > UINT16_MAX)
    {
        return false;
    }
    const TickType_t started_tick = xTaskGetTickCount();
    const TickType_t limit = pdMS_TO_TICKS(HOST_TX_TIMEOUT_MS);
    (void)ulTaskNotifyTake(pdTRUE, 0U);

    taskENTER_CRITICAL();
    tx_owner = xTaskGetCurrentTaskHandle();
    tx_state = TX_DMA_ACTIVE;
    clear_tx_dma_flags();
    /* TC is write-zero-to-clear. Do not clear pending RX error flags. */
#ifdef HOST_TX_DMA_TEST
    USART2->SR &= ~USART_SR_TC;
#else
    USART2->SR = (uint32_t)~USART_SR_TC;
#endif
    DMA1_Channel7->CPAR = (uintptr_t)&USART2->DR;
    DMA1_Channel7->CMAR = (uintptr_t)data;
    DMA1_Channel7->CNDTR = (uint32_t)length;
    __DMB();
    DMA1_Channel7->CCR = DMA_CCR_DIR | DMA_CCR_MINC | DMA_CCR_TCIE | DMA_CCR_TEIE | DMA_CCR_EN;
    USART2->CR3 |= USART_CR3_DMAT;
    taskEXIT_CRITICAL();

    while (tx_state != TX_DONE && tx_state != TX_DMA_ERROR)
    {
        const TickType_t elapsed_ticks = xTaskGetTickCount() - started_tick;
        if (elapsed_ticks >= limit)
        {
            break;
        }
        (void)ulTaskNotifyTake(pdTRUE, limit - elapsed_ticks);
    }

    taskENTER_CRITICAL();
    /* Both hardware flags may have arrived as the wait expired. */
    take_dma_result();
    take_wire_result(USART2->SR);
    const bool sent = tx_state == TX_DONE;
    USART2->CR1 &= ~USART_CR1_TCIE;
    disable_tx_dma();
    __DMB(); /* The caller's buffer must no longer be accessed by DMA. */
    const uint32_t left = DMA1_Channel7->CNDTR;
    tx_state = TX_IDLE;
    tx_owner = NULL;
    NVIC_ClearPendingIRQ(DMA1_Channel7_IRQn);
    taskEXIT_CRITICAL();

    if (left <= length)
    {
        uart_diagnostics_tx_bytes(1U, (uint32_t)length - left);
    }
    if (!sent)
    {
        uart_diagnostics_timeout(1U);
    }
    return sent;
}

bool host_uart_try_read(uint8_t *byte, bool *discontinuity)
{
    return host_rx_dma_try_read(byte, discontinuity);
}
