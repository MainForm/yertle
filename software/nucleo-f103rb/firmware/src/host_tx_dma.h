#ifndef HOST_TX_DMA_H
#define HOST_TX_DMA_H

#include <stdint.h>

/* Called only by the shared USART2 ISR with its SR snapshot. */
void host_uart_tx_irq(uint32_t status);

#endif
