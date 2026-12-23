/* Compile in the CubeIDE application, not in the portable GPIB library.
 * One dedicated UART TX, normal DMA mode, DMA and USART IRQs enabled.
 * Keep tx in DMA-accessible SRAM. No other writers to this UART.
 * Call after gpib_process() from the same owner. No HAL code in the FSM. */
#include "stm32f4_diag.h"
#include <string.h>

#if GPIB_CFG_DIAG_LEVEL > 0
static gpib_diag_stream_t stream;
static uint8_t tx[GPIB_DIAG_LINE_MAX];

static bool start_tx(void *user, const char *line, size_t n) {
    UART_HandleTypeDef *uart = user;
    if (uart->gState != HAL_UART_STATE_READY || n > sizeof(tx)) return false;
    memcpy(tx, line, n);
    return HAL_UART_Transmit_DMA(uart, tx, (uint16_t)n) == HAL_OK;
}
#endif

gpib_status_t board_diag_tick(gpib_context_t *ctx, UART_HandleTypeDef *uart,
    uint64_t monotonic_us) {
#if GPIB_CFG_DIAG_LEVEL > 0
    if (!uart || !uart->hdmatx) return GPIB_INVALID_ARGUMENT;
    if (uart->gState != HAL_UART_STATE_READY) return GPIB_BUSY_RESOURCES;
    return gpib_diag_poll(ctx, &stream, monotonic_us, UINT64_C(1000000), start_tx, uart);
#else
    (void)ctx; (void)uart; (void)monotonic_us;
    return GPIB_UNSUPPORTED;
#endif
}
