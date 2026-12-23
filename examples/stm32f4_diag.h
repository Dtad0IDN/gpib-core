#ifndef STM32F4_DIAG_H
#define STM32F4_DIAG_H
#include "stm32f4xx_hal.h"
#include "gpib/gpib_diag.h"
gpib_status_t board_diag_tick(gpib_context_t *ctx, UART_HandleTypeDef *uart,
    uint64_t monotonic_us);
#endif
