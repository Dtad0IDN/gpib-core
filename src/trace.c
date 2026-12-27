/**
 * @file trace.c
 * @brief Binary trace ring: fixed-size records, oldest-drop overflow with counting.
 */
#include <string.h>

#include "gpib_internal.h"
#include "message_internal.h"
#include "gpib/gpib_diag.h"

#if GPIB_CFG_TRACE_EVENTS > 0

static uint32_t group(uint16_t kind) {
#if GPIB_API_ENABLED
    if (kind >= GPIB_TRC_API_CONNECT && kind <= GPIB_TRC_API_LATE) return GPIB_DIAG_API;
#endif
    switch (kind) {
    case GPIB_TRC_PUBLISH: case GPIB_TRC_ACCEPT: case GPIB_TRC_COMPLETE:
    case GPIB_TRC_ACCOUNT: case GPIB_TRC_DEADLINE_EXPIRE: return GPIB_DIAG_EXEC;
    case GPIB_TRC_SUBMIT: case GPIB_TRC_SUBMIT_BLOCK: case GPIB_TRC_ACK_BLOCK:
    case GPIB_TRC_ACK_TXN: case GPIB_TRC_CANCEL: case GPIB_TRC_RESULT:
    case GPIB_TRC_NOT_CIC: return GPIB_DIAG_TXN;
    case GPIB_TRC_SAMPLE_FAILED: case GPIB_TRC_SAMPLE_OK: case GPIB_TRC_SRQ:
    case GPIB_TRC_DEVICE_CMD: case GPIB_TRC_STALE_DROP: return GPIB_DIAG_PORT;
    case GPIB_TRC_FSM: case GPIB_TRC_EDGE: return GPIB_DIAG_FSM;
    case GPIB_TRC_STALL: case GPIB_TRC_RESUME: case GPIB_TRC_PROCESS_GAP:
        return GPIB_DIAG_PROGRESS;
    case GPIB_TRC_REMOTE_SCPI: return GPIB_DIAG_SCPI;
    case GPIB_TRC_REMOTE_ESR: case GPIB_TRC_REMOTE_STB:
    case GPIB_TRC_REMOTE_ESE: case GPIB_TRC_REMOTE_SRE: return GPIB_DIAG_STATUS;
    case GPIB_TRC_MSG_IN: case GPIB_TRC_MSG_UNIT: case GPIB_TRC_MSG_OUT:
    case GPIB_TRC_MSG_WAIT: case GPIB_TRC_MSG_REJECT: return GPIB_DIAG_MESSAGES;
    case GPIB_TRC_MSG_REG: case GPIB_TRC_MSG_FIFO: return GPIB_DIAG_STATUS;
    case GPIB_TRC_SCPI_ERROR: case GPIB_TRC_SCPI_OVERFLOW: return GPIB_DIAG_SCPI;
    case GPIB_TRC_BLOCK_HOLD:
    case GPIB_TRC_BLOCK_READY:
    case GPIB_TRC_QUEUE_WAIT:
    case GPIB_TRC_POOL_FULL:
    case GPIB_TRC_ACK_WAIT:
    case GPIB_TRC_ACK_LATE:
    case GPIB_TRC_ACK_REJECT:
    case GPIB_TRC_MBX_WAIT:
    case GPIB_TRC_MBX_RESUME:
    case GPIB_TRC_EVENT_DROP:
    case GPIB_TRC_RX_NEED_BUFFER:
    case GPIB_TRC_DETACH_WAIT:
    case GPIB_TRC_DETACH_RESUME:
        return GPIB_DIAG_RESOURCES;
    case GPIB_TRC_BUS: return GPIB_DIAG_BUS;
    case GPIB_TRC_VISA: return GPIB_DIAG_VISA;
    default: return GPIB_DIAG_CORE;
    }
}

static void write_record(struct gpib_context *ctx, uint16_t kind, uint16_t a,
    uint16_t b, uint32_t c, const uint64_t *stamp) {
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) {
        return;
    }
#if GPIB_CFG_DIAG_LEVEL == 1
    switch (kind) {
    case GPIB_TRC_RESULT:
        if (b == GPIB_TERM_COMPLETED) return;
        break;
    case GPIB_TRC_VISA:
        if (!(c & UINT32_C(0x80000000))) return;
        break;
    case GPIB_TRC_REMOTE_SCPI:
        if (!b) return;
        break;
    case GPIB_TRC_MSG_FIFO:
        if (b != MSG_FULL) return;
        break;
    case GPIB_TRC_EVENT_DROP:
    case GPIB_TRC_SCPI_ERROR: case GPIB_TRC_SCPI_OVERFLOW: case GPIB_TRC_MSG_REJECT:
#if GPIB_API_ENABLED
    case GPIB_TRC_API_FAIL: case GPIB_TRC_API_REJECT:
    case GPIB_TRC_API_DROP: case GPIB_TRC_API_LATE:
#endif
    case GPIB_TRC_FAULT: case GPIB_TRC_EMERGENCY: case GPIB_TRC_QUARANTINE:
    case GPIB_TRC_STALE_DROP: case GPIB_TRC_DEADLINE_EXPIRE:
    case GPIB_TRC_SAMPLE_FAILED: case GPIB_TRC_NOT_CIC: break;
    default: return;
    }
#endif
    if (ctx->diag_exclude && (ctx->diag_exclude & group(kind))) return;
    size_t i = ctx->trace_head;
    ctx->trace.ts_us[i] = stamp ? *stamp : ctx->port->now_us(ctx->port->user);
    ctx->trace.tag[i].kind = kind;
    ctx->trace.tag[i].a = a;
    ctx->trace.tag[i].b = b;
    ctx->trace.c[i] = c;
    ctx->trace_head = (ctx->trace_head + 1u) % GPIB_CFG_TRACE_EVENTS;
    if (ctx->trace_count < GPIB_CFG_TRACE_EVENTS) {
        ctx->trace_count++;
    } else {
        /* Full ring: the oldest record is dropped and counted, never
         * coalesced (REQ-058 wrap policy [P]). */
        ctx->trace_dropped++;
    }
}

void gpib_trace_write(struct gpib_context *ctx, uint16_t kind, uint16_t a,
    uint16_t b, uint32_t c) {
    write_record(ctx, kind, a, b, c, NULL);
}

void gpib_trace_write_at(struct gpib_context *ctx, uint16_t kind, uint16_t a,
    uint16_t b, uint32_t c, uint64_t stamp) {
    write_record(ctx, kind, a, b, c, &stamp);
}

gpib_status_t gpib_trace_query(gpib_context_t *ctx, gpib_trace_info_t *out) {
    if (ctx == NULL || out == NULL) {
        return GPIB_INVALID_ARGUMENT;
    }
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) {
        return GPIB_INVALID_HANDLE;
    }
    out->count = ctx->trace_count;
    out->dropped = ctx->trace_dropped;
    return GPIB_OK;
}

gpib_status_t gpib_trace_dump(gpib_context_t *ctx, gpib_trace_event_t *events,
    size_t cap, size_t *n) {
    if (ctx == NULL || events == NULL || n == NULL) {
        return GPIB_INVALID_ARGUMENT;
    }
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) {
        return GPIB_INVALID_HANDLE;
    }
    size_t want = (cap < ctx->trace_count) ? cap : ctx->trace_count;
    /* Oldest valid record position; non-consuming copy. */
    size_t oldest = (ctx->trace_head + GPIB_CFG_TRACE_EVENTS - ctx->trace_count) %
                    GPIB_CFG_TRACE_EVENTS;
    for (size_t i = 0; i < want; i++) {
        size_t pos = (oldest + i) % GPIB_CFG_TRACE_EVENTS;
        /* Clear public record padding for reproducible binary dumps. */
        memset(&events[i], 0, sizeof(events[i]));
        events[i].ts_us = ctx->trace.ts_us[pos];
        events[i].kind = ctx->trace.tag[pos].kind;
        events[i].a = ctx->trace.tag[pos].a;
        events[i].b = ctx->trace.tag[pos].b;
        events[i].c = ctx->trace.c[pos];
    }
    *n = want;
    return GPIB_OK;
}

#else /* tracing disabled at compile time */

gpib_status_t gpib_trace_query(gpib_context_t *ctx, gpib_trace_info_t *out) {
    if (ctx == NULL || out == NULL) {
        return GPIB_INVALID_ARGUMENT;
    }
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) {
        return GPIB_INVALID_HANDLE;
    }
    out->count = 0;
    out->dropped = 0;
    return GPIB_OK;
}

gpib_status_t gpib_trace_dump(gpib_context_t *ctx, gpib_trace_event_t *events,
    size_t cap, size_t *n) {
    if (ctx == NULL || events == NULL || n == NULL) {
        return GPIB_INVALID_ARGUMENT;
    }
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) {
        return GPIB_INVALID_HANDLE;
    }
    (void)cap;
    *n = 0;
    return GPIB_OK;
}

#endif
