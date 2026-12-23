/* Module E observer. Standalone use has no dependency on the bus or UART. */
#include "message_internal.h"

#if GPIB_CFG_DIAG_LEVEL > 0
void gpib_msg_emit(gpib_4882_t *m, uint16_t kind, uint16_t a, uint16_t b, uint32_t c) {
    if (m->diag.emit) m->diag.emit(m->diag.owner, kind, a, b, c);
}

void gpib_msg_status(gpib_4882_t *m, bool force) {
    uint32_t regs = m->esr | ((uint32_t)m->ese << 8) | ((uint32_t)m->sre << 16) |
        ((uint32_t)m->stb << 24);
    uint16_t flags = (uint16_t)(m->mss | (m->reqt << 1) | (gpib_4882_ist(m) << 2) |
        (m->opc_armed << 3));
    if (!force && m->diag.registers == regs && m->diag.pre == m->pre && m->diag.flags == flags)
        return;
    m->diag.registers = regs;
    m->diag.pre = m->pre;
    m->diag.flags = flags;
    MSG_EVENT(m, MSG_REG, m->pre, flags, regs);
}

void gpib_msg_input(gpib_4882_t *m, bool suppressed) {
    MSG_COUNT(m, messages);
    if (suppressed) MSG_COUNT(m, suppressed);
    MSG_EVENT(m, MSG_IN, m->line_len, suppressed, m->diag.message);
}

void gpib_msg_output(gpib_4882_t *m, unsigned action) {
    if (action == MSG_READY) MSG_COUNT(m, responses);
    if (action == MSG_DONE) MSG_COUNT(m, consumed);
    if (action == MSG_DISCARD || action == MSG_CLEAR || action == MSG_OVERFLOW)
        MSG_COUNT(m, discarded);
    /* Include NL and preserve the original length on completion or discard. */
    unsigned size = m->resp_len ? m->resp_len + 1u : 0u;
    unsigned sent = action == MSG_DONE ? size : m->resp_sent;
    MSG_EVENT(m, MSG_OUT, action, size, sent);
}
#endif

#if GPIB_CFG_DIAG_LEVEL > 0 || GPIB_CFG_SCPI_QUERIES
void gpib_msg_error(gpib_4882_t *m, int16_t code, uint16_t offset) {
    gpib_4882_error_t item = { m->diag.message, offset, code };
    MSG_COUNT(m, errors);
    MSG(m->diag.last = item);
    MSG_EVENT(m, SCPI_ERROR, code, offset, item.message);
    unsigned pos = (unsigned)m->diag.head + m->diag.count;
    if (m->diag.count == GPIB_CFG_ERROR_DEPTH) {
        /* Preserve the oldest records. Replace the newest once with -350.
         * Count both the evicted real entry and each rejected arrival. */
        pos = (pos - 1u) % GPIB_CFG_ERROR_DEPTH;
        MSG_COUNT(m, lost_errors);
        if (m->diag.fifo[pos].code == -350) return;
        MSG_COUNT(m, lost_errors);
        item.code = -350;
        MSG_EVENT(m, SCPI_OVERFLOW, m->diag.count, 0, m->diag.counts.lost_errors);
    } else {
        pos %= GPIB_CFG_ERROR_DEPTH;
        ++m->diag.count;
        MSG(if (m->diag.count > m->diag.counts.peak_errors) m->diag.counts.peak_errors = m->diag.count);
    }
    m->diag.fifo[pos] = item;
}
#endif

gpib_status_t gpib_4882_error_peek(const gpib_4882_t *m, size_t index, gpib_4882_error_t *out) {
    if (!m || !out) return GPIB_INVALID_ARGUMENT;
#if GPIB_CFG_DIAG_LEVEL > 0 || GPIB_CFG_SCPI_QUERIES
    if (index >= m->diag.count) return GPIB_NO_RESULT;
    *out = m->diag.fifo[(m->diag.head + index) % GPIB_CFG_ERROR_DEPTH];
    return GPIB_OK;
#else
    (void)index;
    return GPIB_UNSUPPORTED;
#endif
}

gpib_status_t gpib_4882_error_pop(gpib_4882_t *m, gpib_4882_error_t *out) {
    gpib_status_t result = gpib_4882_error_peek(m, 0, out);
#if GPIB_CFG_DIAG_LEVEL > 0 || GPIB_CFG_SCPI_QUERIES
    if (result == GPIB_OK) {
        m->diag.head = (uint8_t)((m->diag.head + 1u) % GPIB_CFG_ERROR_DEPTH);
        --m->diag.count;
    }
#endif
    return result;
}

gpib_status_t gpib_4882_diag(const gpib_4882_t *m, gpib_4882_report_t *out) {
    if (!m || !out) return GPIB_INVALID_ARGUMENT;
#if GPIB_CFG_DIAG_LEVEL > 0
    *out = (gpib_4882_report_t){
        .counts = m->diag.counts, .message = m->diag.message, .last_error = m->diag.last,
        .block_left = m->block_left, .input = m->line_len,
        .output = m->resp_len ? (uint16_t)(m->resp_len + 1u) : 0,
        .confirmed = m->resp_sent, .resume_at = m->waiting ? m->resume_at : 0,
        .framing = m->framing, .waiting = m->waiting, .errors = m->diag.count,
        .suppressed = m->line_suppressed, .overflow = m->resp_overflow,
        .available = !m->waiting && m->resp_len != 0,
        .pre = m->pre, .esr = m->esr, .ese = m->ese, .sre = m->sre, .stb = m->stb,
        .enabled = m->enabled, .mss = m->mss, .reqt = m->reqt, .ist = gpib_4882_ist(m),
        .opc = m->opc_armed, .pending = !gpib_4882_nop(m), .dirty = m->stb_dirty
    };
    out->source_count = m->source_count;
    for (unsigned i = 0; i < m->source_count; ++i) {
        gpib_4882_source_report_t *dst = &out->sources[i];
        const gpib_4882_source_t *src = &m->sources[i];
        dst->summary = src->summary;
        dst->queue = src->queue;
        if (src->queue) {
            dst->count = src->fifo.count;
            dst->capacity = src->fifo.capacity;
        } else {
            dst->condition = src->reg.condition;
            dst->events = src->reg.events;
            dst->enable = src->reg.enable;
        }
    }
    if (out->available) out->remaining = (uint16_t)(out->output - out->confirmed);
    return GPIB_OK;
#else
    return GPIB_UNSUPPORTED;
#endif
}
