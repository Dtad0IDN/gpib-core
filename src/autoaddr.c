/* IEEE 488.2-1992 5.8 and 13.4. One accepted DAB per transition, no allocation. */
#include "gpib_internal.h"
#include "message_internal.h"

static gpib_status_t bind_module(gpib_context_t *ctx, gpib_4882_t *m, uint8_t phase) {
    if (!ctx || !m || !m->idn[0]) return GPIB_INVALID_ARGUMENT;
    if (ctx->lifecycle != GPIB_LC_INITIALIZED || ctx->device_module ||
        m->aad.phase != AA_OFF || m->line_len || m->waiting || m->line_suppressed)
        return GPIB_INVALID_STATE;
    if (!gpib_line_mode(ctx) || ctx->system_controller) return GPIB_UNSUPPORTED;
    ctx->device_module = m;
#if GPIB_CFG_DIAG_LEVEL > 0
    m->diag.owner = ctx;
    m->diag.emit = gpib_trace_write;
    gpib_msg_status(m, true);
#endif
    m->aad.phase = phase;
    return GPIB_OK;
}

gpib_status_t gpib_4882_bind_device(gpib_context_t *ctx, gpib_4882_t *m) {
    return bind_module(ctx, m, AA_FIXED);
}

gpib_status_t gpib_4882_bind_autoaddr(gpib_context_t *ctx, gpib_4882_t *m) {
    return bind_module(ctx, m, AA_NORMAL);
}

/* 5.8: clear the complete output path, including any response staged
 * before MTA. Cancel via the ledger so every borrowed block returns to
 * its owner. Commands are accepted in DEV_WAIT, never during a TX byte. */
void gpib_discard_responses(gpib_context_t *ctx) {
    for (uint16_t i = 0; i < GPIB_CFG_MAX_OPERATIONS; ++i) {
        const struct gpib_txn_record *tr = &ctx->txn[i];
        if (tr->state == TXN_OPEN && tr->kind == GPIB_REQ_DEV_TX) {
            gpib_handle_t txn = gpib_make_handle(ctx, GPIB_HANDLE_TXN, i,
                                                tr->generation);
            (void)gpib_request_cancel(ctx, txn);
        }
    }
}

void gpib_auto_clear(gpib_context_t *ctx, bool ifc) {
    gpib_4882_t *m = ctx->device_module;
    if (ifc) {
        /* IFC resets T/L in the caller. It is not Device Clear. */
        if (m->aad.phase >= AA_NORMAL) m->aad.phase = AA_NORMAL;
        m->aad.rsv = false;
        return;
    }
    if (m->aad.phase == AA_DISABLED) {
        /* DCL restores the listeners hidden from FINDLSTN. */
        ctx->line.ln.state = GPIB_L_LADS;
        MON_ADDRESS(ctx, GPIB_WHY_AUTO_ADDRESS);
        ctx->line.addr.lads = true;
    }
    gpib_discard_responses(ctx);
    gpib_4882_device_clear(m);
}

/* pos is an absolute offset in IDN up to the third comma, then an
 * offset in the binary current-address field. Zero marks field end. */
static uint8_t identifier(const gpib_context_t *ctx) {
    const gpib_4882_t *m = ctx->device_module;
    unsigned i = m->aad.pos;
    if (m->aad.field < 3)
        return m->idn[i] == ',' ? 0 : (uint8_t)m->idn[i];
    if (!i) return gpib_mk_mla(ctx->own_address.primary);
    if (i == 1 && ctx->own_address.secondary_present)
        return gpib_mk_sad(ctx->own_address.secondary);
    return 0;
}

static void assign(gpib_context_t *ctx, uint8_t secondary) {
    /* Commit both halves together. Ordinary set_address would reset LACS. */
    gpib_4882_t *m = ctx->device_module;
    uint8_t primary = m->aad.primary;
    ctx->own_address.primary = ctx->line.addr.own_primary = primary;
    ctx->line.tk.own_primary = ctx->line.ln.own_primary = primary;
    ctx->own_address.secondary = secondary;
    ctx->line.tk.own_secondary = ctx->line.ln.own_secondary = secondary;
    m->aad.phase = AA_ASSIGNED;
}

void gpib_auto_dab(gpib_context_t *ctx) {
    gpib_4882_t *m = ctx->device_module;
    uint8_t b = m->aad.dab;
    m->aad.rsv = false;
    switch (m->aad.phase) {
    case AA_FIXED:
    case AA_NORMAL: {
        /* The first new DAB interrupts an unread response (6.3.2).
         * Do not let a waiting TX refer to a recycled reply buffer. */
        if (!m->line_len && m->resp_len) gpib_discard_responses(ctx);
        char c = (char)b;
        (void)gpib_4882_accept(m, &c, 1);
        if (m->aad.end) (void)gpib_4882_feed_end(m);
        if (m->aad.phase == AA_DISABLED) {
            ctx->line.ln.state = GPIB_L_LIDS;
            ctx->line.ln.sec = GPIB_L_LPIS;
            MON_ADDRESS(ctx, GPIB_WHY_AUTO_ADDRESS);
            ctx->line.addr.lads = false;
        }
        break;
    }
    case AA_STX:
        if (b == 2) {
            m->aad.field = m->aad.pos = 0;
            m->aad.phase = AA_PROBE;
        }
        break;
    case AA_PROBE:
        if (b != 127) {
            /* A longer competing field won the previous probe. */
            m->aad.phase = AA_STX;
        } else if (identifier(ctx)) {
            m->aad.rsv = true;
            m->aad.phase = AA_COMPARE;
        } else if (++m->aad.field == 4) {
            m->aad.phase = AA_END;
        } else {
            m->aad.pos = m->aad.field == 3 ? 0 : (uint8_t)(m->aad.pos + 1);
        }
        break;
    case AA_COMPARE:
        if (!(b & 128u)) {
            m->aad.rsv = b > identifier(ctx);
        } else if ((b & 127u) == identifier(ctx)) {
            ++m->aad.pos;
            m->aad.phase = AA_PROBE;
        } else {
            m->aad.phase = AA_STX;
        }
        break;
    case AA_END:
        m->aad.phase = b == 127 ? AA_PRIMARY : AA_STX;
        break;
    case AA_PRIMARY:
        if (b < 32 || b > 62) {
            m->aad.phase = AA_STX;
            break;
        }
        m->aad.primary = b & 31u;
        if (ctx->own_address.secondary_present) m->aad.phase = AA_SECONDARY;
        else assign(ctx, 0);
        break;
    case AA_SECONDARY:
        if (b >= 96 && b <= 126) assign(ctx, b & 31u);
        else m->aad.phase = AA_STX;
        break;
    default: /* Assigned devices still handshake and discard every DAB. */
        break;
    }
}
