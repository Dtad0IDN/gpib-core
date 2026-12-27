/* Diagnostics observe the owner. Never request a line sample or touch payloads. */
#include <string.h>
#include "gpib_internal.h"

#if GPIB_CFG_DIAG_LEVEL > 0
static uint64_t clock_us(const struct gpib_context *ctx) {
    return ctx->port->now_us(ctx->port->user);
}

static void states(const struct gpib_context *ctx, uint8_t *s) {
    s[GPIB_FSM_SH] = (uint8_t)ctx->line.sh.state;
    s[GPIB_FSM_AH] = (uint8_t)ctx->line.ah.state;
    s[GPIB_FSM_T] = (uint8_t)ctx->line.tk.state;
    s[GPIB_FSM_SP] = (uint8_t)ctx->line.tk.sp;
    s[GPIB_FSM_TE] = (uint8_t)ctx->line.tk.sec;
    s[GPIB_FSM_L] = (uint8_t)ctx->line.ln.state;
    s[GPIB_FSM_LE] = (uint8_t)ctx->line.ln.sec;
    s[GPIB_FSM_SR] = (uint8_t)ctx->sr.state;
    s[GPIB_FSM_RL] = (uint8_t)ctx->rl.state;
    s[GPIB_FSM_DC] = (uint8_t)ctx->dc.state;
    s[GPIB_FSM_DT] = (uint8_t)ctx->dt.state;
    s[GPIB_FSM_PP] = (uint8_t)ctx->pp.state;
    s[GPIB_FSM_PP_CFG] = (uint8_t)ctx->pp.cfg;
    s[GPIB_FSM_C] = (uint8_t)ctx->line.ctrl.main;
    s[GPIB_FSM_C_SRQ] = (uint8_t)ctx->line.ctrl.srq;
    s[GPIB_FSM_C_SC] = (uint8_t)ctx->line.ctrl.sc;
    s[GPIB_FSM_C_IFC] = (uint8_t)ctx->line.ctrl.ifc;
    s[GPIB_FSM_C_REN] = (uint8_t)ctx->line.ctrl.ren;
}

void gpib_monitor_init(struct gpib_context *ctx) {
#if GPIB_CFG_DIAG_LEVEL >= 2
    ctx->monitor.threshold = GPIB_CFG_STALL_US;
#endif
#if GPIB_CFG_DIAG_LEVEL >= 3
    uint64_t now = clock_us(ctx);
    states(ctx, ctx->monitor.current);
    for (unsigned i = 0; i < GPIB_FSM_COUNT; ++i) {
        ctx->monitor.since[i] = now;
        ctx->monitor.previous[i] = ctx->monitor.current[i];
    }
#endif
    (void)ctx;
}

void gpib_monitor_process(struct gpib_context *ctx) {
    uint64_t now = clock_us(ctx);
    if (ctx->monitor.processed) ctx->monitor.process_gap_us = now - ctx->monitor.process_us;
#if GPIB_CFG_DIAG_LEVEL >= 2
    uint64_t gap = ctx->monitor.process_gap_us;
    if (ctx->monitor.threshold && gap >= ctx->monitor.threshold && gpib_action_busy(ctx))
        gpib_trace_write_at(ctx, GPIB_TRC_PROCESS_GAP, ctx->action.generation, 0,
            gap > UINT32_MAX ? UINT32_MAX : (uint32_t)gap, now);
#endif
    ctx->monitor.processed = true;
    ctx->monitor.process_us = now;
}

gpib_diag_wait_t gpib_monitor_wait(const struct gpib_context *ctx) {
    if (!gpib_action_busy(ctx)) return GPIB_WAIT_IDLE;
    if (ctx->action.state == GPIB_ACTION_PUBLISHED) return GPIB_WAIT_DISPATCH;
    if (!gpib_line_mode(ctx)) return GPIB_WAIT_BYTE_PORT;
    if (ctx->diag_sample_failed) return GPIB_WAIT_PORT_SAMPLE;
    switch (ctx->line.seq) {
    case GPIB_LSEQ_DEV_WAIT: return GPIB_WAIT_DEVICE_ADDRESS;
    case GPIB_LSEQ_WAIT_REN: case GPIB_LSEQ_RESET_REN: return GPIB_WAIT_REN;
    case GPIB_LSEQ_RESET_IFC: return GPIB_WAIT_IFC;
    case GPIB_LSEQ_PPOLL_IDY: return GPIB_WAIT_PPOLL;
    case GPIB_LSEQ_TAKE_CONTROL: return GPIB_WAIT_CONTROL;
    case GPIB_LSEQ_DATA_RX: case GPIB_LSEQ_LISTEN_CMDS:
        switch (ctx->line.ah.state) {
        case GPIB_AH_ACRS: return GPIB_WAIT_DAV;
        case GPIB_AH_AWNS: return GPIB_WAIT_DAV_RELEASE;
        case GPIB_AH_ACDS: return (ctx->monitor.lines & 8u) ? GPIB_WAIT_T3 : GPIB_WAIT_LOCAL_READY;
        case GPIB_AH_ANRS: return GPIB_WAIT_LOCAL_READY;
        default: break;
        }
        break;
    case GPIB_LSEQ_DATA_TX: case GPIB_LSEQ_CMD: case GPIB_LSEQ_EPILOGUE:
        if (ctx->line.sh.state == GPIB_SH_STRS) return GPIB_WAIT_NDAC;
        if (ctx->line.sh.state == GPIB_SH_SDYS) {
            if (ctx->monitor.lines & 2u) return GPIB_WAIT_NRFD;
            if (ctx->line.empty_wait) return GPIB_WAIT_NO_ACCEPTOR_CHECK;
            return GPIB_WAIT_T1;
        }
        break;
    default: break;
    }
    return GPIB_WAIT_EXECUTOR;
}

#if GPIB_CFG_DIAG_LEVEL >= 2
/* A service call alone, unrelated SRQ activity or a failed read is not progress. */
static bool moved(struct gpib_context *ctx) {
    bool data = ctx->line.seq != GPIB_LSEQ_DEV_WAIT;
    bool changed = ctx->monitor.committed != ctx->action.committed ||
        ctx->monitor.phase != ctx->line.seq ||
        ctx->monitor.action_state != ctx->action.state ||
        (data && (ctx->monitor.cmd != ctx->line.cmd_pos ||
                  ctx->monitor.post != ctx->line.post_pos ||
                  ctx->monitor.sh != ctx->line.sh.state ||
                  ctx->monitor.ah != ctx->line.ah.state ||
                  ctx->monitor.ctrl != ctx->line.ctrl.main));
    if (changed) {
        ctx->monitor.committed = ctx->action.committed;
        ctx->monitor.action_state = ctx->action.state;
        ctx->monitor.cmd = ctx->line.cmd_pos;
        ctx->monitor.post = ctx->line.post_pos;
        ctx->monitor.phase = ctx->line.seq;
        ctx->monitor.sh = (uint8_t)ctx->line.sh.state;
        ctx->monitor.ah = (uint8_t)ctx->line.ah.state;
        ctx->monitor.ctrl = (uint8_t)ctx->line.ctrl.main;
    }
    return changed;
}

void gpib_monitor_tick(struct gpib_context *ctx) {
    bool active = gpib_action_busy(ctx);
    if (!active && !ctx->monitor.stalled) return;
    uint64_t now = clock_us(ctx);
    uint64_t dt = now - ctx->monitor.progress_us;
    uint32_t duration = dt > UINT32_MAX ? UINT32_MAX : (uint32_t)dt;
    if (!active || moved(ctx)) {
        if (ctx->monitor.stalled && (active || ctx->action.stop_cause == GPIB_TERM_COMPLETED))
            gpib_trace_write_at(ctx, GPIB_TRC_RESUME, ctx->action.generation, 0, duration, now);
        ctx->monitor.stalled = false;
        ctx->monitor.progress_us = now;
    } else if (ctx->monitor.threshold && dt >= ctx->monitor.threshold &&
               !ctx->monitor.stalled && ctx->action.stop_cause == GPIB_TERM_NONE) {
        ctx->monitor.stalled = true;
        gpib_trace_write_at(ctx, GPIB_TRC_STALL, ctx->action.generation,
            (uint16_t)gpib_monitor_wait(ctx), duration, now);
    }
}
#endif

void gpib_monitor_start(struct gpib_context *ctx) {
    ctx->monitor.progress_us = clock_us(ctx);
#if GPIB_CFG_DIAG_LEVEL >= 2
    ctx->monitor.stalled = false;
    (void)moved(ctx);
#endif
}

static void report(struct gpib_context *ctx, gpib_diag_report_t *out, int queued_slot) {
    memset(out, 0, sizeof(*out));
    out->epoch = ctx->epoch;
    out->time_us = clock_us(ctx);
    out->process_gap_us = ctx->monitor.process_gap_us;
    out->sample_us = ctx->monitor.sample_us;
    out->sampled = ctx->monitor.sampled;
    out->sample_failed = ctx->diag_sample_failed;
    out->lines = ctx->monitor.lines;
    out->drive = ctx->monitor.drive;
    out->dio = ctx->monitor.dio;
    out->dio_valid = GPIB_CFG_DIAG_LEVEL >= 5 && out->sampled &&
        !out->sample_failed && (out->lines & 1u);
    out->fault = (uint8_t)ctx->fault_code;
    out->phase = ctx->line.seq;
    out->wait = (uint8_t)gpib_monitor_wait(ctx);
    states(ctx, out->fsm);
    if (queued_slot >= 0) {
        /* Another action may own the bus. Never attribute its bytes to this slot. */
        out->slot = (uint16_t)queued_slot;
        out->wait = GPIB_WAIT_DISPATCH;
        out->committed = ctx->txn[queued_slot].stream_bytes;
    } else if (gpib_action_busy(ctx)) {
        const struct gpib_action *a = &ctx->action;
        out->has_action = true;
        out->slot = a->txn_slot;
        out->action = a->generation;
        out->action_state = a->state;
        out->block = a->block_slot;
        out->block_generation = a->block_generation;
        out->length = a->len;
        out->committed = a->committed;
        out->reason = a->stop_cause;
        out->uncertain = a->last_byte_uncertain || gpib_lineexec_byte_pending(ctx);
        out->quiet_us = out->time_us - ctx->monitor.progress_us;
#if GPIB_CFG_DIAG_LEVEL >= 2
        out->stalled = ctx->monitor.stalled;
#endif
    } else {
        return;
    }
    out->has_txn = true;
    out->generation = ctx->txn[out->slot].generation;
    out->kind = (uint8_t)ctx->txn[out->slot].kind;
    out->address = ctx->txn[out->slot].address;
}

void gpib_monitor_capture(struct gpib_context *ctx, gpib_term_reason_t reason,
    gpib_fault_code_t fault, int queued_slot) {
    if (ctx->monitor.first.snapshot_id) return;
    if (reason != GPIB_TERM_TIMEOUT && reason != GPIB_TERM_NO_ACCEPTOR &&
        reason != GPIB_TERM_IFC && reason != GPIB_TERM_PHASE_INTERRUPTED &&
        reason != GPIB_TERM_FAULT) return;
    report(ctx, &ctx->monitor.first, queued_slot);
    ctx->monitor.first.reason = (uint8_t)reason;
    ctx->monitor.first.fault = (uint8_t)fault;
    if (++ctx->monitor.serial == 0) ++ctx->monitor.serial;
    ctx->monitor.first.snapshot_id = ctx->monitor.serial;
}
#endif

#if GPIB_CFG_DIAG_LEVEL >= 3
void gpib_monitor_edge(struct gpib_context *ctx, unsigned id, uint8_t state, unsigned cause) {
    uint64_t now = clock_us(ctx);
    uint64_t dt = now - ctx->monitor.since[id];
    uint8_t old = ctx->monitor.current[id];
    ctx->monitor.previous[id] = old;
    ctx->monitor.current[id] = state;
    ctx->monitor.why[id] = (uint8_t)cause;
    ctx->monitor.since[id] = now;
    gpib_trace_write_at(ctx, GPIB_TRC_EDGE, (uint16_t)(id | ((unsigned)old << 8)),
        (uint16_t)(state | (cause << 8)), dt > UINT32_MAX ? UINT32_MAX : (uint32_t)dt, now);
}

unsigned gpib_monitor_sh(const struct gpib_context *ctx) {
    switch (ctx->line.sh.state) {
    case GPIB_SH_SGNS: return ctx->monitor.current[GPIB_FSM_SH] == GPIB_SH_SIDS
        ? GPIB_WHY_SOURCE_ACTIVE : GPIB_WHY_NBA_CLEAR;
    case GPIB_SH_SDYS: return GPIB_WHY_NEW_BYTE;
    case GPIB_SH_STRS: return GPIB_WHY_T1_RFD;
    case GPIB_SH_SWNS: return ctx->monitor.current[GPIB_FSM_SH] == GPIB_SH_STRS
        ? GPIB_WHY_DAC : GPIB_WHY_SOURCE_ACTIVE;
    default: return GPIB_WHY_ROLE_LOST;
    }
}

unsigned gpib_monitor_ah(const struct gpib_context *ctx, bool atn) {
    switch (ctx->line.ah.state) {
    case GPIB_AH_ANRS:
        if (ctx->monitor.current[GPIB_FSM_AH] == GPIB_AH_AWNS) return GPIB_WHY_DAV_RELEASE;
        return ctx->monitor.current[GPIB_FSM_AH] == GPIB_AH_AIDS ?
            GPIB_WHY_ADDRESSED : GPIB_WHY_NOT_READY;
    case GPIB_AH_ACRS: return GPIB_WHY_READY;
    case GPIB_AH_ACDS: return GPIB_WHY_DAV_ASSERT;
    case GPIB_AH_AWNS: return atn ? GPIB_WHY_T3 : GPIB_WHY_DATA_ACCEPTED;
    default: return GPIB_WHY_UNADDRESSED;
    }
}

unsigned gpib_monitor_c(const struct gpib_context *ctx, const gpib_c_in_t *in) {
    uint8_t prev = ctx->monitor.current[GPIB_FSM_C];
    switch (ctx->line.ctrl.main) {
    case GPIB_C_CADS: return ctx->line.ctrl.ifc == GPIB_C_SIAS ? GPIB_WHY_IFC : GPIB_WHY_TCT_RECEIVED;
    case GPIB_C_CACS: return prev == GPIB_C_CADS ? GPIB_WHY_ATN_OFF : GPIB_WHY_T9;
    case GPIB_C_CTRS: return GPIB_WHY_TCT_SENT;
    case GPIB_C_CSBS: return prev == GPIB_C_CSHS ? GPIB_WHY_TCS_END : GPIB_WHY_GTS;
    case GPIB_C_CSHS: return GPIB_WHY_TCS;
    case GPIB_C_CSWS: return prev == GPIB_C_CSHS ? GPIB_WHY_T10 : GPIB_WHY_TCA;
    case GPIB_C_CAWS: return prev != GPIB_C_CSWS ? GPIB_WHY_RPP_END :
        (in->tads ? GPIB_WHY_TADS : GPIB_WHY_T7);
    case GPIB_C_CPWS: return GPIB_WHY_RPP;
    case GPIB_C_CPPS: return GPIB_WHY_T6;
    default: return in->ifc ? GPIB_WHY_IFC : GPIB_WHY_TCT_END;
    }
}
#endif

static gpib_status_t valid(gpib_context_t *ctx) {
    if (!ctx) return GPIB_INVALID_ARGUMENT;
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) return GPIB_INVALID_HANDLE;
    return GPIB_CFG_DIAG_LEVEL == 0 ? GPIB_UNSUPPORTED : GPIB_OK;
}

gpib_status_t gpib_diag_live(gpib_context_t *ctx, gpib_diag_report_t *out) {
    if (!out) return GPIB_INVALID_ARGUMENT;
    gpib_status_t rc = valid(ctx);
#if GPIB_CFG_DIAG_LEVEL > 0
    if (rc == GPIB_OK) report(ctx, out, -1);
#endif
    return rc;
}

gpib_status_t gpib_diag_snapshot(gpib_context_t *ctx, gpib_diag_report_t *out) {
    if (!out) return GPIB_INVALID_ARGUMENT;
    gpib_status_t rc = valid(ctx);
#if GPIB_CFG_DIAG_LEVEL > 0
    if (rc == GPIB_OK) {
        if (!ctx->monitor.first.snapshot_id) return GPIB_NO_RESULT;
        *out = ctx->monitor.first;
    }
#endif
    return rc;
}

gpib_status_t gpib_diag_clear_snapshot(gpib_context_t *ctx) {
    gpib_status_t rc = valid(ctx);
#if GPIB_CFG_DIAG_LEVEL > 0
    if (rc == GPIB_OK) memset(&ctx->monitor.first, 0, sizeof(ctx->monitor.first));
#endif
    return rc;
}

gpib_status_t gpib_diag_set_stall_us(gpib_context_t *ctx, uint64_t threshold) {
    if (!ctx) return GPIB_INVALID_ARGUMENT;
#if GPIB_CFG_DIAG_LEVEL >= 2
    gpib_status_t rc = valid(ctx);
    if (rc != GPIB_OK) return rc;
    ctx->monitor.threshold = threshold;
    gpib_monitor_start(ctx);
    return GPIB_OK;
#else
    (void)threshold;
    return GPIB_UNSUPPORTED;
#endif
}

gpib_status_t gpib_diag_state(gpib_context_t *ctx, gpib_diag_machine_t machine,
    gpib_diag_state_t *out) {
    if (!ctx || !out || (unsigned)machine >= GPIB_FSM_COUNT) return GPIB_INVALID_ARGUMENT;
#if GPIB_CFG_DIAG_LEVEL >= 3
    gpib_status_t rc = valid(ctx);
    if (rc != GPIB_OK) return rc;
    out->entered_us = ctx->monitor.since[machine];
    out->elapsed_us = clock_us(ctx) - out->entered_us;
    out->previous = ctx->monitor.previous[machine];
    out->state = ctx->monitor.current[machine];
    out->cause = ctx->monitor.why[machine];
    return GPIB_OK;
#else
    return GPIB_UNSUPPORTED;
#endif
}
