/* Owner-side resource diagnostics. No allocation, I/O, release or bus sampling.
 * Hooks are constant time. Only owner ticks and explicit queries scan pools. */
#include <string.h>
#include "gpib_internal.h"

/* Keep loss accounting independent of the compiled logging level.
 * Report only the first loss and each doubling during sustained overload. */
void gpib_event_drop(gpib_context_t *ctx, bool df) {
    uint64_t *total = df ? &ctx->df_evt_dropped : &ctx->dev_evt_dropped;
    if (*total == UINT64_MAX) return;
    ++*total;
#if GPIB_CFG_DIAG_LEVEL > 0
    uint64_t n = *total;
    if (!(n & (n - 1u)))
        GPIB_TRACE(ctx, GPIB_TRC_EVENT_DROP, df, 0, n > UINT32_MAX ? UINT32_MAX : n);
#endif
}

#if GPIB_CFG_DIAG_LEVEL >= 2
static uint64_t stamp(gpib_context_t *ctx) {
    return ctx->port->now_us(ctx->port->user);
}

static void count(uint32_t *v) {
    if (*v != UINT32_MAX) ++*v;
}

static void acquire(uint16_t *n, uint16_t *peak) {
    if (++*n > *peak) *peak = *n;
}

static bool due(uint64_t age, uint64_t limit) {
    return limit && age >= limit;
}

static bool external(const gpib_block_record_t *b) {
    return b->data && b->data != &b->internal_payload;
}

static void block_event(gpib_context_t *ctx, int i, uint16_t event, uint64_t now) {
    const gpib_block_record_t *b = &ctx->block[i];
    unsigned dir = !external(b) ? 0u : b->is_rx ? 0x8000u : 0x4000u;
    /* 0x3fff signals that the parent slot must be looked up through the API. */
    unsigned parent = b->txn_slot < 0x3fffu ? b->txn_slot : 0x3fffu;
    gpib_trace_write_at(ctx, event, (uint16_t)i, (uint16_t)(dir | parent), b->generation, now);
}

static struct gpib_diag_range range(const void *p, size_t n) {
    return (struct gpib_diag_range){ (uintptr_t)p, p ? n : 0 };
}

/* Keep descriptor loans separate from zero-copy block loans. Never read an
 * inactive union member, including after an early transaction ACK. */
static void descriptors(gpib_context_t *ctx, uint16_t slot) {
    const gpib_txn_record_t *t = &ctx->txn[slot];
    struct gpib_diag_range *r = ctx->resources.refs[slot];
    switch (t->kind) {
    case GPIB_REQ_WRITE_MANY: case GPIB_REQ_SEND_SETUP: case GPIB_REQ_RECEIVE_SETUP:
    case GPIB_REQ_DEVICE_CLEAR: case GPIB_REQ_ENABLE_LOCAL: case GPIB_REQ_ENABLE_REMOTE:
    case GPIB_REQ_SET_RWLS: case GPIB_REQ_SEND_LLO: case GPIB_REQ_TRIGGER:
    case GPIB_REQ_SEND: case GPIB_REQ_SEND_DATA_BYTES:
        r[0] = range(t->multi.listeners, t->multi.count * sizeof(gpib_address_t));
        break;
    case GPIB_REQ_ALLSPOLL: case GPIB_REQ_FINDRQS:
        r[0] = t->poll.extended ? range(t->poll.extended, t->poll.count * sizeof(gpib_address_t))
                                : range(t->poll.addrs, t->poll.count);
        if (t->poll.results != ctx->requestctl_results)
            r[1] = range(t->poll.results, t->poll.count);
        r[2] = range(t->poll.find_out, sizeof(size_t));
        break;
    case GPIB_REQ_RESET:
        r[0] = t->reset.extended ? range(t->reset.extended, t->reset.count * sizeof(gpib_address_t))
                                 : range(t->reset.addrs, t->reset.count);
        break;
    case GPIB_REQ_FINDLSTN: case GPIB_REQ_FINDLSTN_EXT:
        r[0] = range(t->probe.addrs, t->probe.count);
        r[1] = range(t->probe.results, t->probe.count *
            (t->kind == GPIB_REQ_FINDLSTN_EXT ? sizeof(uint32_t) : sizeof(bool)));
        break;
    default: break;
    }
}

void gpib_res_hold(gpib_context_t *ctx, int i, bool first) {
    gpib_diag_counts_t *c = &ctx->resources.counts;
    const gpib_block_record_t *b = &ctx->block[i];
    uint16_t t = b->txn_slot;
    uint64_t now = stamp(ctx);
    if (first) {
        acquire(&c->txns, &c->peak_txns);
        ctx->resources.txn_since[t] = now;
        descriptors(ctx, t);
    }
    acquire(&c->blocks, &c->peak_blocks);
    acquire(&c->queued, &c->peak_queued);
    ctx->resources.block_since[i] = now;
    ctx->resources.capacity[i] = b->queued.len;
    ctx->resources.request[i] = (uint8_t)ctx->txn[t].kind;
    block_event(ctx, i, GPIB_TRC_BLOCK_HOLD, now);
}

void gpib_res_full(gpib_context_t *ctx, bool txn, bool block) {
    gpib_diag_counts_t *c = &ctx->resources.counts;
    if (txn) count(&c->txn_full);
    if (block) count(&c->block_full);
    GPIB_TRACE(ctx, GPIB_TRC_POOL_FULL, txn, block, c->queued);
}

void gpib_res_events(gpib_context_t *ctx) {
    gpib_diag_counts_t *c = &ctx->resources.counts;
    if (ctx->dev_evt_count > c->peak_device) c->peak_device = ctx->dev_evt_count;
    if (ctx->df_evt_count > c->peak_df) c->peak_df = ctx->df_evt_count;
}

void gpib_res_batch(gpib_context_t *ctx) {
    count(&ctx->resources.counts.full_batches);
}

static void queue_check(gpib_context_t *ctx, int i, uint64_t now) {
    if (ctx->resources.block_warn[i] ||
        !due(now - ctx->resources.block_since[i], GPIB_CFG_QUEUE_WARN_US)) return;
    ctx->resources.block_warn[i] = true;
    count(&ctx->resources.counts.queue_waits);
    block_event(ctx, i, GPIB_TRC_QUEUE_WAIT, now);
}

static void dequeue(gpib_context_t *ctx, int i, uint64_t now) {
    queue_check(ctx, i, now);
    ctx->resources.block_warn[i] = false;
    ctx->resources.block_since[i] = now;
    --ctx->resources.counts.queued;
}

void gpib_res_publish(gpib_context_t *ctx) {
    uint64_t now = ctx->monitor.progress_us;
    dequeue(ctx, ctx->action.block_slot, now);
    ctx->resources.mailbox_since = now;
    ctx->resources.mailbox = GPIB_ACTION_PUBLISHED;
}

void gpib_res_ready(gpib_context_t *ctx, int i, bool queued) {
    gpib_diag_counts_t *c = &ctx->resources.counts;
    uint64_t now = stamp(ctx);
    if (queued) dequeue(ctx, i, now);
    acquire(&c->block_ack, &c->peak_block_ack);
    ctx->resources.block_since[i] = now;
    block_event(ctx, i, GPIB_TRC_BLOCK_READY, now);
}

void gpib_res_txn_ready(gpib_context_t *ctx, uint16_t slot) {
    gpib_diag_counts_t *c = &ctx->resources.counts;
    acquire(&c->txn_ack, &c->peak_txn_ack);
    ctx->resources.txn_since[slot] = stamp(ctx);
}

static bool ack_check(gpib_context_t *ctx, bool txn, uint16_t i, uint64_t now) {
    bool *warn = txn ? &ctx->resources.txn_warn[i] : &ctx->resources.block_warn[i];
    uint64_t since = txn ? ctx->resources.txn_since[i] : ctx->resources.block_since[i];
    if (!*warn && due(now - since, GPIB_CFG_ACK_WARN_US)) {
        *warn = true;
        count(&ctx->resources.counts.overdue_ack);
        gpib_trace_write_at(ctx, GPIB_TRC_ACK_WAIT, i, txn ? GPIB_HANDLE_TXN : GPIB_HANDLE_BLOCK,
            txn ? ctx->txn[i].generation : ctx->block[i].generation, now);
    }
    return *warn;
}

gpib_status_t gpib_res_reject(gpib_context_t *ctx, gpib_handle_t h, gpib_status_t status) {
    gpib_diag_counts_t *c = &ctx->resources.counts;
    count(status == GPIB_NO_RESULT ? &c->early_ack : &c->invalid_ack);
    GPIB_TRACE(ctx, GPIB_TRC_ACK_REJECT, h.slot, h.kind | ((unsigned)status << 8), h.generation);
    return status;
}

void gpib_res_release(gpib_context_t *ctx, gpib_handle_t h) {
    gpib_diag_counts_t *c = &ctx->resources.counts;
    bool txn = h.kind == GPIB_HANDLE_TXN;
    uint16_t i = h.slot;
    uint64_t now = stamp(ctx);
    if (ack_check(ctx, txn, i, now)) {
        count(&c->late_ack);
        gpib_trace_write_at(ctx, GPIB_TRC_ACK_LATE, i, h.kind, h.generation, now);
    }
    if (txn) {
        --c->txn_ack;
        --c->txns;
        ctx->resources.txn_warn[i] = false;
        memset(ctx->resources.refs[i], 0, sizeof(ctx->resources.refs[i]));
    } else {
        --c->block_ack;
        --c->blocks;
        ctx->resources.block_warn[i] = false;
        ctx->resources.capacity[i] = 0;
    }
}

/* PUBLISHED -> accepted, QUIESCED -> accounted, and port quiescence
 * are independent waits. ACTIVE progress belongs to the R26 monitor. */
static void check_wait(gpib_context_t *ctx, bool detach, uint64_t now, bool leaving) {
    uint8_t state = ctx->resources.mailbox;
    if (detach ? !ctx->resources.detach_pending :
        (state != GPIB_ACTION_PUBLISHED && state != GPIB_ACTION_QUIESCED &&
         state != GPIB_ACTION_STOP_REQUESTED)) return;
    bool *warn = detach ? &ctx->resources.detach_warn : &ctx->resources.mailbox_warn;
    uint64_t age = now - (detach ? ctx->resources.detach_since : ctx->resources.mailbox_since);
    uint32_t us = age > UINT32_MAX ? UINT32_MAX : (uint32_t)age;
    if (!*warn && due(age, GPIB_CFG_MAILBOX_WARN_US)) {
        *warn = true;
        count(detach ? &ctx->resources.counts.detach_waits : &ctx->resources.counts.mailbox_waits);
        gpib_trace_write_at(ctx, detach ? GPIB_TRC_DETACH_WAIT : GPIB_TRC_MBX_WAIT,
            ctx->action.generation, state, us, now);
    }
    if (*warn && leaving) {
        *warn = false;
        gpib_trace_write_at(ctx, detach ? GPIB_TRC_DETACH_RESUME : GPIB_TRC_MBX_RESUME,
            ctx->action.generation, state, us, now);
    }
}

void gpib_res_mailbox(gpib_context_t *ctx) {
    uint64_t now = stamp(ctx);
    check_wait(ctx, false, now, true);
    ctx->resources.mailbox_since = now;
    ctx->resources.mailbox = ctx->action.state;
    if (ctx->action.state == GPIB_ACTION_QUIESCED && ctx->block[ctx->action.block_slot].quarantined)
        ctx->resources.block_since[ctx->action.block_slot] = now;
}

void gpib_res_detach(gpib_context_t *ctx, bool waiting) {
    if (waiting == ctx->resources.detach_pending) return;
    uint64_t now = stamp(ctx);
    check_wait(ctx, true, now, true);
    ctx->resources.detach_since = now;
    ctx->resources.detach_pending = waiting;
}

void gpib_res_tick(gpib_context_t *ctx, uint64_t now) {
    const gpib_diag_counts_t *c = &ctx->resources.counts;
    if (c->txn_ack)
        for (int i = 0; i < GPIB_CFG_MAX_OPERATIONS; ++i)
            if (ctx->txn[i].state == TXN_RESULT_READY) ack_check(ctx, true, (uint16_t)i, now);
    if (c->queued || c->block_ack) {
        for (int i = 0; i < GPIB_CFG_MAX_BLOCKS; ++i) {
            if (ctx->block[i].state == BLOCK_CORE_QUEUED) queue_check(ctx, i, now);
            if (ctx->block[i].state == BLOCK_RESULT_READY) ack_check(ctx, false, (uint16_t)i, now);
        }
    }
    check_wait(ctx, false, now, false);
    check_wait(ctx, true, now, false);
}

gpib_status_t gpib_diag_check(gpib_context_t *ctx) {
    if (!ctx) return GPIB_INVALID_ARGUMENT;
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) return GPIB_INVALID_HANDLE;
    if (ctx->action.state == GPIB_ACTION_ACTIVE) gpib_monitor_tick(ctx);
    if (ctx->resources.counts.blocks || ctx->resources.counts.txn_ack ||
        ctx->resources.detach_pending) gpib_res_tick(ctx, stamp(ctx));
    return GPIB_OK;
}

static bool waiting_rx(const gpib_txn_record_t *t) {
    return t->state == TXN_OPEN && t->kind == GPIB_REQ_READ &&
        t->blocks_terminal == t->block_count;
}

static void oldest(uint64_t *max_age, uint64_t age) {
    if (*max_age < age) *max_age = age;
}

gpib_status_t gpib_diag_resources(gpib_context_t *ctx, gpib_diag_resources_t *out) {
    if (!ctx || !out) return GPIB_INVALID_ARGUMENT;
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) return GPIB_INVALID_HANDLE;
    memset(out, 0, sizeof(*out));
    uint64_t now = stamp(ctx);
    out->now_us = now;
    out->epoch = ctx->epoch;
    out->counts = ctx->resources.counts;
    out->device_depth = ctx->dev_evt_count;
    out->df_depth = ctx->df_evt_count;
    out->trace_depth = ctx->trace_count;
    out->device_drops = ctx->dev_evt_dropped;
    out->df_drops = ctx->df_evt_dropped;
    out->trace_drops = ctx->trace_dropped;
    out->action = ctx->action.generation;
    out->action_state = ctx->action.state;
    out->wait = (uint8_t)gpib_monitor_wait(ctx);
    out->mailbox_stalled = ctx->resources.mailbox_warn;
    out->executor_stalled = ctx->monitor.stalled;
    if (ctx->action.state != GPIB_ACTION_EMPTY && ctx->action.state != GPIB_ACTION_RESULT_ACCOUNTED)
        out->mailbox_us = now - ctx->resources.mailbox_since;
    if (gpib_action_busy(ctx)) out->quiet_us = now - ctx->monitor.progress_us;
    out->detach_pending = ctx->resources.detach_pending;
    out->detach_stalled = ctx->resources.detach_warn;
    if (out->detach_pending) out->detach_us = now - ctx->resources.detach_since;
    for (int i = 0; i < GPIB_CFG_MAX_OPERATIONS; ++i) {
        if (waiting_rx(&ctx->txn[i])) ++out->waiting_rx;
        if (ctx->txn[i].retired) ++out->retired_txns;
        if (ctx->txn[i].state != TXN_RESULT_READY) continue;
        oldest(&out->oldest_ack_us, now - ctx->resources.txn_since[i]);
        if (ctx->resources.txn_warn[i]) ++out->overdue_txns;
    }
    for (int i = 0; i < GPIB_CFG_MAX_BLOCKS; ++i) {
        const gpib_block_record_t *b = &ctx->block[i];
        if (b->retired) ++out->retired_blocks;
        if (b->state == BLOCK_APP_OWNED) continue;
        if (b->quarantined) ++out->quarantined;
        if (external(b)) {
            if (b->is_rx) ++out->borrowed_rx;
            else ++out->borrowed_tx;
        }
        uint64_t age = now - ctx->resources.block_since[i];
        if (b->state == BLOCK_CORE_QUEUED) oldest(&out->oldest_queue_us, age);
        if (b->state == BLOCK_RESULT_READY) {
            oldest(&out->oldest_ack_us, age);
            if (ctx->resources.block_warn[i]) ++out->overdue_blocks;
        }
    }
    return GPIB_OK;
}

gpib_status_t gpib_diag_slot(gpib_context_t *ctx, gpib_handle_kind_t kind,
    uint16_t i, gpib_diag_slot_t *out) {
    if (!ctx || !out) return GPIB_INVALID_ARGUMENT;
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) return GPIB_INVALID_HANDLE;
    memset(out, 0, sizeof(*out));
    if (kind == GPIB_HANDLE_TXN && i < GPIB_CFG_MAX_OPERATIONS) {
        const gpib_txn_record_t *t = &ctx->txn[i];
        if (t->state == TXN_UNRESERVED || t->state == TXN_RECORD_RELEASED) return GPIB_NO_RESULT;
        out->handle = gpib_make_handle(ctx, GPIB_HANDLE_TXN, i, t->generation);
        out->age_us = stamp(ctx) - ctx->resources.txn_since[i];
        out->state = (uint8_t)t->state;
        out->request = (uint8_t)t->kind;
        out->warned = ctx->resources.txn_warn[i];
        out->block_count = t->block_count;
        out->terminal = t->blocks_terminal;
        out->waiting_rx = waiting_rx(t);
        out->ready = t->state == TXN_RESULT_READY;
        out->confirmed = out->ready ? t->result.bytes_confirmed : t->stream_bytes;
        if (out->ready) out->reason = (uint8_t)t->result.reason;
    } else if (kind == GPIB_HANDLE_BLOCK && i < GPIB_CFG_MAX_BLOCKS) {
        const gpib_block_record_t *b = &ctx->block[i];
        if (b->state == BLOCK_APP_OWNED) return GPIB_NO_RESULT;
        out->handle = gpib_make_handle(ctx, GPIB_HANDLE_BLOCK, i, b->generation);
        out->parent = gpib_make_handle(ctx, GPIB_HANDLE_TXN, b->txn_slot, b->txn_generation);
        out->age_us = stamp(ctx) - ctx->resources.block_since[i];
        out->state = b->state;
        out->request = ctx->resources.request[i];
        out->warned = ctx->resources.block_warn[i];
        out->capacity = ctx->resources.capacity[i];
        out->quarantined = b->quarantined;
        out->rx = b->is_rx;
        out->external = external(b);
        out->ready = b->state == BLOCK_RESULT_READY;
        if (out->ready) {
            out->confirmed = b->result.bytes_confirmed;
            out->reason = b->result.reason;
        } else if (b->state == BLOCK_EXECUTOR_IN_USE) {
            out->confirmed = ctx->action.committed;
        }
    } else return GPIB_INVALID_ARGUMENT;
    return GPIB_OK;
}

/* Subtract only smaller addresses from larger ones. No end pointer addition
 * and no relational comparisons between pointers to unrelated objects. */
static bool overlaps(uintptr_t start, size_t len, struct gpib_diag_range r) {
    return r.length && (start < r.address ? r.address - start < len : start - r.address < r.length);
}

gpib_status_t gpib_diag_buffer(gpib_context_t *ctx, const void *data, size_t len,
    gpib_diag_buffer_t *out) {
    uintptr_t start = (uintptr_t)data;
    if (!ctx || !out || !data || !len || len - 1u > UINTPTR_MAX - start) return GPIB_INVALID_ARGUMENT;
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) return GPIB_INVALID_HANDLE;
    memset(out, 0, sizeof(*out));
    for (int i = 0; i < GPIB_CFG_MAX_BLOCKS; ++i) {
        const gpib_block_record_t *b = &ctx->block[i];
        if (b->state == BLOCK_APP_OWNED || !external(b) ||
            !overlaps(start, len, range(b->data, ctx->resources.capacity[i]))) continue;
        if (!out->first.kind)
            out->first = gpib_make_handle(ctx, GPIB_HANDLE_BLOCK, (uint16_t)i, b->generation);
        if (b->is_rx) ++out->rx;
        else ++out->tx;
    }
    for (int i = 0; i < GPIB_CFG_MAX_OPERATIONS; ++i) {
        for (int j = 0; j < 3; ++j) {
            if (!overlaps(start, len, ctx->resources.refs[i][j])) continue;
            if (!out->first.kind)
                out->first = gpib_make_handle(ctx, GPIB_HANDLE_TXN, (uint16_t)i, ctx->txn[i].generation);
            ++out->descriptors;
        }
    }
    return GPIB_OK;
}
#else
gpib_status_t gpib_diag_check(gpib_context_t *ctx) {
    return ctx ? GPIB_UNSUPPORTED : GPIB_INVALID_ARGUMENT;
}
gpib_status_t gpib_diag_resources(gpib_context_t *ctx, gpib_diag_resources_t *out) {
    return out ? gpib_diag_check(ctx) : GPIB_INVALID_ARGUMENT;
}
gpib_status_t gpib_diag_slot(gpib_context_t *ctx, gpib_handle_kind_t kind,
    uint16_t i, gpib_diag_slot_t *out) {
    (void)kind;
    (void)i;
    return out ? gpib_diag_check(ctx) : GPIB_INVALID_ARGUMENT;
}
gpib_status_t gpib_diag_buffer(gpib_context_t *ctx, const void *data, size_t len,
    gpib_diag_buffer_t *out) {
    return data && len && out ? gpib_diag_check(ctx) : GPIB_INVALID_ARGUMENT;
}
#endif
