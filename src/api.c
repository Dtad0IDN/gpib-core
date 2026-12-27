/* One serialized owner, one bus operation at a time. No transport callbacks. */
#include "gpib/gpib_api.h"
#if GPIB_API_ENABLED
#include <string.h>
#include "gpib_internal.h"

typedef gpib_api_slot_t slot_t;
typedef gpib_api_session_slot_t session_t;
typedef gpib_api_client_slot_t client_t;
#define EACH(i, array) for (size_t i = 0; i < sizeof(array) / sizeof((array)[0]); ++i)
#define TRACE(a, k, x, y, id) GPIB_TRACE((a)->ctx, GPIB_TRC_API_##k, x, y, id)
#define RECORD(a, k, r) TRACE(a, k, (r)->info.address.primary, (r)->info.operation, (r)->info.request)

/* Cumulative diagnostics stay at their maximum until reinitialization. */
static void count_event(uint32_t *value) {
    if (*value != UINT32_MAX) ++*value;
}

static bool live(const gpib_api_t *a) {
    return a && a->ctx && a->epoch && a->ctx->epoch == a->epoch &&
           a->ctx->line.protocol_busy;
}

static uint64_t clock_us(const gpib_api_t *a) {
    return a->ctx->port->now_us(a->ctx->port->user);
}

static client_t *client(gpib_api_t *a, gpib_client_t id) {
    if (live(a) && id) {
        EACH(i, a->clients) if (a->clients[i].id == id) return &a->clients[i];
    }
    return NULL;
}

static session_t *session(gpib_api_t *a, gpib_session_t id) {
    if (live(a) && id) {
        EACH(i, a->sessions) if (a->sessions[i].id == id) return &a->sessions[i];
    }
    return NULL;
}

static slot_t *lookup(gpib_api_t *a, gpib_session_t s, gpib_request_id_t id) {
    if (live(a) && id && s) {
        EACH(i, a->requests) {
            slot_t *r = &a->requests[i];
            if (r->info.request == id && r->info.session == s && !r->orphan)
                return r;
        }
    }
    return NULL;
}

gpib_status_t gpib_api_init_checked(gpib_api_t *a, gpib_context_t *ctx, size_t bytes,
                                    uint64_t config) {
    if (bytes != sizeof(*a) || config != gpib_api_config()) return GPIB_INVALID_ARGUMENT;
    gpib_status_info_t st;
    if (!a || !ctx) return GPIB_INVALID_ARGUMENT;
    if (a->ctx || ctx->lifecycle != GPIB_LC_RUNNING) return GPIB_INVALID_STATE;
    if (!gpib_line_mode(ctx)) return GPIB_UNSUPPORTED;
    if (ctx->line.protocol_busy || gpib_action_busy(ctx) ||
        gpib_query_status(ctx, &st) != GPIB_OK || st.open_transactions ||
        st.accepted_blocks || st.unacked_results) return GPIB_BUSY_RESOURCES;
    memset(a, 0, sizeof(*a));
    a->ctx = ctx;
    a->epoch = ctx->epoch;
    ctx->line.protocol_busy = true;
    return GPIB_OK;
}

gpib_status_t gpib_api_deinit(gpib_api_t *a) {
    if (!live(a)) return GPIB_INVALID_HANDLE;
    if (a->running || a->report.clients) return GPIB_BUSY_RESOURCES;
    a->ctx->line.protocol_busy = false;
    a->ctx = NULL;
    return GPIB_OK;
}

static gpib_status_t reject(gpib_api_t *a, gpib_status_t st, uint64_t tag) {
    (void)tag;
    count_event(&a->report.rejected);
    TRACE(a, REJECT, st, 0, tag);
    return st;
}

gpib_status_t gpib_api_connect(gpib_api_t *a, gpib_client_t *out) {
    if (!live(a)) return GPIB_INVALID_HANDLE;
    if (!out) return GPIB_INVALID_ARGUMENT;
    if (a->ctx->lifecycle != GPIB_LC_RUNNING) return GPIB_INVALID_STATE;
    EACH(i, a->clients) {
        client_t *c = &a->clients[i];
        if (c->id) continue;
        memset(c, 0, sizeof(*c));
        gpib_status_t st = gpib_epoch_next(&c->id);
        if (st != GPIB_OK) return st;
        ++a->report.clients;
        *out = c->id;
        TRACE(a, CONNECT, i, 0, c->id);
        return GPIB_OK;
    }
    return reject(a, GPIB_BUSY_RESOURCES, 0);
}

gpib_status_t gpib_api_open(gpib_api_t *a, gpib_client_t id, gpib_address_t addr,
                            gpib_session_t *out) {
    if (!client(a, id)) return GPIB_INVALID_HANDLE;
    if (!out || !gpib_address_supported(&addr) ||
        addr.primary == a->ctx->own_address.primary) return GPIB_INVALID_ARGUMENT;
    if (a->ctx->lifecycle != GPIB_LC_RUNNING) return GPIB_INVALID_STATE;
    EACH(i, a->sessions) {
        session_t *s = &a->sessions[i];
        if (s->id) continue;
        gpib_status_t st = gpib_epoch_next(&s->id);
        if (st != GPIB_OK) return st;
        s->client = id;
        s->address = addr;
        s->options = (gpib_api_options_t){ .timeout_ms = 1000,
            .limit = GPIB_CFG_API_DATA_BYTES, .send = GPIB_SEND_END,
            .stop = GPIB_STOP_EOI, .dab = 10 };
        ++a->report.sessions;
        *out = s->id;
        TRACE(a, CLIENT, id, id >> 16, s->id);
        TRACE(a, OPEN, addr.primary, i, s->id);
        return GPIB_OK;
    }
    return reject(a, GPIB_BUSY_RESOURCES, id);
}

bool gpib_api_owns(gpib_api_t *a, gpib_client_t owner, gpib_session_t id) {
    session_t *s = session(a, id);
    return s && s->client == owner;
}

static void drop_session(gpib_api_t *a, session_t *s) {
    TRACE(a, CLOSE, s->address.primary, 0, s->id);
    if (s->locked) --a->report.locks;
    --a->report.sessions;
    *s = (session_t){0};
}

gpib_status_t gpib_api_close(gpib_api_t *a, gpib_session_t id) {
    session_t *s = session(a, id);
    if (!s) return GPIB_INVALID_HANDLE;
    EACH(i, a->requests)
        if (a->requests[i].info.session == id) return GPIB_BUSY_RESOURCES;
    drop_session(a, s);
    return GPIB_OK;
}

static uint32_t bit(uint8_t pad) { return UINT32_C(1) << pad; }

static gpib_status_t conflict(gpib_api_t *a, gpib_session_t id) {
    count_event(&a->report.lock_conflicts);
    return reject(a, GPIB_BUSY_RESOURCES, id);
}

/* Conservative primary-address lock, including all secondary addresses.
 * A new lock must never overtake a previously admitted request. */
gpib_status_t gpib_api_lock(gpib_api_t *a, gpib_session_t id) {
    session_t *s = session(a, id);
    if (!s) return GPIB_INVALID_HANDLE;
    if (s->locked) return GPIB_OK;
    uint8_t pad = s->address.primary;
    EACH(i, a->sessions)
        if (a->sessions[i].locked && a->sessions[i].address.primary == pad)
            return conflict(a, id);
    EACH(i, a->requests) {
        slot_t *r = &a->requests[i];
        if (r->info.state == GPIB_API_FREE || r->info.state == GPIB_API_READY ||
            r->info.session == id) continue;
        if (r->scan & bit(pad)) return conflict(a, id);
    }
    s->locked = true;
    ++a->report.locks;
    TRACE(a, LOCK, pad, 1, id);
    return GPIB_OK;
}

gpib_status_t gpib_api_unlock(gpib_api_t *a, gpib_session_t id) {
    session_t *s = session(a, id);
    if (!s) return GPIB_INVALID_HANDLE;
    if (!s->locked) return GPIB_INVALID_STATE;
    s->locked = false;
    --a->report.locks;
    TRACE(a, LOCK, s->address.primary, 0, id);
    return GPIB_OK;
}

gpib_status_t gpib_api_set_attribute(gpib_api_t *a, gpib_session_t id,
                                     gpib_api_attr_t key, uint32_t value) {
    session_t *s = session(a, id);
    if (!s) return GPIB_INVALID_HANDLE;
    switch (key) {
    case GPIB_ATTR_TIMEOUT_MS: s->options.timeout_ms = value; break;
    case GPIB_ATTR_SEND_TERM:
        if (value > GPIB_SEND_NULL) return GPIB_INVALID_ARGUMENT;
        s->options.send = (uint8_t)value; break;
    case GPIB_ATTR_STOP_COND:
        if (value > GPIB_STOP_DAB) return GPIB_INVALID_ARGUMENT;
        s->options.stop = (uint8_t)value; break;
    case GPIB_ATTR_STOP_DAB:
        if (value > 255) return GPIB_INVALID_ARGUMENT;
        s->options.dab = (uint8_t)value; break;
    case GPIB_ATTR_READ_LIMIT:
        if (!value || value > GPIB_CFG_API_DATA_BYTES) return GPIB_INVALID_ARGUMENT;
        s->options.limit = (uint16_t)value; break;
    default: return GPIB_INVALID_ARGUMENT;
    }
    return GPIB_OK;
}

gpib_status_t gpib_api_get_attribute(gpib_api_t *a, gpib_session_t id,
                                     gpib_api_attr_t key, uint32_t *value) {
    session_t *s = session(a, id);
    if (!s) return GPIB_INVALID_HANDLE;
    if (!value) return GPIB_INVALID_ARGUMENT;
    switch (key) {
    case GPIB_ATTR_TIMEOUT_MS: *value = s->options.timeout_ms; break;
    case GPIB_ATTR_SEND_TERM: *value = s->options.send; break;
    case GPIB_ATTR_STOP_COND: *value = s->options.stop; break;
    case GPIB_ATTR_STOP_DAB: *value = s->options.dab; break;
    case GPIB_ATTR_READ_LIMIT: *value = s->options.limit; break;
    default: return GPIB_INVALID_ARGUMENT;
    }
    return GPIB_OK;
}

gpib_status_t gpib_api_subscribe_srq(gpib_api_t *a, gpib_client_t id, bool enable) {
    client_t *c = client(a, id);
    if (!c) return GPIB_INVALID_HANDLE;
    c->subscribed = enable;
    return GPIB_OK;
}

static void notify(gpib_api_t *a, client_t *c, gpib_api_event_t ev) {
    if (c->count == GPIB_CFG_API_EVENTS) {
        c->head = (uint8_t)((c->head + 1u) % GPIB_CFG_API_EVENTS);
        --c->count;
        count_event(&c->lost);
        count_event(&a->report.dropped_events);
        TRACE(a, DROP, c->lost, c->lost >> 16, c->id);
    }
    c->events[(c->head + c->count) % GPIB_CFG_API_EVENTS] = ev;
    ++c->count;
}

gpib_status_t gpib_api_next_event(gpib_api_t *a, gpib_client_t id,
                                  gpib_api_event_t *out, uint32_t *lost) {
    client_t *c = client(a, id);
    if (!c) return GPIB_INVALID_HANDLE;
    if (!out) return GPIB_INVALID_ARGUMENT;
    if (lost) *lost = c->lost;
    if (!c->count) return GPIB_NO_RESULT;
    *out = c->events[c->head];
    c->head = (uint8_t)((c->head + 1u) % GPIB_CFG_API_EVENTS);
    --c->count;
    return GPIB_OK;
}

static gpib_status_t enqueue(gpib_api_t *a, gpib_session_t id, gpib_api_op_t op,
                              const void *data, size_t n, uint32_t mask,
                              gpib_request_id_t *out) {
    session_t *s = session(a, id);
    if (!s) return GPIB_INVALID_HANDLE;
    if (a->ctx->lifecycle != GPIB_LC_RUNNING) return reject(a, GPIB_INVALID_STATE, id);
    if (!out || ((op == GPIB_API_WRITE || op == GPIB_API_QUERY) &&
        (!data || !n || n > GPIB_CFG_API_DATA_BYTES)))
        return reject(a, GPIB_INVALID_ARGUMENT, id);
    if (op == GPIB_API_FIND) {
        mask &= ~bit(a->ctx->own_address.primary);
        if (!mask || (mask & bit(31))) return reject(a, GPIB_INVALID_ARGUMENT, id);
    } else mask = bit(s->address.primary);
    EACH(i, a->sessions) {
        session_t *owner = &a->sessions[i];
        if (owner->locked && owner != s && (mask & bit(owner->address.primary)))
            return conflict(a, id);
    }
    EACH(i, a->requests) {
        slot_t *r = &a->requests[i];
        if (r->info.state != GPIB_API_FREE) continue;
        uint64_t token;
        gpib_status_t st = gpib_epoch_next(&token);
        if (st != GPIB_OK) return reject(a, st, id);
        uint64_t now = clock_us(a);
        r->info = (gpib_api_info_t){ .client = s->client, .session = id,
            .request = token, .address = s->address, .operation = op,
            .state = GPIB_API_QUEUED, .submitted_us = now, .receiving = op == GPIB_API_READ };
        r->options = s->options;
        if (r->options.timeout_ms) {
            uint64_t end = now + (uint64_t)r->options.timeout_ms * 1000u;
            r->info.deadline_us = end ? end : 1; /* zero is the unlimited sentinel */
        }
        r->scan = mask;
        r->tx_len = (uint16_t)n;
        if (n) memcpy(r->data, data, n);
        r->reply_tag = 0;
        r->result = (gpib_api_result_t){ .operation = op, .decode_status = GPIB_NO_RESULT };
        r->warned = r->orphan = false;
        *out = token;
        count_event(&a->report.submitted);
        ++a->report.queued;
        uint32_t used = a->report.queued + a->report.ready + (a->running != NULL);
        if (used > a->report.high_water) a->report.high_water = used;
        TRACE(a, OWNER, id, id >> 16, token);
        RECORD(a, QUEUE, r);
        return GPIB_OK;
    }
    return reject(a, GPIB_BUSY_RESOURCES, id);
}

gpib_status_t gpib_api_write(gpib_api_t *a, gpib_session_t s, const void *data,
                             size_t n, gpib_request_id_t *out) {
    return enqueue(a, s, GPIB_API_WRITE, data, n, 0, out);
}

gpib_status_t gpib_api_query(gpib_api_t *a, gpib_session_t s, const void *data,
                             size_t n, gpib_request_id_t *out) {
    return enqueue(a, s, GPIB_API_QUERY, data, n, 0, out);
}

gpib_status_t gpib_api_query_tagged(gpib_api_t *a, gpib_session_t s, const void *data,
                                    size_t n, gpib_diag_reply_t type, gpib_request_id_t *out) {
    if ((unsigned)type > GPIB_REPLY_SRE) return GPIB_INVALID_ARGUMENT;
    gpib_status_t st = gpib_api_query(a, s, data, n, out);
    if (st == GPIB_OK) lookup(a, s, *out)->reply_tag = (uint8_t)(type + 1);
    return st;
}

gpib_status_t gpib_api_find(gpib_api_t *a, gpib_session_t s, uint32_t mask,
                            gpib_request_id_t *out) {
    return enqueue(a, s, GPIB_API_FIND, NULL, 0, mask, out);
}

#define SIMPLE(name, op) \
gpib_status_t gpib_api_##name(gpib_api_t *a, gpib_session_t s, gpib_request_id_t *out) { \
    return enqueue(a, s, GPIB_API_##op, NULL, 0, 0, out); \
}
SIMPLE(read, READ)
SIMPLE(read_stb, STB)
SIMPLE(clear, CLEAR)
SIMPLE(trigger, TRIGGER)
SIMPLE(remote, REMOTE)
SIMPLE(local, LOCAL)
#undef SIMPLE

static void discard(slot_t *r) {
    r->info = (gpib_api_info_t){0};
}

static void finish(gpib_api_t *a, slot_t *r, gpib_result_t terminal) {
    gpib_api_report_t *d = &a->report;
    uint64_t now = clock_us(a);
    if (r == a->running) {
        a->running = NULL;
        d->active = 0;
    } else {
        --d->queued;
        r->result.queued_us = now - r->info.submitted_us;
    }
    r->info.finished_us = now;
    r->result.elapsed_us = now - r->info.submitted_us;
    if (r->result.queued_us > d->max_queue_us) d->max_queue_us = r->result.queued_us;
    if (r->result.elapsed_us > d->max_elapsed_us) d->max_elapsed_us = r->result.elapsed_us;
    r->result.terminal = terminal;
    r->result.visa_hint = gpib_api_visa_hint(terminal.status, terminal.reason);
    if (terminal.reason == GPIB_TERM_COMPLETED && terminal.status == GPIB_OK) {
        count_event(&d->completed);
        RECORD(a, DONE, r);
    } else {
        count_event(&d->failed);
        if (terminal.reason == GPIB_TERM_TIMEOUT) count_event(&d->timed_out);
        if (terminal.reason == GPIB_TERM_CANCELED) count_event(&d->canceled);
        if (!d->first_failed) {
            d->first_failed = r->info.request;
            d->first_failure = r->info;
            d->first_reason = terminal.reason;
            d->first_status = terminal.status;
        }
        TRACE(a, FAIL, terminal.status, terminal.reason, r->info.request);
    }
    if (r->orphan) {
        discard(r);
        return;
    }
    r->warned = false;
    ++d->ready;
    r->info.state = GPIB_API_READY;
    client_t *c = client(a, r->info.client);
    if (c) notify(a, c, (gpib_api_event_t){ now, r->info.session, r->info.request, GPIB_API_RESULT });
}

static void stop_slot(gpib_api_t *a, slot_t *r, gpib_term_reason_t reason) {
    finish(a, r, (gpib_result_t){ .reason = reason });
}

gpib_status_t gpib_api_abort(gpib_api_t *a, gpib_session_t s, gpib_request_id_t id) {
    slot_t *r = lookup(a, s, id);
    if (!r) return GPIB_INVALID_HANDLE;
    if (r->info.state == GPIB_API_READY) return GPIB_ALREADY_TERMINAL;
    if (r->info.cancel_pending) return GPIB_ALREADY_STOPPING;
    if (r == a->running) {
        gpib_status_t st = gpib_request_cancel(a->ctx, a->txn);
        if (st != GPIB_OK) return st;
        r->info.cancel_pending = true;
    } else stop_slot(a, r, GPIB_TERM_CANCELED);
    return GPIB_OK;
}

gpib_status_t gpib_api_disconnect(gpib_api_t *a, gpib_client_t id) {
    client_t *c = client(a, id);
    if (!c) return GPIB_INVALID_HANDLE;
    EACH(i, a->requests) {
        slot_t *r = &a->requests[i];
        if (r->info.client != id) continue;
        r->orphan = true;
        if (r == a->running) {
            /* The executor still holds r->data. Reap only after both ACKs. */
            if (!r->info.cancel_pending) {
                (void)gpib_request_cancel(a->ctx, a->txn);
                r->info.cancel_pending = true;
            }
        } else if (r->info.state == GPIB_API_READY) {
            --a->report.ready;
            discard(r);
        } else stop_slot(a, r, GPIB_TERM_CANCELED);
    }
    EACH(i, a->sessions)
        if (a->sessions[i].client == id) drop_session(a, &a->sessions[i]);
    c->id = 0;
    --a->report.clients;
    TRACE(a, DISCONNECT, 0, 0, id);
    return GPIB_OK;
}

gpib_status_t gpib_api_poll(gpib_api_t *a, gpib_session_t s, gpib_request_id_t id,
                            gpib_api_result_t *out) {
    slot_t *r = lookup(a, s, id);
    if (!r) return GPIB_INVALID_HANDLE;
    if (!out) return GPIB_INVALID_ARGUMENT;
    if (r->info.state != GPIB_API_READY) return GPIB_NO_RESULT;
    *out = r->result;
    return GPIB_OK;
}

gpib_status_t gpib_api_release(gpib_api_t *a, gpib_session_t s, gpib_request_id_t id) {
    slot_t *r = lookup(a, s, id);
    if (!r) return GPIB_INVALID_HANDLE;
    if (r->info.state != GPIB_API_READY) return GPIB_BUSY_RESOURCES;
    RECORD(a, RELEASE, r);
    --a->report.ready;
    discard(r);
    return GPIB_OK;
}

gpib_status_t gpib_api_inspect(gpib_api_t *a, gpib_session_t s, gpib_request_id_t id,
                               gpib_api_info_t *out) {
    slot_t *r = lookup(a, s, id);
    if (!r) return GPIB_INVALID_HANDLE;
    if (!out) return GPIB_INVALID_ARGUMENT;
    *out = r->info;
    return GPIB_OK;
}

gpib_status_t gpib_api_diag(gpib_api_t *a, gpib_api_report_t *out) {
    if (!live(a)) return GPIB_INVALID_HANDLE;
    if (!out) return GPIB_INVALID_ARGUMENT;
    *out = a->report;
    return GPIB_OK;
}

gpib_status_t gpib_api_clear_failure(gpib_api_t *a) {
    if (!live(a)) return GPIB_INVALID_HANDLE;
    a->report.first_failed = 0;
    a->report.first_failure = (gpib_api_info_t){0};
    a->report.first_status = GPIB_OK;
    a->report.first_reason = GPIB_TERM_NONE;
    return GPIB_OK;
}

static void dispatch(gpib_api_t *a, slot_t *r) {
    gpib_request_t q = { .address = r->info.address, .deadline_us = r->info.deadline_us };
    if (r->info.receiving) {
        q.kind = GPIB_REQ_RECEIVE;
        q.rx_data = r->data;
        q.rx_cap = r->options.limit;
        q.stop_cond = (gpib_stop_cond_t)r->options.stop;
        q.stop_dab = r->options.dab;
    } else if (r->info.operation == GPIB_API_FIND) {
        a->count = 0;
        for (uint8_t pad = 0; pad <= 30; ++pad)
            if (r->scan & bit(pad)) a->pads[a->count++] = pad;
        q.kind = GPIB_REQ_FINDLSTN;
        q.tx_data = a->pads;
        q.tx_len = a->count;
        q.rx_data = a->present;
        q.rx_cap = sizeof(a->present);
    } else if (r->info.operation == GPIB_API_STB) {
        q.kind = GPIB_REQ_SPOLL;
    } else {
        q.listeners = &r->info.address;
        q.listener_count = 1;
        switch (r->info.operation) {
        case GPIB_API_CLEAR: q.kind = GPIB_REQ_DEVICE_CLEAR; break;
        case GPIB_API_TRIGGER: q.kind = GPIB_REQ_TRIGGER; break;
        case GPIB_API_REMOTE: q.kind = GPIB_REQ_ENABLE_REMOTE; break;
        case GPIB_API_LOCAL: q.kind = GPIB_REQ_ENABLE_LOCAL; break;
        default:
            q.kind = GPIB_REQ_SEND;
            q.tx_data = r->data;
            q.tx_len = r->tx_len;
            q.send_term = (gpib_send_term_t)r->options.send;
            break;
        }
    }
    /* Mirror gpib_protocol_start's exclusive submit gate. No re-entry. */
    a->ctx->line.protocol_busy = false;
    gpib_status_t st = gpib_submit(a->ctx, &q, &a->txn, &a->block);
    a->ctx->line.protocol_busy = true;
    if (st != GPIB_OK) {
        finish(a, r, (gpib_result_t){ .status = st, .reason = GPIB_TERM_NOT_STARTED });
        return;
    }
    a->block_acked = false;
    if (r->info.receiving) RECORD(a, RX, r);
    else RECORD(a, START, r);
}

static gpib_status_t collect(gpib_api_t *a) {
    slot_t *r = a->running;
    gpib_result_t t;
    gpib_status_t st = gpib_result_peek(a->ctx, a->txn, &t);
    if (st == GPIB_NO_RESULT) return GPIB_OK;
    if (st != GPIB_OK) return st;
    if (!a->block_acked) {
        if (r->info.receiving && r->reply_tag && t.reason == GPIB_TERM_COMPLETED &&
            (t.end_cause == GPIB_END_EOI || t.end_cause == GPIB_END_CHAR) && !r->orphan) {
            r->result.decode_status = gpib_diag_4882_reply(a->ctx, a->block,
                (gpib_diag_reply_t)(r->reply_tag - 1), &r->result.decoded);
        }
        st = gpib_result_ack(a->ctx, a->block);
        if (st != GPIB_OK) return st;
        a->block_acked = true;
    }
    st = gpib_result_ack(a->ctx, a->txn);
    if (st != GPIB_OK) return st;
    if (r->info.receiving) {
        r->result.length = t.bytes_confirmed;
        r->result.data = r->data;
    } else if (r->info.operation == GPIB_API_FIND) {
        if (t.reason == GPIB_TERM_COMPLETED)
            for (size_t i = 0; i < a->count; ++i)
                if (a->present[i]) r->result.found |= bit(a->pads[i]);
    } else if (r->tx_len) {
        r->result.written = t.bytes_confirmed;
        if (r->info.operation == GPIB_API_QUERY && t.reason == GPIB_TERM_COMPLETED &&
            t.status == GPIB_OK && !t.last_byte_uncertain) {
            if (r->info.cancel_pending) stop_slot(a, r, GPIB_TERM_CANCELED);
            else if (a->ctx->lifecycle != GPIB_LC_RUNNING) stop_slot(a, r, gpib_shutdown_reason(a->ctx));
            else if (gpib_deadline_due(clock_us(a), r->info.deadline_us))
                stop_slot(a, r, GPIB_TERM_TIMEOUT);
            else {
                r->info.receiving = true;
                dispatch(a, r);
            }
            return GPIB_OK;
        }
    }
    finish(a, r, t);
    return GPIB_OK;
}

gpib_status_t gpib_api_process(gpib_api_t *a) {
    if (!live(a)) return GPIB_INVALID_HANDLE;
    gpib_status_t st = gpib_process(a->ctx);
    if (st != GPIB_OK) return st;
    if (a->running) {
        st = collect(a);
        if (st != GPIB_OK) return st;
    }
    uint64_t now = clock_us(a);
    if (gpib_take_srq(a->ctx) == GPIB_OK) {
        count_event(&a->report.srq);
        EACH(i, a->clients) {
            client_t *c = &a->clients[i];
            if (c->id && c->subscribed)
                notify(a, c, (gpib_api_event_t){ .kind = GPIB_API_SRQ, .timestamp_us = now });
        }
    }
    slot_t *next = NULL;
    EACH(i, a->requests) {
        slot_t *r = &a->requests[i];
        if (r->info.state == GPIB_API_READY) {
#if GPIB_CFG_ACK_WARN_US > 0
            if (!r->warned && now - r->info.finished_us >= GPIB_CFG_ACK_WARN_US) {
                count_event(&a->report.late_releases);
                r->warned = true;
                RECORD(a, LATE, r);
            }
#endif
            continue;
        }
        if (r->info.state != GPIB_API_QUEUED) continue;
        if (a->ctx->lifecycle != GPIB_LC_RUNNING) stop_slot(a, r, gpib_shutdown_reason(a->ctx));
        else if (gpib_deadline_due(now, r->info.deadline_us)) stop_slot(a, r, GPIB_TERM_TIMEOUT);
        else {
#if GPIB_CFG_QUEUE_WARN_US > 0
            if (!r->warned && now - r->info.submitted_us >= GPIB_CFG_QUEUE_WARN_US) {
                r->warned = true;
                count_event(&a->report.queue_warnings);
                RECORD(a, WAIT, r);
            }
#endif
            if (!next || r->info.request < next->info.request) next = r;
        }
    }
    if (!a->running && next) {
        next->info.started_us = now;
        next->info.state = GPIB_API_ACTIVE;
        next->result.queued_us = now - next->info.submitted_us;
        --a->report.queued;
        a->running = next;
        a->report.active = next->info.request;
        dispatch(a, next);
    }
    return GPIB_OK;
}
#endif
