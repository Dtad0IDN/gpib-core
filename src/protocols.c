/* IEEE 488.2-1992 section 17. One bounded action or transition per step. */
#include <string.h>
#include "gpib_internal.h"
#include "message_internal.h"
#include "gpib/gpib_protocols.h"

enum phase {
    ESR_QUERY, ESR_READ, PCB_SEND, TCT_SEND, TEST_SEND, TEST_UNL, TEST_READ,
    ADD_SETUP, ADD_SDC, ADD_AAD, ADD_STX, ADD_PROBE, ADD_COMPARE, ADD_MATCH,
    ADD_ASSIGN, ADD_END, FINISH
};

gpib_status_t gpib_4882_publish(gpib_context_t *ctx, gpib_4882_t *m) {
    if (!ctx || !m) return GPIB_INVALID_ARGUMENT;
    if (gpib_aad_active(ctx)) return GPIB_BUSY_RESOURCES;
    if (m->ops && m->ops->pp_capable) {
        gpib_status_t st = gpib_pp_set_ist(ctx, gpib_4882_ist(m));
        if (st != GPIB_OK) return st;
    }
    gpib_status_t st = gpib_device_set_stb(ctx, m->stb);
    if (st != GPIB_OK) return st;
    /* Update the STB latch input before arming a new request. Polling
     * consumes the request, not the reasons, so replaying a level must
     * not start a second request. No module pointer escapes this call. */
    if (!m->mss) {
        ctx->sr_mode = GPIB_RSV_SRIS;
    } else if (m->reqt || ctx->sr_mode == GPIB_RSV_DIRECT) {
        ctx->sr_mode = ctx->sr.state == GPIB_SR_APRS ?
            GPIB_RSV_SRWS : GPIB_RSV_SRAS;
    }
    ctx->device_rsv = ctx->sr_mode == GPIB_RSV_SRAS;
    m->reqt = false;
    MSG(gpib_msg_status(m, false));
    return GPIB_OK;
}

gpib_status_t gpib_request_rqc(gpib_context_t *ctx, gpib_4882_t *m) {
    if (!ctx || !m) return GPIB_INVALID_ARGUMENT;
    if (GPIB_CFG_ROLE != GPIB_ROLE_CONTROLLER) return GPIB_UNSUPPORTED;
    if (ctx->lifecycle != GPIB_LC_RUNNING || !gpib_line_mode(ctx) ||
        ctx->line.ctrl.main != GPIB_C_CIDS || ctx->ifc_request)
        return GPIB_INVALID_STATE;
    if (m->ops && m->ops->pp_capable && !ctx->pp.capable) return GPIB_UNSUPPORTED;
    m->controller_capable = true;
    m->pcb_valid = false;
    gpib_4882_raise_rqc(m);
    return gpib_4882_publish(ctx, m);
}

gpib_status_t gpib_return_control(gpib_context_t *ctx, const gpib_4882_t *m,
    gpib_handle_t *txn, gpib_handle_t *block) {
    if (!ctx || !m) return GPIB_INVALID_ARGUMENT;
    if (!m->pcb_valid || !m->controller_capable) return GPIB_INVALID_STATE;
    gpib_request_t q = { .kind = GPIB_REQ_TCT, .address = m->pcb };
    return gpib_submit(ctx, &q, txn, block);
}

static gpib_status_t finish(gpib_protocol_t *j, gpib_status_t status) {
    j->ctx->line.protocol_busy = false;
    j->ctx = NULL;
    return status;
}

gpib_status_t gpib_protocol_start(gpib_context_t *ctx, gpib_protocol_t *j,
    const gpib_protocol_plan_t *p) {
    if (!ctx || !j || !p || (unsigned)p->kind > GPIB_SETADD_CURRENT)
        return GPIB_INVALID_ARGUMENT;
    if (GPIB_CFG_ROLE != GPIB_ROLE_CONTROLLER) return GPIB_UNSUPPORTED;
    if (ctx->lifecycle != GPIB_LC_RUNNING) return GPIB_INVALID_STATE;
    if (!gpib_line_mode(ctx)) return GPIB_UNSUPPORTED;
    if (ctx->line.protocol_busy || gpib_action_busy(ctx)) return GPIB_BUSY_RESOURCES;
    for (size_t i = 0; i < GPIB_CFG_MAX_OPERATIONS; ++i)
        if (ctx->txn[i].state == TXN_OPEN || ctx->txn[i].state == TXN_FINISHING)
            return GPIB_BUSY_RESOURCES;
    if (ctx->line.ctrl.main == GPIB_C_CIDS &&
        (!ctx->system_controller || ctx->line.cic_once)) {
        GPIB_TRACE(ctx, GPIB_TRC_NOT_CIC, 1, p->kind, 0);
        return GPIB_NOT_CIC;
    }
    if ((p->count && !p->addresses) || p->count > GPIB_CFG_MAX_LISTENERS ||
        (!p->count && p->kind < GPIB_SETADD) ||
        (p->kind == GPIB_SETADD_CURRENT && p->count) ||
        ((p->kind == GPIB_PASSCTL || p->kind == GPIB_REQUESTCTL) && p->count != 1) ||
        (p->kind == GPIB_TESTSYS && (!p->failures || p->capacity < p->count)) ||
        (p->kind >= GPIB_SETADD && p->capacity && !p->table))
        return GPIB_INVALID_ARGUMENT;
    for (size_t i = 0; i < p->count; ++i)
        if (!gpib_address_supported(&p->addresses[i]))
            return GPIB_UNSUPPORTED_ADDRESSING;
    if ((p->kind == GPIB_PASSCTL || p->kind == GPIB_REQUESTCTL) &&
        p->addresses[0].primary == ctx->own_address.primary &&
        p->addresses[0].secondary_present == ctx->own_address.secondary_present &&
        (!ctx->own_address.secondary_present ||
         p->addresses[0].secondary == ctx->own_address.secondary))
        return GPIB_INVALID_ARGUMENT;
    if (p->kind >= GPIB_SETADD) {
        for (size_t i = 0; i < p->capacity; ++i) {
            gpib_config_entry_t *e = &p->table[i];
            if (e->has_address && !gpib_address_supported(&e->address))
                return GPIB_UNSUPPORTED_ADDRESSING;
            for (unsigned f = 0; f < 3; ++f)
                if (!memchr(e->id[f], 0, GPIB_ID_FIELD_SIZE))
                    return GPIB_INVALID_ARGUMENT;
        }
        for (size_t i = 0; i < p->capacity; ++i)
            p->table[i].matched = p->table[i].added = false;
    }
    static const unsigned first[] = { PCB_SEND, ESR_QUERY, TEST_SEND, ADD_SETUP, ADD_SDC };
    *j = (gpib_protocol_t){ .ctx = ctx, .plan = *p, .epoch = ctx->epoch,
        .state = (p->count || p->kind == GPIB_SETADD_CURRENT) ? first[p->kind] : FINISH };
    ctx->line.protocol_busy = true;
    return GPIB_OK;
}

void gpib_protocol_cancel(gpib_protocol_t *j) {
    if (j && j->ctx) j->cancel = true;
}

static size_t decimal(uint8_t *dst, uint8_t value) {
    size_t n = 0;
    if (value >= 10) dst[n++] = (uint8_t)('0' + value/10);
    dst[n++] = (uint8_t)('0' + value%10);
    return n;
}

/* Signed NR1 only. A malformed or truncated response cannot mean PASS. */
static bool number(uint8_t *s, size_t n, int *out) {
    /* Only these two replies are ASCII. Never fold binary polls or blocks. */
    for (size_t i = 0; i < n; ++i) s[i] &= 0x7Fu;
    if (n && s[n-1] == '\n') --n;
    if (n && s[n-1] == '\r') --n;
    while (n && (*s == ' ' || *s == '\t')) { ++s; --n; }
    while (n && (s[n-1] == ' ' || s[n-1] == '\t')) --n;
    bool neg = n && *s == '-';
    if (n && (neg || *s == '+')) { ++s; --n; }
    if (!n) return false;
    int v = 0;
    while (n--) {
        if (*s < '0' || *s > '9') return false;
        v = 10*v + (*s++ - '0');
        if (v > 32767) return false;
    }
    *out = neg ? -v : v;
    return true;
}

static bool white(char c) {
    return c == ' ' || c == '\t';
}

static char upper(char c) {
    return c >= 'a' && c <= 'z' ? (char)(c-'a'+'A') : c;
}

static bool prefix(const char *a, const char *b, bool *specified) {
    while (white(*a)) ++a;
    while (white(*b)) ++b;
    size_t n = strlen(a), m = strlen(b);
    while (n && white(a[n-1])) --n;
    while (m && white(b[m-1])) --m;
    *specified = n != 0;
    if (n > m) return false;
    for (size_t k = 0; k < n; ++k)
        if (upper(a[k]) != upper(b[k])) return false;
    return true;
}

/* Ties retain the first row. Do not publish a matched row until the
 * proposed wire address has actually been handshaken. */
static gpib_protocol_error_t select_row(gpib_protocol_t *j) {
    gpib_config_entry_t *device = &j->work.aad.device;
    const uint8_t *a = j->work.aad.address;
    unsigned w = j->work.aad.width;
    if (!w || a[0] < 0x20 || a[0] > 0x3e ||
        (w == 2 && (a[1] < 0x60 || a[1] > 0x7e))) return GPIB_PROTO_ID;
    size_t best = SIZE_MAX, empty = SIZE_MAX;
    unsigned score = 0;
    for (size_t i = 0; i < j->plan.capacity; ++i) {
        gpib_config_entry_t *e = &j->plan.table[i];
        if (e->matched) continue;
        unsigned equal = 0;
        bool ok = true;
        for (unsigned f = 0; f < 3; ++f) {
            bool specified;
            if (!prefix(e->id[f], device->id[f], &specified)) {
                ok = false;
                break;
            }
            if (specified) ++equal;
        }
        if (!ok) continue;
        if (!equal && empty == SIZE_MAX) empty = i;
        if (equal > score) { best = i; score = equal; }
    }
    device->added = best == SIZE_MAX;
    if (device->added) best = empty;
    if (best == SIZE_MAX) return GPIB_PROTO_TABLE_FULL;
    gpib_config_entry_t *e = &j->plan.table[best];
    if (e->has_address && e->address.secondary_present != (w == 2))
        return GPIB_PROTO_ADDRESS_WIDTH;
    device->address = e->has_address ? e->address :
        (gpib_address_t){a[0] & 31u, a[1] & 31u, w == 2};
    device->matched = device->has_address = true;
    j->selected = best;
    j->data[0] = gpib_mk_mla(device->address.primary);
    if (w == 2) j->data[1] = gpib_mk_sad(device->address.secondary);
    j->size = w;
    return GPIB_PROTO_OK;
}

/* 17.7.5: poll presence with DEL, bisect by SRQ, confirm the winner
 * on DIO8. The address field is binary and can start with a space. */
static void acquire(gpib_protocol_t *j) {
    bool srq = j->ctx->line.srq_seen;
    unsigned f = j->work.aad.field;
    unsigned pos = j->work.aad.pos;
    switch (j->state) {
    case ADD_STX:
        j->state = ADD_PROBE;
        break;
    case ADD_PROBE:
        if (srq) {
            if (f == 4) { j->error = GPIB_PROTO_ID; break; }
            j->work.aad.value = 64;
            j->work.aad.delta = 32;
            j->state = ADD_COMPARE;
        } else if (pos) {
            ++j->work.aad.field;
            j->work.aad.pos = 0;
        } else if (!f) {
            j->state = ADD_END;
        } else if (f == 4) {
            j->error = select_row(j);
            j->state = ADD_ASSIGN;
        } else {
            j->error = GPIB_PROTO_ID;
        }
        break;
    case ADD_COMPARE: {
        int d = j->work.aad.delta;
        int v = j->work.aad.value;
        if (d) {
            v += srq ? -d : d;
            /* 127 is the final exclusive upper bound for SAD 30. */
            if (v < 32 || v > 126 + (d == 1)) j->error = GPIB_PROTO_ID;
            j->work.aad.value = (uint8_t)v;
            j->work.aad.delta = (uint8_t)(d/2);
        } else {
            if (srq) --v;
            if (v < 32 || v > 126 || (f == 3 ? pos >= 2 :
                pos >= GPIB_ID_FIELD_SIZE-1)) {
                j->error = GPIB_PROTO_ID;
                break;
            }
            if (f == 3) {
                j->work.aad.address[pos] = (uint8_t)v;
                ++j->work.aad.width;
            } else {
                j->work.aad.device.id[f][pos] = (char)v;
            }
            ++j->work.aad.pos;
            j->data[0] = (uint8_t)(v | 0x80);
            j->state = ADD_MATCH;
        }
        break;
    }
    case ADD_MATCH: j->state = ADD_PROBE; break;
    case ADD_ASSIGN:
        j->plan.table[j->selected] = j->work.aad.device;
        j->state = ADD_STX;
        break;
    default: break;
    }
    if (j->error) j->state = ADD_END;
}

static void advance(gpib_protocol_t *j) {
    switch (j->state) {
    case TEST_SEND: j->state = TEST_UNL; break;
    case TEST_UNL: j->state = TEST_READ; break;
    case ESR_QUERY: j->state = ESR_READ; break;
    case ESR_READ:
    case TEST_READ: {
        int v;
        if (!number(j->work.response, j->size, &v) ||
            (j->state == ESR_READ && (v < 0 || v > 255))) {
            j->error = GPIB_PROTO_RESPONSE;
            j->state = FINISH;
        } else if (j->state == ESR_READ) {
            j->esr = (uint8_t)v;
            if (!(v & 2)) j->error = GPIB_PROTO_NO_RQC;
            j->state = j->error ? FINISH : PCB_SEND;
        } else {
            if (v) j->plan.failures[j->failed++] = (gpib_selftest_failure_t){
                j->plan.addresses[j->index], (int16_t)v };
            if (++j->index == j->plan.count) j->state = FINISH;
        }
        break;
    }
    case PCB_SEND: j->state = TCT_SEND; break;
    case TCT_SEND:
        j->passed_to = j->plan.addresses[0];
        j->state = FINISH;
        break;
    case ADD_SETUP: j->state = ADD_SDC; break;
    case ADD_SDC: j->cleanup = true; j->state = ADD_AAD; break;
    case ADD_AAD: j->state = ADD_STX; break;
    case ADD_END: j->cleanup = false; j->state = FINISH; break;
    default: acquire(j); break;
    }
}

static gpib_status_t issue(gpib_protocol_t *j) {
    gpib_context_t *ctx = j->ctx;
    gpib_request_t q = { .deadline_us = j->plan.deadline_us };
    switch (j->state) {
    case ESR_QUERY:
    case PCB_SEND:
    case TEST_SEND:
    case ADD_SETUP:
        q.kind = GPIB_REQ_SEND;
        q.listeners = j->plan.addresses;
        q.listener_count = j->plan.count;
        if (j->state == ADD_SETUP) q.kind = GPIB_REQ_SEND_SETUP;
        else if (j->state == PCB_SEND) {
            memcpy(j->data, "*PCB ", 5);
            size_t n = 5 + decimal(j->data+5, ctx->own_address.primary);
            if (ctx->own_address.secondary_present) {
                j->data[n++] = ',';
                n += decimal(j->data+n, ctx->own_address.secondary);
            }
            q.tx_data = j->data;
            q.tx_len = n;
        } else {
            q.tx_data = j->state == TEST_SEND ? "*TST?" : "*ESR?";
            q.tx_len = 5;
        }
        break;
    case ESR_READ:
    case TEST_READ:
        q.kind = GPIB_REQ_RECEIVE;
        q.address = j->plan.addresses[j->index];
        q.rx_data = j->work.response;
        q.rx_cap = sizeof(j->work.response);
        break;
    case TCT_SEND:
        q.kind = GPIB_REQ_TCT;
        q.address = j->plan.addresses[0];
        break;
    case TEST_UNL:
    case ADD_SDC:
    case ADD_END:
        j->data[0] = j->state == TEST_UNL ? GPIB_UNL_BYTE : 0x04;
        q.kind = GPIB_REQ_CMDS;
        q.cmd_list = j->data;
        q.cmd_len = 1;
        if (j->state == ADD_SDC && j->plan.kind == GPIB_SETADD_CURRENT) {
            j->data[0] = gpib_mk_mta(ctx->own_address.primary);
            size_t n = 1;
            if (ctx->own_address.secondary_present)
                j->data[n++] = gpib_mk_sad(ctx->own_address.secondary);
            j->data[n++] = 0x04;
            q.cmd_len = n;
        }
        break;
    case ADD_AAD:
        q.kind = GPIB_REQ_SEND_DATA_BYTES;
        q.tx_data = "*AAD";
        q.tx_len = 4;
        break;
    default:
        if (j->state == ADD_STX) {
            memset(&j->work, 0, sizeof(j->work));
            j->data[0] = 2;
        }
        if (j->state == ADD_PROBE) j->data[0] = 127;
        if (j->state == ADD_COMPARE) j->data[0] = j->work.aad.value;
        q.kind = GPIB_REQ_SEND_DATA_BYTES;
        q.tx_data = j->data;
        q.tx_len = j->state == ADD_ASSIGN ? j->size : 1;
        q.send_term = GPIB_SEND_NULL;
        break;
    }
    ctx->line.protocol_busy = false;
    gpib_status_t status = gpib_submit(ctx, &q, &j->txn, &j->block);
    ctx->line.protocol_busy = true;
    j->pending = status == GPIB_OK;
    return j->pending ? GPIB_NO_RESULT : finish(j, status);
}

gpib_status_t gpib_protocol_step(gpib_protocol_t *j) {
    if (!j || !j->ctx) return GPIB_INVALID_STATE;
    gpib_context_t *ctx = j->ctx;
    if (ctx->epoch != j->epoch || !ctx->line.protocol_busy)
        return GPIB_INVALID_STATE;
    bool interrupted = ctx->ifc_request && ctx->line.cic_once;
    ctx->line.sample_valid = false;
    if (j->cancel && j->pending && j->state != ADD_END)
        (void)gpib_request_cancel(ctx, j->txn);
    gpib_status_t status = gpib_process(ctx);
    if (status != GPIB_OK) return finish(j, status);
    uint64_t now = ctx->port->now_us(ctx->port->user);
    if (j->pending) {
        gpib_result_t result;
        status = gpib_result_peek(ctx, j->txn, &result);
        if (status == GPIB_NO_RESULT) return status;
        if (status != GPIB_OK) return finish(j, status);
        j->pending = false;
        j->reason = result.reason;
        gpib_status_t b = gpib_result_ack(ctx, j->block);
        gpib_status_t t = gpib_result_ack(ctx, j->txn);
        if (b != GPIB_OK || t != GPIB_OK) return finish(j, GPIB_INVALID_STATE);
        if (result.reason != GPIB_TERM_COMPLETED || result.status != GPIB_OK) {
            j->error = j->cancel ? GPIB_PROTO_ABORTED : GPIB_PROTO_TRANSFER;
            return finish(j, GPIB_PORT_ERROR);
        }
        if (j->state == TEST_READ || j->state == ESR_READ) {
            if (result.end_cause != GPIB_END_EOI) {
                j->error = GPIB_PROTO_RESPONSE;
                return finish(j, GPIB_PORT_ERROR);
            }
            j->size = result.bytes_confirmed;
        }
        j->since = now;
        if (j->state == ADD_AAD) j->delay = 100000u;
        else if (j->state == ADD_PROBE) j->delay = 1500u;
        else if (j->state == ADD_COMPARE)
            j->delay = j->work.aad.delta ? 1000u : 1500u;
        if (!j->delay) advance(j);
    }
    if (j->cancel && j->cleanup && !j->pending && j->state != ADD_END &&
        !interrupted && ctx->lifecycle == GPIB_LC_RUNNING) {
        /* During a quiet waiting interval it is safe to send the final
         * SDC. A failed transfer instead leaves cleanup set for the owner. */
        j->state = ADD_END;
        j->delay = 0;
        j->error = GPIB_PROTO_ABORTED;
    }
    if (j->state != FINISH && (ctx->lifecycle != GPIB_LC_RUNNING || interrupted ||
        (j->cancel && j->state != ADD_END) ||
        gpib_deadline_due(now, j->plan.deadline_us))) {
        j->error = GPIB_PROTO_ABORTED;
        j->reason = interrupted ? GPIB_TERM_IFC :
                    j->cancel ? GPIB_TERM_CANCELED :
                    ctx->lifecycle != GPIB_LC_RUNNING ? gpib_shutdown_reason(ctx) :
                    GPIB_TERM_TIMEOUT;
        return finish(j, GPIB_PORT_ERROR);
    }
    if (j->delay) {
        if (now - j->since <= j->delay || !ctx->line.sample_valid)
            return GPIB_NO_RESULT;
        j->delay = 0;
        advance(j);
    }
    if (j->state == FINISH)
        return finish(j, j->error == GPIB_PROTO_NO_RQC ? GPIB_NOT_FOUND :
                      j->error ? GPIB_PORT_ERROR : GPIB_OK);
    return issue(j);
}
