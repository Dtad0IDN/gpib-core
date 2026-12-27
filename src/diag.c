/* G1 telemetry. The producer never calls a transport or formats text. */
#include "gpib_internal.h"
#include "message_internal.h"
#include "gpib/gpib_diag.h"
#include "gpib/gpib_api.h"

#if GPIB_API_ENABLED
/* Advisory conversion only. Native status + reason are preserved. */
uint32_t gpib_api_visa_hint(gpib_status_t st, gpib_term_reason_t why) {
    if (why == GPIB_TERM_TIMEOUT) return UINT32_C(0xBFFF0015);
    if (why == GPIB_TERM_CANCELED || why == GPIB_TERM_SHUTDOWN) return UINT32_C(0xBFFF0030);
    if (why == GPIB_TERM_NO_ACCEPTOR) return UINT32_C(0xBFFF005F);
    switch (st) {
    case GPIB_INVALID_ARGUMENT: return UINT32_C(0xBFFF0078);
    case GPIB_INVALID_HANDLE: return UINT32_C(0xBFFF000E);
    case GPIB_BUSY_RESOURCES: return UINT32_C(0xBFFF0072);
    case GPIB_UNSUPPORTED: return UINT32_C(0xBFFF0067);
    case GPIB_NOT_CIC: return UINT32_C(0xBFFF0060);
    case GPIB_OK:
        if (why == GPIB_TERM_COMPLETED || why == GPIB_TERM_NONE) return 0;
        break;
    default: break;
    }
    return UINT32_C(0xBFFF003E);
}

#endif

/* A reply is tagged by the caller. Never issue destructive status queries
 * from the monitor and never interpret untagged measurement payloads. */
#if GPIB_CFG_DIAG_LEVEL > 0
static bool decode_reply(const uint8_t *p, size_t n, bool scpi, int16_t *value) {
    if (n && p[n-1] == '\n') --n;
    if (n && p[n-1] == '\r') --n;
    while (n && (p[n-1] == ' ' || p[n-1] == '\t')) --n;
    size_t i = 0;
    while (i < n && (p[i] == ' ' || p[i] == '\t')) ++i;
    bool minus = i < n && p[i] == '-';
    if (minus || (i < n && p[i] == '+')) ++i;
    size_t start = i;
    unsigned v = 0;
    while (i < n && p[i] >= '0' && p[i] <= '9') {
        v = v * 10u + (unsigned)(p[i++] - '0');
        if (v > 32767u) return false;
    }
    if (i == start || (!scpi && (minus || v > 255u))) return false;
    while (i < n && (p[i] == ' ' || p[i] == '\t')) ++i;
    if (i != n) {
        if (!scpi || p[i++] != ',') return false;
        while (i < n && (p[i] == ' ' || p[i] == '\t')) ++i;
        if (n - i < 2 || (p[i] != '"' && p[i] != '\'')) return false;
        uint8_t quote = p[i++];
        if (p[n-1] != quote) return false;
        for (; i < n-1; ++i) {
            if (p[i] < 32 || p[i] > 126) return false;
            if (p[i] == quote && (++i == n-1 || p[i] != quote)) return false;
        }
    }
    *value = (int16_t)(minus ? -(int)v : (int)v);
    return true;
}
#endif

gpib_status_t gpib_diag_4882_reply(gpib_context_t *ctx, gpib_handle_t block,
    gpib_diag_reply_t query, int16_t *value) {
    if (!ctx || !value || (unsigned)query > GPIB_REPLY_SRE) return GPIB_INVALID_ARGUMENT;
#if GPIB_CFG_DIAG_LEVEL > 0
    const uint8_t *data;
    size_t n;
    gpib_status_t status = gpib_result_view(ctx, block, &data, &n);
    if (status != GPIB_OK) return status;
    const gpib_block_record_t *b = &ctx->block[block.slot];
    if (b->result.reason != GPIB_TERM_COMPLETED || b->result.last_byte_uncertain ||
        b->data == &b->internal_payload) return GPIB_INVALID_STATE;
    if (!decode_reply(data, n, query == GPIB_REPLY_SCPI, value))
        return GPIB_INVALID_ARGUMENT;
    static const uint16_t kinds[] = {
        GPIB_TRC_REMOTE_SCPI, GPIB_TRC_REMOTE_ESR, GPIB_TRC_REMOTE_STB,
        GPIB_TRC_REMOTE_ESE, GPIB_TRC_REMOTE_SRE
    };
    GPIB_TRACE(ctx, kinds[query], block.slot, *value, block.generation);
    return GPIB_OK;
#else
    (void)block;
    return GPIB_UNSUPPORTED;
#endif
}

#if GPIB_CFG_TRACE_EVENTS > 0
void gpib_diag_sample(struct gpib_context *ctx, const gpib_line_snap_t *s) {
    if (!s) {
        if (!ctx->diag_sample_failed) {
            GPIB_TRACE(ctx, GPIB_TRC_SAMPLE_FAILED, ctx->line.seq,
                ctx->action.generation, ctx->action.committed);
        }
        ctx->diag_sample_failed = true;
        return;
    }
    ctx->monitor.lines = MON_LINES(s);
    ctx->monitor.sample_us = s->now_us;
    ctx->monitor.sampled = true;
#if GPIB_CFG_DIAG_LEVEL >= 5
    ctx->monitor.dio = s->dav ? s->dio : 0;
#endif
    if (ctx->diag_sample_failed) {
        ctx->diag_sample_failed = false;
        GPIB_TRACE(ctx, GPIB_TRC_SAMPLE_OK, ctx->line.seq,
            ctx->action.generation, ctx->action.committed);
#if GPIB_CFG_DIAG_LEVEL >= 4
        ctx->diag_bus_valid = false;
#endif
    }
#if GPIB_CFG_DIAG_LEVEL >= 3
    /* States at the start of a sampled round. Do not sample the port again. */
    uint64_t f = (uint64_t)ctx->line.seq | ((uint64_t)ctx->line.sh.state << 8)
        | ((uint64_t)ctx->line.ah.state << 16) | ((uint64_t)ctx->line.ctrl.main << 24)
        | ((uint64_t)ctx->line.tk.state << 32) | ((uint64_t)ctx->line.ln.state << 40)
        | ((uint64_t)ctx->sr.state << 48);
    if (!ctx->diag_fsm_valid || f != ctx->diag_fsm) {
        GPIB_TRACE(ctx, GPIB_TRC_FSM, f, f >> 16, f >> 32);
        ctx->diag_fsm = f;
        ctx->diag_fsm_valid = true;
    }
#endif
#if GPIB_CFG_DIAG_LEVEL >= 4
    uint16_t bus = ctx->monitor.lines;
#if GPIB_CFG_DIAG_LEVEL >= 5
    if (s->dav) bus |= (uint16_t)((unsigned)s->dio << 8);
#endif
    if (!ctx->diag_bus_valid || bus != ctx->diag_bus) {
        GPIB_TRACE(ctx, GPIB_TRC_BUS, bus, ctx->action.generation, ctx->line.seq);
        ctx->diag_bus = bus;
        ctx->diag_bus_valid = true;
    }
#endif
}

gpib_status_t gpib_diag_exclude(gpib_context_t *ctx, uint32_t groups) {
    if (!ctx) return GPIB_INVALID_ARGUMENT;
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) return GPIB_INVALID_HANDLE;
#if GPIB_CFG_DIAG_LEVEL >= 3
    if ((ctx->diag_exclude ^ groups) & GPIB_DIAG_FSM) ctx->diag_fsm_valid = false;
#endif
#if GPIB_CFG_DIAG_LEVEL >= 4
    if ((ctx->diag_exclude ^ groups) & GPIB_DIAG_BUS) ctx->diag_bus_valid = false;
#endif
    ctx->diag_exclude = groups;
    return GPIB_OK;
}

gpib_status_t gpib_diag_visa(gpib_context_t *ctx, uint32_t tag, uint32_t status) {
    if (!ctx) return GPIB_INVALID_ARGUMENT;
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) return GPIB_INVALID_HANDLE;
    GPIB_TRACE(ctx, GPIB_TRC_VISA, tag, tag >> 16, status);
    return GPIB_OK;
}

struct line {
    char data[GPIB_DIAG_LINE_MAX];
    size_t n;
};

static void put(struct line *l, char ch) {
    if (l->n < sizeof(l->data)) l->data[l->n] = ch;
    ++l->n;
}

static void str(struct line *l, const char *s) {
    while (*s) put(l, *s++);
}

static void num(struct line *l, const char *key, uint64_t value) {
    char digits[20];
    size_t n = 0;
    str(l, key);
    do {
        digits[n++] = (char)('0' + value % 10u);
        value /= 10u;
    } while (value);
    while (n) put(l, digits[--n]);
}

static void hex32(struct line *l, const char *key, uint32_t v) {
    str(l, key);
    str(l, "0x");
    for (unsigned i = 8; i; --i) put(l, "0123456789ABCDEF"[(v >> (4*(i-1))) & 15u]);
}

static const char *const names[] = {
    "UNKNOWN", "INIT", "START", "SUBMIT", "SUBMIT_BLOCK", "PUBLISH", "ACCEPT",
    "COMPLETE", "ACCOUNT", "ACK_BLOCK", "ACK_TXN", "CANCEL", "SHUTDOWN",
    "EMERGENCY", "RECOVER", "FAULT", "QUARANTINE", "STALE_DROP", "SRQ",
    "DEADLINE_EXPIRE", "DRAINING", "DEVICE_CMD", "DEINIT", "RESULT", "NOT_CIC",
    "SAMPLE_FAILED", "SAMPLE_OK", "FSM", "BUS", "VISA", "EDGE", "STALL", "RESUME", "PROCESS_GAP",
    "BLOCK_HOLD", "BLOCK_READY", "QUEUE_WAIT", "POOL_FULL", "ACK_WAIT", "ACK_LATE",
    "ACK_REJECT", "MBX_WAIT", "MBX_RESUME", "DETACH_WAIT", "DETACH_RESUME", "RX_NEED_BUFFER", "EVENT_DROP",
    "MSG_IN", "MSG_UNIT", "MSG_OUT", "MSG_WAIT", "MSG_FIFO",
    "MSG_REG", "SCPI_ERROR", "SCPI_OVERFLOW", "MSG_REJECT",
    "REMOTE_SCPI", "REMOTE_ESR", "REMOTE_STB", "REMOTE_ESE", "REMOTE_SRE",
#if GPIB_API_ENABLED
    "API_CONNECT", "API_DISCONNECT", "API_OPEN", "API_CLOSE", "API_LOCK",
    "API_QUEUE", "API_START", "API_RX", "API_DONE", "API_RELEASE",
    "API_REJECT", "API_FAIL", "API_DROP",
    "API_CLIENT", "API_OWNER", "API_WAIT", "API_LATE"
#define LAST_EVENT GPIB_TRC_API_LATE
#else
#define LAST_EVENT GPIB_TRC_REMOTE_SRE
#endif
};
static const char *const reasons[] = {
    "NONE", "COMPLETED", "NOT_STARTED", "CANCELED", "SHUTDOWN", "FAULT",
    "PHASE_INTERRUPTED", "TIMEOUT", "IFC", "NO_ACCEPTOR"
};
_Static_assert(sizeof(names)/sizeof(*names) == LAST_EVENT + 1u, "trace names");
_Static_assert(sizeof(reasons)/sizeof(*reasons) == GPIB_TERM_NO_ACCEPTOR + 1u, "reasons");

static const char *const phases[] = {
    "IDLE", "CMD", "TAKE_CONTROL", "DATA_START", "DATA_TX", "DATA_RX",
    "EPILOGUE", "LISTEN_CMDS", "DEV_WAIT", "POLL_ADDR", "WAIT_REN",
    "RESET_REN", "RESET_IFC", "DATA_TX_PENDING", "PPOLL_IDY", "FINDLSTN_PROBE"
};
static const char *const sh_states[] = {"SIDS", "SGNS", "SDYS", "STRS", "SWNS", "SIWS"};
static const char *const ah_states[] = {"AIDS", "ANRS", "ACRS", "ACDS", "AWNS"};
static const char *const ctrl_states[] = {
    "CIDS", "CADS", "CACS", "CTRS", "CSBS", "CSHS", "CSWS", "CAWS", "CPWS", "CPPS"
};

static void phase(struct line *l, unsigned seq) {
    str(l, " phase=");
    str(l, seq < sizeof(phases)/sizeof(*phases) ? phases[seq] : "UNKNOWN");
}

static void states(struct line *l, unsigned sh, unsigned ah, unsigned ctrl) {
    str(l, " sh=");
    str(l, sh < sizeof(sh_states)/sizeof(*sh_states) ? sh_states[sh] : "UNKNOWN");
    str(l, " ah=");
    str(l, ah < sizeof(ah_states)/sizeof(*ah_states) ? ah_states[ah] : "UNKNOWN");
    str(l, " ctrl=");
    str(l, ctrl < sizeof(ctrl_states)/sizeof(*ctrl_states) ? ctrl_states[ctrl] : "UNKNOWN");
}

static const char *const wait_names[] = {
    "IDLE", "DISPATCH", "PORT_SAMPLE", "DEVICE_ADDRESS", "BYTE_PORT", "T1",
    "NRFD", "NDAC", "DAV", "DAV_RELEASE", "T3", "LOCAL_READY",
    "CONTROL", "REN", "IFC", "PPOLL", "NO_ACCEPTOR_CHECK", "EXECUTOR"
};
#if GPIB_CFG_DIAG_LEVEL >= 3
static const char *const machines[] = {
    "SH", "AH", "T", "SP", "TE", "L",
    "LE", "SR", "RL", "DC", "DT", "PP",
    "PP_CFG", "C", "C_SRQ", "C_SC", "C_IFC", "C_REN"
};
static const char *const why_names[] = {
    "INIT", "SOURCE_ACTIVE", "NEW_BYTE", "T1_RFD", "DAC", "NBA_CLEAR",
    "ROLE_LOST", "ADDRESSED", "READY", "DAV_ASSERT", "DAV_RELEASE", "T3",
    "DATA_ACCEPTED", "NOT_READY", "UNADDRESSED", "IFC", "RESET", "RX_DRAIN",
    "ATN_ON", "ATN_OFF", "ADDRESS_CONFIG", "AUTO_ADDRESS", "RSV", "SERIAL_POLL",
    "REQUEST_CLEARED", "REN_RELEASE", "RTL", "ACDS_END", "IDY", "IDY_END",
    "TCT_RECEIVED", "TCT_SENT", "TCT_END", "GTS", "RPP", "RPP_END",
    "T6", "T7", "T8", "T9", "T10", "TADS",
    "TCA", "TCS", "TCS_END", "SRQ_ON", "SRQ_OFF", "SYSTEM_ON",
    "SYSTEM_OFF", "SIC", "SRE_OFF", "STOP", "UNDEFINED", "GTL",
    "SDC", "PPC", "GET", "TCT", "LLO", "DCL",
    "PPU", "SPE", "SPD", "UNL", "UNT", "MLA",
    "MTA", "SECONDARY"
};
static const char *state_name(unsigned id, unsigned value) {
    static const char *const names_by_machine[][10] = {
        {"SIDS", "SGNS", "SDYS", "STRS", "SWNS", "SIWS"},
        {"AIDS", "ANRS", "ACRS", "ACDS", "AWNS"},
        {"TIDS", "TADS", "TACS", "SPAS"},
        {"SPIS", "SPMS"},
        {"TPIS", "TPAS"},
        {"LIDS", "LADS", "LACS"},
        {"LPIS", "LPAS"},
        {"NPRS", "SRQS", "APRS"},
        {"LOCS", "REMS", "LWLS", "RWLS"},
        {"DCIS", "DCAS"},
        {"DTIS", "DTAS"},
        {"PPIS", "PPSS", "PPAS"},
        {"PUCS", "PACS"},
        {"CIDS", "CADS", "CACS", "CTRS", "CSBS", "CSHS", "CSWS", "CAWS", "CPWS", "CPPS"},
        {"CSNS", "CSRS"},
        {"SNAS", "SACS"},
        {"SIIS", "SINS", "SIAS"},
        {"SRIS", "SRNS", "SRAS"},
    };
    if (id >= GPIB_FSM_COUNT || value >= 10 || !names_by_machine[id][value]) return "UNKNOWN";
    return names_by_machine[id][value];
}
#endif

static void wait_name(struct line *l, unsigned w) {
    str(l, " wait=");
    str(l, w < sizeof(wait_names)/sizeof(*wait_names) ? wait_names[w] : "UNKNOWN");
}

/* Separate from the ring. Even if the UART falls behind, the first failure
 * is sent once per reader, with no change to the event sequence counter. */
static void snapshot(struct line *l, const gpib_diag_report_t *r) {
    num(l, " us=", r->time_us);
    num(l, " ev=SNAPSHOT id=", r->snapshot_id);
    str(l, " reason=");
    str(l, r->reason <= GPIB_TERM_NO_ACCEPTOR ? reasons[r->reason] : "UNKNOWN");
    num(l, " fault=", r->fault);
    if (r->has_txn) {
        num(l, " slot=", r->slot);
        num(l, " gen=", r->generation);
    }
    if (r->has_action) num(l, " action=", r->action);
    phase(l, r->phase);
    states(l, r->fsm[GPIB_FSM_SH], r->fsm[GPIB_FSM_AH], r->fsm[GPIB_FSM_C]);
    wait_name(l, r->wait);
    num(l, " quiet_us=", r->quiet_us);
    num(l, " bytes=", r->committed);
    num(l, " uncertain=", r->uncertain);
    if (r->sampled) num(l, " lines=", r->lines);
    num(l, " drive=", r->drive);
    num(l, " failed=", r->sample_failed);
}

/* VPP-4.3 status hints only. A bus timeout cannot prove host viRead timed out. */
static void event(struct line *l, uint16_t k, uint16_t a, uint16_t b, uint32_t c) {
    str(l, " ev=");
    str(l, k <= LAST_EVENT ? names[k] : names[0]);
    switch (k) {
#if GPIB_CFG_DIAG_LEVEL >= 3
    case GPIB_TRC_EDGE: {
        unsigned id = a & 255u, why = b >> 8;
        str(l, " fsm=");
        str(l, id < GPIB_FSM_COUNT ? machines[id] : "UNKNOWN");
        str(l, " from=");
        str(l, state_name(id, a >> 8));
        str(l, " to=");
        str(l, state_name(id, b & 255u));
        str(l, " cause=");
        str(l, why < sizeof(why_names)/sizeof(*why_names) ? why_names[why] : "UNKNOWN");
        num(l, " dwell_us=", c);
        break;
    }
#endif
#if GPIB_API_ENABLED
    case GPIB_TRC_API_CLIENT: case GPIB_TRC_API_OWNER:
        num(l, k == GPIB_TRC_API_CLIENT ? " client=" : " session=", ((uint32_t)b << 16) | a);
        num(l, k == GPIB_TRC_API_CLIENT ? " session=" : " req=", c);
        break;
    case GPIB_TRC_API_CONNECT: case GPIB_TRC_API_DISCONNECT: case GPIB_TRC_API_DROP:
        num(l, " client=", c);
        if (k == GPIB_TRC_API_DROP) num(l, " drops=", ((uint32_t)b << 16) | a);
        break;
    case GPIB_TRC_API_OPEN: case GPIB_TRC_API_CLOSE: case GPIB_TRC_API_LOCK:
        num(l, " session=", c);
        num(l, " pad=", a);
        if (k == GPIB_TRC_API_LOCK) num(l, " locked=", b);
        break;
    case GPIB_TRC_API_REJECT:
        num(l, " tag=", c);
        num(l, " status=", a);
        hex32(l, " visa_hint=", gpib_api_visa_hint((gpib_status_t)a, GPIB_TERM_NONE));
        break;
    case GPIB_TRC_API_FAIL:
        num(l, " req=", c);
        num(l, " status=", a);
        str(l, " reason=");
        str(l, b <= GPIB_TERM_NO_ACCEPTOR ? reasons[b] : "UNKNOWN");
        hex32(l, " visa_hint=", gpib_api_visa_hint((gpib_status_t)a, (gpib_term_reason_t)b));
        break;
    case GPIB_TRC_API_QUEUE: case GPIB_TRC_API_START: case GPIB_TRC_API_RX:
    case GPIB_TRC_API_DONE: case GPIB_TRC_API_RELEASE: case GPIB_TRC_API_LATE:
    case GPIB_TRC_API_WAIT: {
        static const char *const ops[] = {
            "WRITE", "READ", "QUERY", "STB", "CLEAR", "TRIGGER", "REMOTE", "LOCAL", "FIND"
        };
        num(l, " req=", c);
        num(l, " pad=", a);
        str(l, " op=");
        str(l, b < sizeof(ops)/sizeof(ops[0]) ? ops[b] : "UNKNOWN");
        break;
    }
#endif
    case GPIB_TRC_SUBMIT:
        num(l, " txn=", a);
        num(l, " gen=", c);
        break;
    case GPIB_TRC_ACK_BLOCK: case GPIB_TRC_ACK_TXN:
        num(l, k == GPIB_TRC_ACK_BLOCK ? " block=" : " txn=", a);
        num(l, " next_gen16=", b);
        num(l, " retired=", c);
        break;
    case GPIB_TRC_REMOTE_SCPI: case GPIB_TRC_REMOTE_ESR: case GPIB_TRC_REMOTE_STB:
    case GPIB_TRC_REMOTE_ESE: case GPIB_TRC_REMOTE_SRE:
        num(l, " block=", a);
        num(l, " gen=", c);
        if (b & 0x8000u) num(l, " code=-", 65536u - b);
        else num(l, k == GPIB_TRC_REMOTE_SCPI ? " code=" : " value=", b);
        break;
    case GPIB_TRC_MSG_IN:
        num(l, " msg=", c);
        num(l, " bytes=", a);
        num(l, " suppressed=", b);
        break;
    case GPIB_TRC_MSG_UNIT:
        num(l, " msg=", c);
        num(l, " offset=", a);
#if GPIB_CFG_DIAG_LEVEL >= 2
        str(l, " header=");
        str(l, gpib_msg_header(b & 255u));
        if (b & 0x100u) put(l, '?');
#endif
        break;
    case GPIB_TRC_MSG_WAIT:
        num(l, " msg=", c);
        str(l, " wait=");
        str(l, a == 1 ? "WAI" : a == 2 ? "OPC_QUERY" : a == 3 ? "TEST" : "RESUME");
        num(l, " resume=", b);
        break;
    case GPIB_TRC_MSG_OUT: {
        static const char *const states_out[] = {
            "READY", "PROGRESS", "DONE", "DISCARD", "OVERFLOW", "CLEAR"
        };
        str(l, " op=");
        str(l, a <= MSG_CLEAR ? states_out[a] : "UNKNOWN");
        num(l, " wire=", b);
        num(l, " sent=", c);
        break;
    }
    case GPIB_TRC_MSG_REJECT:
        num(l, " remaining=", a);
        num(l, " confirm=", c);
        break;
    case GPIB_TRC_MSG_FIFO:
        num(l, " summary=", a);
        str(l, b == MSG_FULL ? " op=FULL" : b == MSG_PUSH ? " op=PUSH" : " op=POP");
        num(l, " depth=", c);
        break;
    case GPIB_TRC_MSG_REG:
        num(l, " esr=", c & 255u);
        num(l, " ese=", (c >> 8) & 255u);
        num(l, " sre=", (c >> 16) & 255u);
        num(l, " stb=", c >> 24);
        num(l, " pre=", a);
        num(l, " mss=", b & 1u);
        num(l, " reqt=", (b >> 1) & 1u);
        num(l, " ist=", (b >> 2) & 1u);
        num(l, " opc=", (b >> 3) & 1u);
        break;
    case GPIB_TRC_SCPI_ERROR:
        num(l, " msg=", c);
        if (a & 0x8000u) num(l, " code=-", 65536u - a);
        else num(l, " code=", a);
        if (b != UINT16_MAX) num(l, " offset=", b);
        break;
    case GPIB_TRC_SCPI_OVERFLOW:
        num(l, " depth=", a);
        num(l, " dropped=", c);
        break;
    case GPIB_TRC_EVENT_DROP:
        str(l, a ? " queue=DF" : " queue=DEVICE");
        num(l, " drops=", c);
        break;
    case GPIB_TRC_RX_NEED_BUFFER:
        num(l, " txn=", a);
        num(l, " gen=", c);
        break;
    case GPIB_TRC_BLOCK_HOLD: case GPIB_TRC_BLOCK_READY: case GPIB_TRC_QUEUE_WAIT:
        num(l, " block=", a);
        if ((b & 0x3fffu) != 0x3fffu) num(l, " txn=", b & 0x3fffu);
        str(l, (b & 0x8000u) ? " buf=RX" : (b & 0x4000u) ? " buf=TX" : " buf=INTERNAL");
        num(l, " gen=", c);
        break;
    case GPIB_TRC_POOL_FULL:
        num(l, " txn_full=", a);
        num(l, " block_full=", b);
        num(l, " queued=", c);
        break;
    case GPIB_TRC_ACK_WAIT: case GPIB_TRC_ACK_LATE: case GPIB_TRC_ACK_REJECT:
        num(l, " slot=", a);
        num(l, " kind=", b & 255u);
        num(l, " gen=", c);
        if (k == GPIB_TRC_ACK_REJECT) num(l, " status=", b >> 8);
        break;
    case GPIB_TRC_MBX_WAIT: case GPIB_TRC_MBX_RESUME:
    case GPIB_TRC_DETACH_WAIT: case GPIB_TRC_DETACH_RESUME:
        num(l, " action=", a);
        num(l, " state=", b);
        num(l, " age_us=", c);
        break;
    case GPIB_TRC_PROCESS_GAP:
        num(l, " action=", a);
        num(l, " gap_us=", c);
        break;
    case GPIB_TRC_STALL: case GPIB_TRC_RESUME:
        num(l, " action=", a);
        if (k == GPIB_TRC_STALL) wait_name(l, b);
        num(l, " quiet_us=", c);
        break;
    case GPIB_TRC_RESULT: {
        unsigned r = b & 255u;
        num(l, " slot=", a);
        num(l, " gen=", c);
        num(l, " status=", b >> 8);
        str(l, " reason=");
        str(l, r <= GPIB_TERM_NO_ACCEPTOR ? reasons[r] : "UNKNOWN");
        if (r == GPIB_TERM_TIMEOUT) str(l, " visa_hint=VI_ERROR_TMO code=0xBFFF0015");
        if (r == GPIB_TERM_NO_ACCEPTOR) str(l, " visa_hint=VI_ERROR_NLISTENERS code=0xBFFF005F");
        break;
    }
    case GPIB_TRC_SAMPLE_FAILED:
    case GPIB_TRC_SAMPLE_OK:
        phase(l, a);
        num(l, " action=", b);
        num(l, " bytes=", c);
        break;
    case GPIB_TRC_NOT_CIC:
        num(l, " protocol=", a);
        num(l, " kind=", b);
        str(l, " visa_hint=VI_ERROR_NCIC code=0xBFFF0060");
        break;
    case GPIB_TRC_VISA:
        num(l, " tag=", ((uint32_t)b << 16) | a);
        hex32(l, " visa_status=", c);
        break;
    case GPIB_TRC_FSM:
        phase(l, a & 255u);
        states(l, a >> 8, b & 255u, b >> 8);
        num(l, " t=", c & 255u);
        num(l, " l=", (c >> 8) & 255u);
        num(l, " sr=", c >> 16);
        break;
    case GPIB_TRC_BUS:
        phase(l, c);
        num(l, " action=", b);
        hex32(l, " lines=", a & 255u);
#if GPIB_CFG_DIAG_LEVEL >= 5
        if (a & 1u) hex32(l, " dio=", a >> 8);
#endif
        break;
    default:
        num(l, " a=", a);
        num(l, " b=", b);
        num(l, " c=", c);
    }
}

gpib_status_t gpib_diag_poll(gpib_context_t *ctx, gpib_diag_stream_t *stream,
    uint64_t now_us, uint64_t interval_us, gpib_diag_send_t send, void *user) {
    if (!ctx || !stream || !send) return GPIB_INVALID_ARGUMENT;
    if (ctx->lifecycle == GPIB_LC_UNINITIALIZED) return GPIB_INVALID_HANDLE;
    gpib_diag_stream_t s = *stream;
    bool fresh = !s.started || s.epoch != ctx->epoch;
    if (fresh) {
        s = (gpib_diag_stream_t){ .epoch = ctx->epoch, .started = true,
            .last_beat_us = now_us };
    }
    /* trace_dropped is the absolute index of the oldest retained record.
     * Only the part this reader missed counts as a gap. */
    uint64_t oldest = ctx->trace_dropped;
    /* A reader is in the retained window or at its end. Compare unsigned
     * distances so that a window crossing UINT64_MAX never replays old data. */
    uint64_t pos = fresh || s.next - oldest > ctx->trace_count ? oldest : s.next;
    bool pending = pos - oldest < ctx->trace_count;
    bool beat = interval_us && now_us - s.last_beat_us >= interval_us &&
        (!pending || !s.last_was_beat);
    bool first = ctx->monitor.first.snapshot_id && s.snapshot_id != ctx->monitor.first.snapshot_id;
    if (!first && !beat && !pending) {
        *stream = s;
        return GPIB_NO_RESULT;
    }
    struct line l;
    l.n = 0;
    num(&l, "G1 epoch=", s.epoch);
    if (first) {
        snapshot(&l, &ctx->monitor.first);
        s.snapshot_id = ctx->monitor.first.snapshot_id;
    } else if (beat) {
        num(&l, " us=", now_us);
        str(&l, " ev=HEARTBEAT");
        num(&l, " lc=", ctx->lifecycle);
        phase(&l, ctx->line.seq);
        states(&l, ctx->line.sh.state, ctx->line.ah.state, ctx->line.ctrl.main);
        num(&l, " action=", ctx->action.generation);
        num(&l, " state=", ctx->action.state);
        num(&l, " bytes=", ctx->action.committed);
        num(&l, " sample_failed=", ctx->diag_sample_failed);
        num(&l, " fault=", ctx->fault_code);
        wait_name(&l, gpib_monitor_wait(ctx));
#if GPIB_CFG_DIAG_LEVEL >= 2
        num(&l, " stalled=", ctx->monitor.stalled);
        num(&l, " q=", ctx->resources.counts.queued);
        num(&l, " ta=", ctx->resources.counts.txn_ack);
        num(&l, " ba=", ctx->resources.counts.block_ack);
        num(&l, " mb=", ctx->resources.mailbox_warn);
        num(&l, " detach=", ctx->resources.detach_warn);
#endif
        s.last_beat_us = now_us;
    } else {
        size_t i = (ctx->trace_head + GPIB_CFG_TRACE_EVENTS - ctx->trace_count
            + (size_t)(pos - oldest)) % GPIB_CFG_TRACE_EVENTS;
        num(&l, " us=", ctx->trace.ts_us[i]);
        num(&l, " seq=", pos);
        num(&l, " lost=", pos - s.next);
        event(&l, ctx->trace.tag[i].kind, ctx->trace.tag[i].a, ctx->trace.tag[i].b,
            ctx->trace.c[i]);
        s.next = pos + 1u;
    }
    if (!first) s.last_was_beat = beat;
    str(&l, "\r\n");
    if (l.n > sizeof(l.data)) return GPIB_PORT_ERROR;
    if (!send(user, l.data, l.n)) return GPIB_BUSY_RESOURCES;
    *stream = s;
    return GPIB_OK;
}
#else
gpib_status_t gpib_diag_exclude(gpib_context_t *ctx, uint32_t groups) {
    (void)ctx; (void)groups;
    return GPIB_UNSUPPORTED;
}
gpib_status_t gpib_diag_visa(gpib_context_t *ctx, uint32_t tag, uint32_t status) {
    (void)ctx; (void)tag; (void)status;
    return GPIB_UNSUPPORTED;
}
gpib_status_t gpib_diag_poll(gpib_context_t *ctx, gpib_diag_stream_t *stream,
    uint64_t now_us, uint64_t interval_us, gpib_diag_send_t send, void *user) {
    (void)ctx; (void)stream; (void)now_us; (void)interval_us; (void)send; (void)user;
    return GPIB_UNSUPPORTED;
}
#endif
