/**
 * @file mod4882.c
 * @brief IEEE 488.2 Module E helper: common-command execution, status model, response queue.
 */
#include <string.h>

#include "gpib/gpib_4882.h"
#include "autoaddr_internal.h"
#include "message_internal.h"
#include "gpib/gpib_cfg.h"

/* ESR bits (488.2 --10). */
#define ESR_PON 0x80u
#define ESR_URQ 0x40u
#define ESR_CME 0x20u
#define ESR_EXE 0x10u
#define ESR_DDE 0x08u
#define ESR_QYE 0x04u
#define ESR_RQC 0x02u
#define ESR_OPC 0x01u

/* STB bits: ESB 0x20, MAV 0x10 (B6/RQS handled by the core SPAS path). */
#define STB_ESB 0x20u
#define STB_MAV 0x10u

enum { WAIT_NONE, WAIT_WAI, WAIT_QUERY, WAIT_TEST };

static uint8_t summaries(const gpib_4882_t *m) {
    uint8_t result = 0;
    for (unsigned i = 0; i < m->source_count; ++i) {
        const gpib_4882_source_t *s = &m->sources[i];
        if (s->queue ? s->fifo.count != 0 : (s->reg.events & s->reg.enable) != 0)
            result |= s->summary;
    }
    return result;
}

static void clear_sources(gpib_4882_t *m) {
    for (unsigned i = 0; i < m->source_count; ++i) {
        gpib_4882_source_t *s = &m->sources[i];
        if (s->queue) s->fifo.head = s->fifo.count = 0;
        else s->reg.events = 0;
    }
}

static void update_status(gpib_4882_t *m, bool assembling) {
    /* 11.2.1 / 11.3.3. Only a complete response is available for
     * transfer. The serial poll bit is never part of these summaries. */
    bool esb = (m->esr & m->ese) != 0;
    bool mav = !m->waiting && m->resp_len > 0u;
    m->stb = (uint8_t)(summaries(m) | (esb ? STB_ESB : 0u) | (mav ? STB_MAV : 0u));
    uint8_t enabled = (uint8_t)(m->stb & m->sre & 0xBFu);
    m->mss = enabled != 0;
    /* A later *STB? in this message can inspect earlier units. But
     * those bytes are not yet transferable. Do not latch a MAV edge
     * if a later unit suspends execution or discards the response. */
    if (assembling) enabled &= (uint8_t)~STB_MAV;
    /* Track individual enabled summaries, including a re-enable
     * within a single feed. An MSS falling edge cancels queued reqt. */
    if (!enabled) m->reqt = false;
    else if (enabled & ~m->enabled) m->reqt = true;
    m->enabled = enabled;
    m->stb_dirty = true;
    MSG(gpib_msg_status(m, false));
}

static void stb_recompute(gpib_4882_t *m) {
    update_status(m, false);
}

void gpib_4882_user_request(gpib_4882_t *m) {
    m->esr |= ESR_URQ;
    stb_recompute(m);
}

void gpib_4882_device_error(gpib_4882_t *m) {
    MSG_ASYNC(m, -300);
    m->esr |= ESR_DDE;
    stb_recompute(m);
}

gpib_status_t gpib_4882_report_error(gpib_4882_t *m, int16_t code) {
    if (!m || code == -350 || (code <= 0 && (code > -100 || code < -499))) return GPIB_INVALID_ARGUMENT;
    MSG_ASYNC(m, code);
    m->esr |= code > 0 ? ESR_DDE : code <= -400 ? ESR_QYE :
        code <= -300 ? ESR_DDE : code <= -200 ? ESR_EXE : ESR_CME;
    stb_recompute(m);
    return GPIB_OK;
}

/* One response message at a time. Reserve one byte for NL. */
static void discard_reply(gpib_4882_t *m) {
    m->resp_len = m->resp_sent = 0;
    m->resp_overflow = m->no_data = m->done = false;
}

static void start_message(gpib_4882_t *m) {
    if (m->resp_len || m->no_data) {
        MSG_ASYNC(m, -410);
        m->esr |= ESR_QYE;
        if (m->resp_len) MSG(gpib_msg_output(m, MSG_DISCARD));
    }
    discard_reply(m);
    stb_recompute(m);
}

static bool append_unit(gpib_4882_t *m, const char *s, size_t n) {
    size_t pos = m->resp_len;
    if (m->resp_overflow) return false;
    if (pos + (pos != 0) + n >= sizeof(m->resp)) {
        MSG_COUNT(m, output_overruns);
        MSG(gpib_msg_output(m, MSG_OVERFLOW));
        MSG_ERROR(m, -400);
        discard_reply(m);
        m->resp_overflow = true;
        m->esr |= ESR_QYE;
        return false;
    }
    if (pos) m->resp[pos++] = ';';
    memcpy(m->resp + pos, s, n);
    m->resp_len = (gpib_4882_length_t)(pos + n);
    m->resp[m->resp_len] = '\n';
    MSG(if (m->diag.counts.peak_output <= m->resp_len)
        m->diag.counts.peak_output = (uint16_t)(m->resp_len + 1u));
    return true;
}

static bool numeric_reply(gpib_4882_t *m, int32_t value) {
    char tmp[6]; /* -32767 .. 65535 */
    unsigned v = (unsigned)(value < 0 ? -value : value);
    size_t i = sizeof(tmp);
    do {
        tmp[--i] = (char)('0' + v % 10u);
        v /= 10u;
    } while (v);
    if (value < 0) tmp[--i] = '-';
    return append_unit(m, tmp + i, sizeof(tmp) - i);
}

static gpib_4882_source_t *source(gpib_4882_t *m, uint8_t summary) {
    for (unsigned i = 0; i < m->source_count; ++i)
        if (m->sources[i].summary == summary) return &m->sources[i];
    return NULL;
}

bool gpib_4882_bind_sources(gpib_4882_t *m, gpib_4882_source_t *sources, size_t count) {
    if (!m || m->sources || !sources || !count || count > 5) return false;
    uint8_t used = 0x70u; /* MAV, ESB and MSS/RQS are reserved */
    for (size_t i = 0; i < count; ++i) {
        gpib_4882_source_t *s = &sources[i];
        uint8_t bit = s->summary;
        if (!bit || (bit & (bit - 1u)) || (used & bit)) return false;
        used |= bit;
        if (s->queue) {
            if (!s->fifo.items || !s->fifo.capacity) return false;
        } else if (!(s->reg.rising | s->reg.falling)) return false;
    }
    m->sources = sources;
    m->source_count = (uint8_t)count;
    clear_sources(m);
    for (size_t i = 0; i < count; ++i) {
        gpib_4882_source_t *s = &sources[i];
        if (s->queue) continue;
        s->reg.condition = 0;
        s->reg.enable = s->reg.programmable ? 0 : (uint16_t)(s->reg.rising | s->reg.falling);
    }
    stb_recompute(m);
    return true;
}

bool gpib_4882_condition(gpib_4882_t *m, uint8_t summary, uint16_t value) {
    gpib_4882_source_t *s = source(m, summary);
    if (!s || s->queue) return false;
    value &= (uint16_t)(s->reg.rising | s->reg.falling);
    uint16_t delta = s->reg.condition ^ value;
    s->reg.events |= (uint16_t)(delta & ((value & s->reg.rising) |
                                        (s->reg.condition & s->reg.falling)));
    s->reg.condition = value;
    stb_recompute(m);
    return true;
}

bool gpib_4882_enable(gpib_4882_t *m, uint8_t summary, uint16_t mask) {
    gpib_4882_source_t *s = source(m, summary);
    if (!s || s->queue || !s->reg.programmable) return false;
    s->reg.enable = (uint16_t)(mask & (s->reg.rising | s->reg.falling));
    stb_recompute(m);
    return true;
}

bool gpib_4882_enqueue(gpib_4882_t *m, uint8_t summary, uint16_t item) {
    gpib_4882_source_t *s = source(m, summary);
    if (!s || !s->queue) return false;
    if (s->fifo.count == s->fifo.capacity) {
        MSG_COUNT(m, fifo_rejects);
        MSG_EVENT(m, MSG_FIFO, summary, MSG_FULL, s->fifo.count);
        return false;
    }
    uint32_t tail = (uint32_t)s->fifo.head + s->fifo.count;
    if (tail >= s->fifo.capacity) tail -= s->fifo.capacity;
    s->fifo.items[tail] = item;
    ++s->fifo.count;
    MSG_EVENT(m, MSG_FIFO, summary, MSG_PUSH, s->fifo.count);
    stb_recompute(m);
    return true;
}

/* The device's own parser calls this for one standalone query. Transfer
 * ownership to the Output Queue before destructively reading a source. */
bool gpib_4882_source_query(gpib_4882_t *m, uint8_t summary, gpib_4882_read_t kind) {
    gpib_4882_source_t *s = source(m, summary);
    if (!s || m->waiting || m->line_len || m->line_suppressed ||
        m->resp_len || m->no_data) return false;
    uint16_t value;
    if (s->queue) {
        if (kind != GPIB_4882_FIFO || !s->fifo.count) return false;
        value = s->fifo.items[s->fifo.head];
    } else {
        switch (kind) {
        case GPIB_4882_CONDITION: value = s->reg.condition; break;
        case GPIB_4882_EVENTS: value = s->reg.events; break;
        case GPIB_4882_ENABLE: value = s->reg.enable; break;
        default: return false;
        }
    }
    discard_reply(m);
    if (!numeric_reply(m, value)) return false;
    if (kind == GPIB_4882_EVENTS) s->reg.events = 0;
    if (s->queue) {
        if (++s->fifo.head == s->fifo.capacity) s->fifo.head = 0;
        --s->fifo.count;
        MSG_EVENT(m, MSG_FIFO, summary, MSG_POP, s->fifo.count);
    }
    MSG(gpib_msg_output(m, MSG_READY));
    stb_recompute(m);
    return true;
}

static bool space(char c) {
    return (unsigned char)c <= 32u && c != '\n';
}

static bool digit(char c) {
    return c >= '0' && c <= '9';
}

static void trim(const char **p, size_t *n) {
    while (*n && space(**p)) { ++*p; --*n; }
    while (*n && space((*p)[*n - 1])) --*n;
}

/* Decimal program data for the integer-valued common commands. At most
 * five significant whole digits and one rounding digit are needed.
 * Keep the decimal point relative to the first nonzero digit. Never
 * scale by an untrusted exponent or depend on floating point/locale. */
static uint8_t decimal(const char *p, size_t n, uint16_t *value) {
    trim(&p, &n);
    size_t i = 0;
    bool neg = n && p[0] == '-';
    if (neg || (n && p[0] == '+')) ++i;
    bool dot = false, any = false;
    int point = 0, used = 0;
    uint8_t d[6] = {0};
    for (; i < n; ++i) {
        if (p[i] == '.' && !dot) {
            dot = true;
            continue;
        }
        if (!digit(p[i])) break;
        any = true;
        if (!dot) ++point;
        if (used == 0 && p[i] == '0') --point;
        else if (used < 6) d[used++] = (uint8_t)(p[i] - '0');
    }
    if (!any) return ESR_CME;
    while (i < n && space(p[i])) ++i;
    if (i < n) {
        if (p[i] != 'E' && p[i] != 'e') return ESR_CME;
        ++i;
        while (i < n && space(p[i])) ++i;
        bool minus = i < n && p[i] == '-';
        if (minus || (i < n && p[i] == '+')) ++i;
        if (i == n) return ESR_CME;
        int32_t exponent = 0;
        for (; i < n; ++i) {
            if (!digit(p[i])) return ESR_CME;
            exponent = exponent * 10 + (p[i] - '0');
            if (exponent > 32000) return ESR_CME;
        }
        point += minus ? -exponent : exponent;
    }
    if (!used || point < 0) {
        *value = 0;
        return 0;
    }
    if (point > 5) return ESR_EXE;
    uint32_t v = 0;
    for (int k = 0; k < point; ++k) v = v * 10u + d[k];
    if (d[point] >= 5u) ++v;
    if (v > 65535u || (neg && v)) return ESR_EXE;
    *value = (uint16_t)v;
    return 0;
}

static uint8_t pcb_number(const char *p, size_t n, uint8_t *value) {
    uint16_t address;
    uint8_t error = decimal(p, n, &address);
    if (error) return error;
    if (address > 30) return ESR_EXE;
    *value = (uint8_t)address;
    return 0;
}

void gpib_4882_raise_rqc(gpib_4882_t *m) {
    if (!m || !m->controller_capable || GPIB_CFG_ROLE != GPIB_ROLE_CONTROLLER)
        return;
    m->esr |= ESR_RQC;
    stb_recompute(m);
}

/* 488.2 7.6: common-command mnemonics are case-INsensitive
 * ("*idn?" == "*IDN?"). Four ASCII letters, upper-cased pairwise. */
static bool ci4(const char *a, const char *b) {
    for (int i = 0; i < 4; i++) {
        char x = a[i];
        char y = b[i];
        if (x >= 'a' && x <= 'z') {
            x = (char)(x - 'a' + 'A');
        }
        if (y >= 'a' && y <= 'z') {
            y = (char)(y - 'a' + 'A');
        }
        if (x != y) {
            return false;
        }
    }
    return true;
}

static bool valid_id(const char *s) {
    if (!s) return false;
    unsigned commas = 0;
    bool data = false;
    for (size_t i = 0; s[i]; ++i) {
        unsigned char c = (unsigned char)s[i];
        if (i == 72 || c < 32 || c > 126 || c == ';') return false;
        if (c == ',') {
            if (!data || ++commas > 3) return false;
            data = false;
        } else if (c != ' ') data = true;
    }
    return commas == 3 && data;
}

static uint8_t status_byte(const gpib_4882_t *m) {
    return (uint8_t)(m->stb | (m->mss ? 0x40u : 0u));
}

static bool pp1(const gpib_4882_t *m) {
    return m->ops && m->ops->pp_capable;
}

bool gpib_4882_ist(const gpib_4882_t *m) {
    uint16_t source = (uint16_t)((uint16_t)m->pp_conditions << 8) | status_byte(m);
    return pp1(m) && (source & m->pre) != 0;
}

void gpib_4882_set_conditions(gpib_4882_t *m, uint8_t conditions) {
    m->pp_conditions = conditions;
    m->stb_dirty = true;
    MSG(gpib_msg_status(m, false)); /* publish also refreshes ist */
}

/* A ticket identifies one invocation, not a physical channel. Slots
 * may be reused by a resumed command before finish() returns. */
static void retire_all(gpib_4882_sync_t *sync) {
    if (!sync) return;
    memset(sync->tickets, 0, sync->capacity * sizeof(*sync->tickets));
    sync->selected = 0;
}

bool gpib_4882_bind_sync(gpib_4882_t *m, gpib_4882_sync_t *sync) {
    if (!m || !sync || m->sync || !sync->tickets || !sync->capacity ||
        sync->capacity > 32 || m->waiting || m->pending || m->line_len ||
        (sync->trigger && m->ops && m->ops->trigger)) return false;
    m->sync = sync;
    sync->serial = 0;
    retire_all(sync);
    return true;
}

bool gpib_4882_nop(const gpib_4882_t *m) {
    return !m->pending && (!m->sync || !m->sync->selected);
}

static unsigned slot(const gpib_4882_sync_t *sync, uint32_t ticket) {
    unsigned i = 0;
    while (i < sync->capacity && sync->tickets[i] != ticket) ++i;
    return i;
}

uint32_t gpib_4882_begin(gpib_4882_t *m, bool selected) {
    gpib_4882_sync_t *sync = m ? m->sync : NULL;
    if (!sync) return 0;
    unsigned i = slot(sync, 0);
    if (i == sync->capacity) return 0;
    /* Skip zero and live tickets even at 32-bit wrap. */
    do { ++sync->serial; }
    while (!sync->serial || slot(sync, sync->serial) != sync->capacity);
    sync->tickets[i] = sync->serial;
    if (selected) sync->selected |= UINT32_C(1) << i;
    return sync->serial;
}

static void retire(gpib_4882_sync_t *sync, unsigned i) {
    sync->tickets[i] = 0;
    sync->selected &= ~(UINT32_C(1) << i);
}

static bool has_trigger(const gpib_4882_t *m) {
    return (m->sync && m->sync->trigger) || (m->ops && m->ops->trigger);
}

static uint8_t trigger(gpib_4882_t *m) {
    if (m->sync && m->sync->trigger) {
        uint32_t ticket = gpib_4882_begin(m, true);
        if (!ticket) return ESR_EXE;
        gpib_4882_trigger_result_t r = m->sync->trigger(m->sync->user, ticket);
        if (r == GPIB_4882_TRIGGER_PENDING) return 0;
        retire(m->sync, slot(m->sync, ticket));
        return r == GPIB_4882_TRIGGER_DONE ? 0 : ESR_EXE;
    }
    if (!m->ops || !m->ops->trigger) return ESR_CME;
    switch (m->ops->trigger(m->ops->user)) {
    case GPIB_4882_TRIGGER_DONE: return 0;
    case GPIB_4882_TRIGGER_PENDING:
        m->pending = true;
        return 0;
    default: return ESR_EXE;
    }
}

static void test_result(gpib_4882_t *m, int32_t result) {
    if (result < -32767 || result > 32767) {
        m->esr |= ESR_DDE;
        MSG_ERROR(m, -300);
        result = -1; /* invalid callback result cannot indicate success */
    }
    if (numeric_reply(m, result)) m->no_data = false;
}

static void self_test(gpib_4882_t *m) {
    int32_t result = -1;
    if (m->ops && m->ops->self_test) {
        if (!m->ops->self_test(m->ops->user, ++m->test_token, &result)) {
            m->waiting = WAIT_TEST;
            return;
        }
    } else {
        /* Built-in test is intentionally local to this module. */
        if (!valid_id(m->idn)) result = 1;
        else if ((m->sre | m->stb) & 0x40u) result = 2;
        else if (m->resp_len >= sizeof(m->resp) || m->resp_sent > m->resp_len)
            result = 3;
        else result = 0;
    }
    test_result(m, result);
}

static uint8_t failure(gpib_4882_t *m, uint8_t bits, int16_t code) {
    (void)m;
    (void)code;
    MSG_ERROR(m, code);
    return bits;
}

static uint8_t numeric_error(gpib_4882_t *m, uint8_t bits, size_t n) {
    return failure(m, bits, bits == ESR_EXE ? -222 : n ? -120 : -109);
}

static uint8_t query_args(gpib_4882_t *m, size_t args) {
    uint8_t error = 0;
    if (m->indefinite) error |= failure(m, ESR_QYE, -440);
    if (args) error |= failure(m, ESR_CME, -108);
    return error;
}

/* Only these headers constitute known queries, even if the data is bad. */
static uint8_t query(gpib_4882_t *m, const char *mn, size_t args) {
    uint16_t v = 0;
    bool idn = ci4(mn, "*IDN");
    bool esr = ci4(mn, "*ESR");
    bool test = ci4(mn, "*TST");
    bool opc = ci4(mn, "*OPC");
    if (esr) v = m->esr;
    else if (ci4(mn, "*ESE")) v = m->ese;
    else if (ci4(mn, "*SRE")) v = m->sre;
    else if (ci4(mn, "*STB")) v = status_byte(m);
    else if (pp1(m) && ci4(mn, "*PRE")) v = m->pre;
    else if (pp1(m) && ci4(mn, "*IST")) v = gpib_4882_ist(m);
    else if (opc) v = 1;
    else if (!test && !idn) return failure(m, ESR_CME, -113);

    if (!m->resp_len && !m->resp_overflow) m->no_data = true;
    if (m->indefinite || args) return query_args(m, args);
    if (idn) {
        if (!m->idn[0]) return failure(m, ESR_DDE, -300);
        m->indefinite = true;
        if (append_unit(m, m->idn, strlen(m->idn))) m->no_data = false;
    } else if (test) {
        self_test(m);
    } else if (opc && !gpib_4882_nop(m)) {
        m->waiting = WAIT_QUERY;
    } else if (numeric_reply(m, v)) {
        m->no_data = false;
        if (esr) m->esr = 0;
    }
    return 0;
}

#if GPIB_CFG_SCPI_QUERIES
/* Only the absolute error query subset. No inherited SCPI paths. */
static bool keyword(const char **p, size_t *n, const char *word, size_t short_len) {
    size_t i = 0;
    while (i < *n && word[i]) {
        char c = (*p)[i];
        if (c >= 'a' && c <= 'z') c = (char)(c - 'a' + 'A');
        if (c != word[i]) break;
        ++i;
    }
    if (i != short_len && word[i]) return false;
    *p += i;
    *n -= i;
    return true;
}

static int system_header(const char *p, size_t n) {
    if (!n || p[n - 1] != '?') return 0;
    --n;
    if (n && *p == ':') { ++p; --n; }
    if (!keyword(&p, &n, "SYSTEM", 4) || !n || *p != ':') return 0;
    ++p;
    --n;
    if (!keyword(&p, &n, "ERROR", 3)) return 0;
    if (!n) return 1;
    if (*p != ':') return 0;
    ++p;
    --n;
    if (keyword(&p, &n, "NEXT", 4)) return n ? 0 : 1;
    return keyword(&p, &n, "COUNT", 4) && !n ? 2 : 0;
}

static const char *error_text(int16_t code) {
    switch (code) {
    case 0: return "No error";
    case -100: return "Command error";
    case -102: return "Syntax error";
    case -105: return "GET not allowed";
    case -108: return "Parameter not allowed";
    case -109: return "Missing parameter";
    case -113: return "Undefined header";
    case -120: return "Numeric data error";
    case -151: return "Invalid string";
    case -161: return "Invalid block";
    case -200: return "Execution error";
    case -222: return "Data out of range";
    case -300: return "Device error";
    case -350: return "Queue overflow";
    case -400: return "Query error";
    case -410: return "Query interrupted";
    case -420: return "Query unterminated";
    case -440: return "Query after indefinite response";
    default: return "Application error";
    }
}

static uint8_t system_error(gpib_4882_t *m, int which, size_t args) {
    if (!m->resp_len && !m->resp_overflow) m->no_data = true;
    if (m->indefinite || args) return query_args(m, args);
    if (which == 2) {
        if (numeric_reply(m, m->diag.count)) m->no_data = false;
        return 0;
    }
    gpib_4882_error_t item = {0};
    bool present = gpib_4882_error_peek(m, 0, &item) == GPIB_OK;
    /* Format a single response unit before committing any destructive read. */
    char buf[64];
    size_t pos = 6;
    unsigned value = (unsigned)(item.code < 0 ? -item.code : item.code);
    do {
        buf[--pos] = (char)('0' + value % 10u);
        value /= 10u;
    } while (value);
    if (item.code < 0) buf[--pos] = '-';
    const char *text = error_text(item.code);
    size_t len = strlen(text);
    if (len > sizeof(buf) - 9u) return failure(m, ESR_DDE, -300);
    buf[6] = ',';
    buf[7] = '"';
    memcpy(buf + 8, text, len);
    buf[8 + len] = '"';
    if (append_unit(m, buf + pos, 9u + len - pos)) {
        m->no_data = false;
        if (present) (void)gpib_4882_error_pop(m, &item);
    }
    return 0;
}
#endif

#if GPIB_CFG_DIAG_LEVEL >= 2
/* Emit an allow-listed identifier. Never place arguments or arbitrary
 * header bytes in the trace, even on an invalid command. */
static const char *const headers[] = {
    "UNKNOWN", "*CLS", "*ESE", "*ESR", "*IDN", "*OPC", "*RST", "*SRE",
    "*STB", "*TST", "*WAI", "*TRG", "*PRE", "*IST", "*PCB", "*DLF", "*AAD"
};
const char *gpib_msg_header(unsigned index) {
    if (index == 253) return "SYST:ERR";
    if (index == 254) return "SYST:ERR:COUN";
    return index < sizeof(headers) / sizeof(*headers) ? headers[index] : headers[0];
}

static unsigned header_id(const char *p, size_t n) {
    bool q = n && p[n - 1] == '?';
#if GPIB_CFG_SCPI_QUERIES
    int system = system_header(p, n);
    if (system) return 0x100u | (252u + (unsigned)system);
#endif
    if (n == 4u + q && p[0] == '*')
        for (unsigned i = 1; i < sizeof(headers) / sizeof(*headers); ++i)
            if (ci4(p, headers[i])) return i | (q ? 0x100u : 0u);
    return q ? 0x100u : 0;
}
#endif

static uint8_t exec_unit(gpib_4882_t *m, const char *mn, size_t len, bool sole) {
    trim(&mn, &len);
    size_t h = 0;
    while (h < len && !space(mn[h])) ++h;
#if GPIB_CFG_DIAG_LEVEL >= 2
    if (m->diag.emit)
        MSG_EVENT(m, MSG_UNIT, m->diag.offset, header_id(mn, h), m->diag.message);
#endif
    const char *p = mn + h;
    size_t n = len - h;
    trim(&p, &n);
    if (h == 5 && mn[4] == '?') return query(m, mn, n);
#if GPIB_CFG_SCPI_QUERIES
    int system = system_header(mn, h);
    if (system) return system_error(m, system, n);
#endif
    if (h != 4) return failure(m, ESR_CME, h ? -113 : -102);
    if (m->aad.phase == AA_NORMAL && (ci4(mn, "*DLF") || ci4(mn, "*AAD"))) {
        if (n) return failure(m, ESR_CME, -108);
        if (!m->aad.first || !sole) return failure(m, ESR_EXE, -200);
        m->aad.phase = ci4(mn, "*DLF") ? AA_DISABLED : AA_STX;
        m->aad.rsv = false;
        return 0;
    }
    if (ci4(mn, "*PCB") && m->controller_capable &&
        GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER) {
        size_t k = 0;
        while (k < n && p[k] != ',') ++k;
        gpib_address_t a = { .secondary_present = k < n };
        uint8_t error = pcb_number(p, k, &a.primary);
        if (k < n) error |= pcb_number(p+k+1, n-k-1, &a.secondary);
        /* Malformed syntax takes precedence over range checking. */
        if (error & ESR_CME) error = ESR_CME;
        m->pcb_valid = error == 0;
        if (m->pcb_valid) m->pcb = a;
        return error ? numeric_error(m, error, n) : 0;
    }
    bool pre = pp1(m) && ci4(mn, "*PRE");
    if (pre || ci4(mn, "*ESE") || ci4(mn, "*SRE")) {
        uint16_t arg;
        uint8_t error = decimal(p, n, &arg);
        if (error) return numeric_error(m, error, n);
        if (pre) m->pre = arg;
        else if (arg > 255u) return failure(m, ESR_EXE, -222);
        else if (ci4(mn, "*ESE")) m->ese = (uint8_t)arg;
        else m->sre = (uint8_t)(arg & 0xBFu);
        return 0;
    }
    if (n) {
        bool known = ci4(mn, "*CLS") || ci4(mn, "*OPC") || ci4(mn, "*RST") ||
                     ci4(mn, "*WAI") || ci4(mn, "*TRG");
        return failure(m, ESR_CME, known ? -108 : -113);
    }
    if (ci4(mn, "*CLS")) {
        ERRORS(m->diag.count = m->diag.head = 0);
        m->esr = 0;
        clear_sources(m);
        m->opc_armed = false;
    } else if (ci4(mn, "*OPC")) {
        if (!gpib_4882_nop(m)) m->opc_armed = true;
        else m->esr |= ESR_OPC;
    } else if (ci4(mn, "*WAI")) {
        if (!gpib_4882_nop(m)) m->waiting = WAIT_WAI;
    } else if (ci4(mn, "*RST")) {
        /* Annex D, Table D-5. The return destination is a common
         * setting. The interface's own address belongs to the core. */
        m->pcb_valid = false;
        m->pcb = (gpib_address_t){0};
        m->opc_armed = false;
        m->pending = false;
        retire_all(m->sync);
        if (m->ops && m->ops->reset) m->ops->reset(m->ops->user);
    } else if (ci4(mn, "*TRG")) {
        uint8_t error = trigger(m);
        return error ? failure(m, error, error == ESR_CME ? -113 : -200) : 0;
    } else return failure(m, ESR_CME, -113);
    return 0;
}

enum { TEXT, HASH, LENGTH, BLOCK, INDEFINITE, INDEF_NL, SINGLE, DOUBLE };

static void reset_input(gpib_4882_t *m) {
    m->waiting = WAIT_NONE;
    m->indefinite = false;
    m->line_len = m->length_digits = 0;
    m->line_suppressed = false;
    m->framing = TEXT;
    m->block_left = 0;
}

/* A suspended command owns the original input buffer. resume_at points
 * past that unit, never back to it. Do not expose a premature RMT. */
static void exec_line(gpib_4882_t *m, size_t start) {
    while (start <= m->line_len) {
        size_t end = start;
        while (end < m->line_len && m->line_buf[end] != ';') ++end;
        ERRORS(m->diag.offset = (uint16_t)start);
        MSG_COUNT(m, units);
        uint8_t error = exec_unit(m, m->line_buf + start, end - start,
                                  start == 0 && end == m->line_len);
        m->aad.first = false;
        m->esr |= error;
        update_status(m, true);
        if (m->waiting) {
            m->resume_at = (gpib_4882_length_t)(end + 1);
            MSG_COUNT(m, waits);
            MSG_EVENT(m, MSG_WAIT, m->waiting, m->resume_at, m->diag.message);
            return;
        }
        if ((error & ESR_CME) || end == m->line_len) break;
        start = end + 1;
    }
    if (m->resp_len) MSG(gpib_msg_output(m, MSG_READY));
    reset_input(m);
    stb_recompute(m);
}

static void resume(gpib_4882_t *m) {
    MSG_COUNT(m, resumes);
    MSG_EVENT(m, MSG_WAIT, WAIT_NONE, m->resume_at, m->diag.message);
    m->waiting = WAIT_NONE;
    update_status(m, true);
    exec_line(m, m->resume_at);
}

static void check_completion(gpib_4882_t *m) {
    if (!gpib_4882_nop(m)) return;
    if (m->opc_armed) {
        m->opc_armed = false;
        m->esr |= ESR_OPC;
        stb_recompute(m);
    }
    if (m->waiting == WAIT_QUERY && numeric_reply(m, 1)) m->no_data = false;
    if (m->waiting == WAIT_QUERY || m->waiting == WAIT_WAI) resume(m);
}

void gpib_4882_set_pending(gpib_4882_t *m, bool pending) {
    m->pending = pending;
    check_completion(m);
}

bool gpib_4882_finish(gpib_4882_t *m, uint32_t ticket, gpib_4882_completion_t result) {
    if (!m || !m->sync || !ticket ||
        (result != GPIB_4882_COMPLETE && result != GPIB_4882_ABORT &&
         result != GPIB_4882_EXEC_ERROR)) return false;
    unsigned i = slot(m->sync, ticket);
    if (i == m->sync->capacity) return false;
    retire(m->sync, i);
    /* A resumed *ESR? must see both EXE and any new OPC event. */
    if (result == GPIB_4882_EXEC_ERROR) {
        MSG_ASYNC(m, -200);
        m->esr |= ESR_EXE;
        stb_recompute(m);
    }
    check_completion(m);
    return true;
}

bool gpib_4882_test_done(gpib_4882_t *m, uint32_t token, int32_t result) {
    if (m->waiting != WAIT_TEST || token != m->test_token) return false;
    test_result(m, result);
    resume(m);
    return true;
}

bool gpib_4882_holdoff(const gpib_4882_t *m) {
    return m->waiting == WAIT_WAI;
}

static void interrupt_query(gpib_4882_t *m) {
    if (m->waiting == WAIT_QUERY || m->waiting == WAIT_TEST) {
        m->esr |= ESR_QYE;
        /* start_message logs an existing partial response/no_data once. */
        if (!m->resp_len && !m->no_data) MSG_ERROR(m, -410);
        reset_input(m);
    }
}

static void suppress(gpib_4882_t *m, int16_t code) {
    (void)code;
    if (!m->line_suppressed) {
        ERRORS(gpib_msg_error(m, code, m->line_len));
        MSG(gpib_msg_input(m, true));
    }
    m->aad.first = false;
    m->line_suppressed = true;
    m->esr |= ESR_CME;
    stb_recompute(m);
}

/* No implemented common command accepts a string or arbitrary block.
 * Retain its introducer as invalid data and shield the contents, even
 * after overflow. A doubled quote closes and immediately reopens the
 * same delimiter. NL inside a quoted string is a format effector. */
static bool shielded(gpib_4882_t *m, char c) {
    switch (m->framing) {
    case SINGLE:
    case DOUBLE:
        if (c == (m->framing == SINGLE ? '\'' : '"')) m->framing = TEXT;
        return true;
    case HASH:
        m->framing = TEXT;
        if (digit(c)) {
            m->length_digits = (uint8_t)(c - '0');
            m->framing = m->length_digits ? LENGTH : INDEFINITE;
            return true;
        }
        break;
    case LENGTH:
        if (digit(c)) {
            m->block_left = 10u * m->block_left + (unsigned)(c - '0');
            if (--m->length_digits == 0) m->framing = m->block_left ? BLOCK : TEXT;
            return true;
        }
        m->framing = TEXT;
        m->block_left = 0;
        suppress(m, -161);
        break;
    case BLOCK:
        if (--m->block_left == 0) m->framing = TEXT;
        return true;
    case INDEFINITE:
    case INDEF_NL:
        m->framing = c == '\n' ? INDEF_NL : INDEFINITE;
        return true;
    default:
        break;
    }
    if (c == '#') m->framing = HASH;
    if (c == '\'') m->framing = SINGLE;
    if (c == '"') m->framing = DOUBLE;
    return false;
}

static size_t receive(gpib_4882_t *m, const char *bytes, size_t n, bool *executed) {
    for (size_t k = 0; k < n; ++k) {
        if (gpib_4882_holdoff(m) || m->aad.phase >= AA_DISABLED) return k;
        interrupt_query(m);
        if (!m->line_len && !m->line_suppressed) {
            start_message(m);
            ERRORS(++m->diag.message);
        }
        char c = (char)((unsigned char)bytes[k] & 0x7Fu);
        if (shielded(m, c)) continue;
        if (c == '\n') {
            *executed |= gpib_4882_feed_end(m);
        } else if (!m->line_suppressed) {
            if (m->line_len < GPIB_4882_INPUT_LIMIT) {
                m->line_buf[m->line_len++] = c;
                MSG(if (m->line_len > m->diag.counts.peak_input)
                    m->diag.counts.peak_input = m->line_len);
            } else {
                MSG_COUNT(m, input_overruns);
                suppress(m, -100);
            }
        }
    }
    return n;
}

size_t gpib_4882_accept(gpib_4882_t *m, const char *bytes, size_t n) {
    bool executed = false;
    return receive(m, bytes, n, &executed);
}

bool gpib_4882_feed(gpib_4882_t *m, const char *bytes, size_t n) {
    bool executed = false;
    return receive(m, bytes, n, &executed) == n && executed;
}

bool gpib_4882_feed_end(gpib_4882_t *m) {
    if (m->waiting) return false;
    if (m->framing != TEXT && m->framing != INDEF_NL)
        suppress(m, m->framing == SINGLE || m->framing == DOUBLE ? -151 : -161);
    bool executed = m->line_len && !m->line_suppressed;
    if (executed) {
        MSG(gpib_msg_input(m, false));
        exec_line(m, 0);
    } else reset_input(m);
    return executed;
}

void gpib_4882_device_clear(gpib_4882_t *m) {
    if (m->aad.phase >= AA_NORMAL) {
        m->aad.phase = AA_NORMAL;
        m->aad.first = true;
        m->aad.rsv = false;
    }
    if (m->resp_len) MSG(gpib_msg_output(m, MSG_CLEAR));
    m->opc_armed = false;
    reset_input(m);
    discard_reply(m);
    stb_recompute(m);
}

bool gpib_4882_get(gpib_4882_t *m) {
    if (gpib_4882_holdoff(m) || m->aad.phase >= AA_STX) return false;
    interrupt_query(m);
    if (m->line_len || m->line_suppressed) {
        suppress(m, -105);
        return false;
    }
    start_message(m);
    if (!has_trigger(m)) return true;
    uint8_t error = trigger(m);
    if (error) MSG_ASYNC(m, -200);
    m->esr |= error;
    stb_recompute(m);
    return !error;
}

bool gpib_4882_talk_request(gpib_4882_t *m) {
    if (m->aad.phase >= AA_STX) return false;
    if (m->waiting) return false;
    if (m->resp_len) return true;
    if (!m->done && !m->no_data) {
        MSG_ASYNC(m, -420);
        reset_input(m);
        m->esr |= ESR_QYE;
        stb_recompute(m);
    }
    return false;
}

void gpib_4882_init(gpib_4882_t *m, const char *idn) {
    gpib_4882_init_ex(m, idn, NULL);
}

void gpib_4882_init_ex(gpib_4882_t *m, const char *idn, const gpib_4882_ops_t *ops) {
    memset(m, 0, sizeof(*m));
    ERRORS(m->diag.offset = UINT16_MAX);
    m->ops = ops;
    m->controller_capable = GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER;
    if (valid_id(idn)) memcpy(m->idn, idn, strlen(idn) + 1);
    /* 488.2 11.5.1: Power-On sets the PON event bit -- the status model
     * starts with a reportable event (final audit: PON was missing). */
    m->esr |= ESR_PON;
    stb_recompute(m);
}

const char *gpib_4882_response(const gpib_4882_t *m, size_t *len) {
    *len = m->waiting ? 0 : m->resp_len;
    return *len > 0u ? m->resp : NULL;
}

void gpib_4882_response_consumed(gpib_4882_t *m) {
    if (m->waiting || !m->resp_len) return;
    MSG(gpib_msg_output(m, MSG_DONE));
    discard_reply(m);
    m->done = true;
    stb_recompute(m);
}

const char *gpib_4882_wire(const gpib_4882_t *m, size_t *len) {
    *len = !m->waiting && m->resp_len ? (size_t)m->resp_len + 1u - m->resp_sent : 0;
    return *len ? m->resp + m->resp_sent : NULL;
}

bool gpib_4882_confirm(gpib_4882_t *m, size_t sent) {
    size_t left;
    if (!gpib_4882_wire(m, &left) || sent > left) {
        MSG_COUNT(m, rejected_confirms);
        MSG_EVENT(m, MSG_REJECT, left, 0, sent > UINT32_MAX ? UINT32_MAX : sent);
        return false;
    }
    if (sent == left) gpib_4882_response_consumed(m);
    else if (sent) {
        m->resp_sent = (gpib_4882_length_t)(m->resp_sent + sent);
        MSG(gpib_msg_output(m, MSG_PROGRESS));
    }
    return true;
}
