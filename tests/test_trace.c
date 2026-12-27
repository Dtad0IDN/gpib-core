#include <string.h>

#include "gpib/gpib.h"
#include "gpib/gpib_port.h"
#include "gpib/gpib_storage.h"
#include "mock_port.h"
#include "gpib/gpib_diag.h"
#include "test_util.h"
#include "../src/gpib_internal.h"
#include "../src/message_internal.h"

static uint8_t s_tx[64];

static void start_mock(gpib_context_t *ctx, mock_port_t *m) {
    gpib_init_params_t p;
    mock_init(m);
    memset(&p, 0, sizeof(p));
    p.system_controller = true;
    p.own_address.primary = 5;
    p.port = &m->base;
    CHECK(gpib_init(ctx, &p) == GPIB_OK);
    CHECK(gpib_start(ctx) == GPIB_OK);
    memset(s_tx, 0x77, sizeof(s_tx));
}

#if GPIB_CFG_DIAG_LEVEL >= 1
static gpib_request_t make_write(size_t len) {
    gpib_request_t r;
    memset(&r, 0, sizeof(r));
    r.kind = GPIB_REQ_WRITE;
    r.address.primary = 6;
    r.tx_data = s_tx;
    r.tx_len = len;
    return r;
}

#if GPIB_CFG_DIAG_LEVEL >= 2 && GPIB_CFG_TRACE_EVENTS >= 16
/* TRC-01: lifecycle and operation events land in the ring in order; dump is
 * non-consuming. */
static void trc_01_ordered_events(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    gpib_request_t r = make_write(8);
    gpib_handle_t t = { 0, 0, 0, 0, 0 };
    gpib_handle_t b = { 0, 0, 0, 0, 0 };
    gpib_trace_event_t ev[16];
    gpib_trace_event_t ev2[16];
    size_t n = 0;
    gpib_trace_info_t info;
    start_mock(&ctx, &m);
    m.bytes_per_transfer = 8;
    CHECK(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_trace_query(&ctx, &info) == GPIB_OK);
    CHECK(info.count >= 8);
    CHECK(info.dropped == 0);
    CHECK(gpib_trace_dump(&ctx, ev, 16, &n) == GPIB_OK);
    CHECK(n == info.count);
    CHECK(n >= 8);
    CHECK(ev[0].kind == (uint16_t)GPIB_TRC_INIT);
    CHECK(ev[1].kind == (uint16_t)GPIB_TRC_START);
    CHECK(ev[2].kind == (uint16_t)GPIB_TRC_SUBMIT);
    CHECK(ev[n - 3].kind == (uint16_t)GPIB_TRC_SHUTDOWN ||
          ev[n - 2].kind == (uint16_t)GPIB_TRC_SHUTDOWN);
    /* Non-consuming: a second dump yields identical records. */
    CHECK(gpib_trace_dump(&ctx, ev2, 16, &n) == GPIB_OK);
    CHECK(memcmp(ev, ev2, n * sizeof(ev[0])) == 0);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

/* TRC-02: ring overflow drops the OLDEST records, counts them and keeps the
 * newest ones. WRITE transactions auto-close at their last block ([P]
 * OPEN-23), so the driver is a sequence of short transactions. */
static void trc_02_wrap_policy(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    gpib_trace_event_t ev[GPIB_CFG_TRACE_EVENTS];
    gpib_trace_info_t info;
    gpib_handle_t t = { 0, 0, 0, 0, 0 };
    size_t n = 0;
    start_mock(&ctx, &m);
    m.bytes_per_transfer = 8;
    for (size_t i = 0; i <= GPIB_CFG_TRACE_EVENTS / 5u; i++) {
        m.now_us = (UINT64_C(1) << 40) + (uint64_t)i;
        gpib_request_t r = make_write(8);
        gpib_handle_t b = { 0, 0, 0, 0, 0 };
        CHECK(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
        CHECK(gpib_process(&ctx) == GPIB_OK);
        CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
        CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    }
    CHECK(gpib_trace_query(&ctx, &info) == GPIB_OK);
    CHECK(info.count == GPIB_CFG_TRACE_EVENTS); /* ring is full */
    CHECK(info.dropped > 0);
    CHECK(gpib_trace_dump(&ctx, ev, GPIB_CFG_TRACE_EVENTS, &n) == GPIB_OK);
    CHECK(n == GPIB_CFG_TRACE_EVENTS);
    REQUIRE(n > 0);
    /* The very first events are gone; the newest record is the last txn ACK. */
    CHECK(ev[0].kind != (uint16_t)GPIB_TRC_INIT);
    CHECK(ev[n - 1].kind == (uint16_t)GPIB_TRC_ACK_TXN);
    CHECK(ev[n - 1].ts_us == m.now_us);
    CHECK(ev[n - 1].a == t.slot);
    CHECK(ev[n - 1].b == (uint16_t)(t.generation + 1u));
    CHECK(ev[n - 1].c == 0u);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

#endif
#if GPIB_CFG_TRACE_EVENTS >= 2
/* TRC-03: faults, quarantine and deadline events are recorded alongside the
 * zombie diagnostics. */
static void trc_03_fault_events(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    gpib_request_t r = make_write(64);
    gpib_handle_t t = { 0, 0, 0, 0, 0 };
    gpib_handle_t b = { 0, 0, 0, 0, 0 };
    gpib_port_event_t pe;
    gpib_trace_event_t ev[GPIB_CFG_TRACE_EVENTS];
    gpib_fault_snapshot_t snap;
    size_t n = 0;
    bool saw_emergency = false;
    bool saw_fault = false;
    start_mock(&ctx, &m);
    CHECK(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK); /* partial */
#if GPIB_CFG_TRACE_EVENTS == 2
    /* Preserve both core events when the later ACCOUNT would evict one. */
    REQUIRE(gpib_diag_exclude(&ctx, GPIB_DIAG_EXEC) == GPIB_OK);
#endif
    pe.type = (uint8_t)GPIB_PEVT_HISTORY_LOST;
    pe.tag = 0;
    pe.data = 0;
    pe.line = 0;
    mock_push_event(&m, pe);
    CHECK(gpib_process(&ctx) == GPIB_OK); /* fault + quarantine */
    CHECK(gpib_get_fault_snapshot(&ctx, &snap) == GPIB_OK);
    CHECK(snap.fault_code == GPIB_FAULT_HISTORY_LOST);
    gpib_diag_report_t first;
    REQUIRE(gpib_diag_snapshot(&ctx, &first) == GPIB_OK);
    CHECK(first.fault == GPIB_FAULT_HISTORY_LOST && first.reason == GPIB_TERM_FAULT);
    CHECK(first.has_action && first.action_state == GPIB_ACTION_ACTIVE);
    CHECK(first.slot == t.slot && first.block == b.slot);
    CHECK(gpib_trace_dump(&ctx, ev, GPIB_CFG_TRACE_EVENTS, &n) == GPIB_OK);
    for (size_t i = 0; i < n; i++) {
        if (ev[i].kind == (uint16_t)GPIB_TRC_QUARANTINE) {
            saw_emergency = true; /* quarantine recorded */
        }
        if (ev[i].kind == (uint16_t)GPIB_TRC_FAULT) {
            saw_fault = true;
        }
    }
    CHECK(saw_emergency);
    CHECK(saw_fault);
    CHECK(gpib_deinit(&ctx) == GPIB_BUSY_RESOURCES); /* pinned forever */
}

#endif
#endif

struct sink {
    bool busy;
    char data[GPIB_DIAG_LINE_MAX + 1];
};

static bool capture(void *user, const char *data, size_t n) {
    struct sink *out = user;
    if (out->busy) return false;
    REQUIRE(n >= 2 && n <= GPIB_DIAG_LINE_MAX);
    REQUIRE(!memcmp(data+n-2, "\r\n", 2));
    memcpy(out->data, data, n);
    out->data[n] = 0;
    return true;
}

static void stream_test(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    gpib_diag_stream_t s = {0};
    struct sink out = {0};
    start_mock(&ctx, &m);
#if GPIB_CFG_DIAG_LEVEL > 0
    gpib_trace_info_t info;
    gpib_diag_stream_t second = {0};
    REQUIRE(gpib_diag_poll(&ctx, NULL, 0, 0, capture, &out) == GPIB_INVALID_ARGUMENT);
    REQUIRE(gpib_diag_exclude(&ctx, GPIB_DIAG_VISA) == GPIB_OK);
    REQUIRE(gpib_trace_query(&ctx, &info) == GPIB_OK);
    size_t before = info.count;
    REQUIRE(gpib_diag_visa(&ctx, 1, UINT32_MAX) == GPIB_OK);
    REQUIRE(gpib_trace_query(&ctx, &info) == GPIB_OK);
    CHECK(info.count == before);
    REQUIRE(gpib_diag_exclude(&ctx, 0) == GPIB_OK);
    while (gpib_diag_poll(&ctx, &s, 0, 0, capture, &out) == GPIB_OK) {}
    second = s;
    m.now_us = UINT64_MAX;
    REQUIRE(gpib_diag_visa(&ctx, UINT32_MAX, UINT32_C(0xbfff0015)) == GPIB_OK);
    out.busy = true;
    CHECK(gpib_diag_poll(&ctx, &s, 0, 0, capture, &out) == GPIB_BUSY_RESOURCES);
    CHECK(s.next == second.next);
    out.busy = false;
    REQUIRE(gpib_diag_poll(&ctx, &s, 0, 0, capture, &out) == GPIB_OK);
    CHECK(strstr(out.data, "us=18446744073709551615 ") != NULL);
    CHECK(strstr(out.data, "lost=0 ev=VISA tag=4294967295 visa_status=0xBFFF0015") != NULL);
    REQUIRE(gpib_diag_poll(&ctx, &second, 0, 0, capture, &out) == GPIB_OK);
    CHECK(s.next == second.next);
    CHECK(gpib_diag_poll(&ctx, &s, 999, 1000, capture, &out) == GPIB_NO_RESULT);
    CHECK(gpib_diag_poll(&ctx, &s, 1000, 1000, capture, &out) == GPIB_OK);
    CHECK(strstr(out.data, "ev=HEARTBEAT") != NULL);
    for (size_t i = 0; i < GPIB_CFG_TRACE_EVENTS + 3u; ++i)
        REQUIRE(gpib_diag_visa(&ctx, (uint32_t)i, UINT32_MAX) == GPIB_OK);
    REQUIRE(gpib_diag_poll(&ctx, &s, 2000, 1000, capture, &out) == GPIB_OK);
    CHECK(strstr(out.data, "lost=3 ev=VISA tag=3 ") != NULL);
    REQUIRE(gpib_diag_poll(&ctx, &s, 2000, 1000, capture, &out) == GPIB_OK);
    CHECK(strstr(out.data, "ev=HEARTBEAT") != NULL);
    while (gpib_diag_poll(&ctx, &s, 2000, 0, capture, &out) == GPIB_OK) {}
    gpib_request_t req = make_write(8);
    gpib_handle_t t, b;
    gpib_result_t result;
    req.deadline_us = 100;
    m.now_us = 200;
    m.bytes_per_transfer = 0;
    REQUIRE(gpib_submit(&ctx, &req, &t, &b) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(gpib_result_peek(&ctx, t, &result) == GPIB_OK);
    CHECK(result.reason == GPIB_TERM_TIMEOUT);
    bool timeout = false;
    while (gpib_diag_poll(&ctx, &s, 2000, 0, capture, &out) == GPIB_OK)
        if (strstr(out.data, "reason=TIMEOUT visa_hint=VI_ERROR_TMO code=0xBFFF0015"))
            timeout = true;
    CHECK(timeout);
    REQUIRE(gpib_result_ack(&ctx, b) == GPIB_OK);
    REQUIRE(gpib_result_ack(&ctx, t) == GPIB_OK);
#else
    CHECK(gpib_diag_poll(&ctx, &s, 1, 0, capture, &out) == GPIB_UNSUPPORTED);
    CHECK(gpib_diag_visa(&ctx, 0, 0) == GPIB_UNSUPPORTED);
    CHECK(gpib_diag_exclude(&ctx, 0) == GPIB_UNSUPPORTED);
#endif
    REQUIRE(gpib_request_shutdown(&ctx) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(gpib_deinit(&ctx) == GPIB_OK);
#if GPIB_CFG_DIAG_LEVEL > 0
    CHECK(gpib_diag_poll(&ctx, &s, 0, 0, capture, &out) == GPIB_INVALID_HANDLE);
    uint64_t previous = s.epoch;
    start_mock(&ctx, &m);
    REQUIRE(gpib_diag_visa(&ctx, 5, UINT32_MAX) == GPIB_OK);
    REQUIRE(gpib_diag_poll(&ctx, &s, 0, 0, capture, &out) == GPIB_OK);
    CHECK(s.epoch != previous);
    REQUIRE(gpib_request_shutdown(&ctx) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(gpib_deinit(&ctx) == GPIB_OK);
#endif
}

#if GPIB_CFG_DIAG_LEVEL > 0
static uint64_t produced(gpib_context_t *ctx) {
    gpib_trace_info_t info;
    REQUIRE(gpib_trace_query(ctx, &info) == GPIB_OK);
    return info.dropped + info.count;
}

static void filter_matrix(void) {
    /* One representative per group, plus both sides of conditional filters.
     * Sample-only events are generated through gpib_diag_sample below. */
    static const struct {
        unsigned mask, level;
        uint16_t kind, b;
        uint32_t c;
        const char *name;
    } cases[] = {
#define ROW(group, level, kind, b, c) {GPIB_DIAG_##group, level, GPIB_TRC_##kind, b, c, " ev=" #kind " "}
        ROW(CORE, 1, FAULT, 0, 0), ROW(CORE, 2, START, 0, 0),
        ROW(EXEC, 1, DEADLINE_EXPIRE, 0, 0), ROW(EXEC, 2, ACCOUNT, 0, 0),
        ROW(TXN, 1, RESULT, GPIB_TERM_TIMEOUT, 0),
        ROW(TXN, 2, RESULT, GPIB_TERM_COMPLETED, 0),
        ROW(PORT, 1, SAMPLE_FAILED, 0, 0), ROW(PORT, 2, SAMPLE_OK, 0, 0),
        ROW(VISA, 1, VISA, 0, 0x80000000u), ROW(VISA, 2, VISA, 0, 0x7fffffffu),
        ROW(PROGRESS, 2, STALL, 0, 0), ROW(RESOURCES, 1, EVENT_DROP, 0, 1),
        ROW(RESOURCES, 2, BLOCK_READY, 0, 0), ROW(MESSAGES, 1, MSG_REJECT, 0, 0),
        ROW(MESSAGES, 2, MSG_IN, 0, 0), ROW(STATUS, 2, MSG_REG, 0, 0),
        ROW(STATUS, 1, MSG_FIFO, MSG_FULL, 1), ROW(STATUS, 2, MSG_FIFO, MSG_PUSH, 1),
        ROW(SCPI, 1, SCPI_OVERFLOW, 0, 2), ROW(SCPI, 1, REMOTE_SCPI, 0xffff, 0),
        ROW(SCPI, 2, REMOTE_SCPI, 0, 0),
#if GPIB_API_ENABLED
        ROW(API, 1, API_DROP, 0, 0), ROW(API, 1, API_FAIL, 0, 0),
        ROW(API, 1, API_LATE, 0, 0), ROW(API, 1, API_REJECT, 0, 0),
        ROW(API, 2, API_DONE, 0, 0),
#endif
#undef ROW
    };
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    struct sink out = {0};
    start_mock(&ctx, &m);
    for (size_t i = 0; i < sizeof(cases)/sizeof(*cases); ++i) {
        uint64_t n = produced(&ctx);
        gpib_diag_stream_t s = {.started=true, .epoch=ctx.epoch, .next=n};
        for (unsigned pass = 0; pass < 2; ++pass) {
            uint32_t mask = cases[i].mask;
            REQUIRE(gpib_diag_exclude(&ctx, pass ? ~mask : mask) == GPIB_OK);
            gpib_trace_write_at(&ctx, cases[i].kind, UINT16_MAX, cases[i].b, cases[i].c, UINT64_MAX);
            bool visible = pass && GPIB_CFG_DIAG_LEVEL >= cases[i].level;
            CHECK(produced(&ctx) == n + visible);
            gpib_status_t status = gpib_diag_poll(&ctx, &s, 0, 0, capture, &out);
            CHECK(status == (visible ? GPIB_OK : GPIB_NO_RESULT));
            if (visible && status == GPIB_OK) CHECK(strstr(out.data, cases[i].name) != NULL);
        }
    }
    REQUIRE(gpib_request_shutdown(&ctx) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(gpib_deinit(&ctx) == GPIB_OK);
}

static void sample_visibility(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    struct sink out = {0};
    gpib_line_snap_t snap = {.now_us=42, .dav=true, .dio=0xa5};
    gpib_diag_report_t live;
    start_mock(&ctx, &m);
    uint64_t n = produced(&ctx);
    REQUIRE(gpib_diag_exclude(&ctx, GPIB_DIAG_BUS | GPIB_DIAG_FSM) == GPIB_OK);
    gpib_diag_sample(&ctx, &snap);
    CHECK(produced(&ctx) == n);
    REQUIRE(gpib_diag_exclude(&ctx, GPIB_DIAG_BUS) == GPIB_OK);
    gpib_diag_sample(&ctx, &snap);
    gpib_diag_sample(&ctx, &snap);
    CHECK(produced(&ctx) == n + (GPIB_CFG_DIAG_LEVEL >= 3));
    n = produced(&ctx);
    gpib_diag_stream_t s = {.started=true, .epoch=ctx.epoch, .next=n};
    REQUIRE(gpib_diag_exclude(&ctx, GPIB_DIAG_FSM) == GPIB_OK);
    gpib_diag_sample(&ctx, &snap);
    gpib_diag_sample(&ctx, &snap);
    CHECK(produced(&ctx) == n + (GPIB_CFG_DIAG_LEVEL >= 4));
    if (GPIB_CFG_DIAG_LEVEL >= 4) {
        REQUIRE(gpib_diag_poll(&ctx, &s, 0, 0, capture, &out) == GPIB_OK);
        CHECK(strstr(out.data, " ev=BUS ") != NULL);
        CHECK((strstr(out.data, " dio=") != NULL) == (GPIB_CFG_DIAG_LEVEL == 5));
        if (GPIB_CFG_DIAG_LEVEL == 5) CHECK(strstr(out.data, " dio=0x000000A5") != NULL);
    }
    n = produced(&ctx);
    snap.dio = 0x3c;
    gpib_diag_sample(&ctx, &snap);
    CHECK(produced(&ctx) == n + (GPIB_CFG_DIAG_LEVEL == 5));
    REQUIRE(gpib_diag_live(&ctx, &live) == GPIB_OK);
    CHECK(live.dio_valid == (GPIB_CFG_DIAG_LEVEL == 5));
    CHECK(live.dio == (GPIB_CFG_DIAG_LEVEL == 5 ? 0x3c : 0));
    n = produced(&ctx);
    gpib_diag_sample(&ctx, NULL);
    gpib_diag_sample(&ctx, NULL);
    CHECK(produced(&ctx) == n + 1);
    REQUIRE(gpib_diag_live(&ctx, &live) == GPIB_OK);
    CHECK(live.sample_failed && live.sample_us == 42 && !live.dio_valid);
    snap.now_us = 45;
    gpib_diag_sample(&ctx, &snap);
    CHECK(produced(&ctx) == n + 1 + (GPIB_CFG_DIAG_LEVEL >= 2) + (GPIB_CFG_DIAG_LEVEL >= 4));
    REQUIRE(gpib_diag_live(&ctx, &live) == GPIB_OK);
    CHECK(!live.sample_failed && live.dio_valid == (GPIB_CFG_DIAG_LEVEL == 5));
    s.next = n = produced(&ctx);
    snap.dav = false;
    gpib_diag_sample(&ctx, &snap);
    snap.dio = 0xff;
    gpib_diag_sample(&ctx, &snap);
    CHECK(produced(&ctx) == n + (GPIB_CFG_DIAG_LEVEL >= 4));
    if (GPIB_CFG_DIAG_LEVEL >= 4) {
        REQUIRE(gpib_diag_poll(&ctx, &s, 0, 0, capture, &out) == GPIB_OK);
        CHECK(!strstr(out.data, " dio="));
    }
    REQUIRE(gpib_diag_live(&ctx, &live) == GPIB_OK);
    CHECK(!live.dio_valid && !live.dio);
    REQUIRE(gpib_request_shutdown(&ctx) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(gpib_deinit(&ctx) == GPIB_OK);
}

static void device_loss_reports(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    struct sink out = {0};
    start_mock(&ctx, &m);
    REQUIRE(gpib_diag_exclude(&ctx, ~(uint32_t)GPIB_DIAG_RESOURCES) == GPIB_OK);
    gpib_diag_stream_t s = {.started=true, .epoch=ctx.epoch, .next=produced(&ctx)};
    for (unsigned i = 0; i < GPIB_CFG_DEVICE_EVENTS + 9u; ++i) {
        mock_push_event(&m, (gpib_port_event_t){.type=GPIB_PEVT_DEVICE_CMD, .data=(uint8_t)i});
        REQUIRE(!gpib_executor_pump_events(&ctx, 1));
        unsigned lost = i < GPIB_CFG_DEVICE_EVENTS ? 0 : i + 1u - GPIB_CFG_DEVICE_EVENTS;
        gpib_status_t status = gpib_diag_poll(&ctx, &s, 0, 0, capture, &out);
        if (lost == 1 || lost == 2 || lost == 4 || lost == 8) {
            char expected[64];
            snprintf(expected, sizeof(expected), " ev=EVENT_DROP queue=DEVICE drops=%u\r\n", lost);
            CHECK(status == GPIB_OK && strstr(out.data, expected));
        } else CHECK(status == GPIB_NO_RESULT);
    }
    gpib_fault_snapshot_t snap;
    REQUIRE(gpib_get_fault_snapshot(&ctx, &snap) == GPIB_OK);
    CHECK(snap.device_events_dropped == 9 && !snap.df_events_dropped);
    uint8_t cmd;
    for (unsigned i = 0; i < GPIB_CFG_DEVICE_EVENTS; ++i) {
        REQUIRE(gpib_poll_device_event(&ctx, &cmd) == GPIB_OK);
        CHECK(cmd == (uint8_t)(9u + i));
    }
    CHECK(gpib_poll_device_event(&ctx, &cmd) == GPIB_NO_RESULT);
    ctx.dev_evt_dropped = UINT64_MAX - 1u;
    gpib_event_drop(&ctx, false);
    gpib_event_drop(&ctx, false);
    REQUIRE(gpib_get_fault_snapshot(&ctx, &snap) == GPIB_OK);
    CHECK(snap.device_events_dropped == UINT64_MAX && !snap.df_events_dropped);
    REQUIRE(gpib_request_shutdown(&ctx) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(gpib_deinit(&ctx) == GPIB_OK);
}

static void stream_overrun(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    struct sink out = {0};
    start_mock(&ctx, &m);
    uint64_t base = produced(&ctx);
    gpib_diag_stream_t fast = {.started=true, .epoch=ctx.epoch, .next=base};
    gpib_diag_stream_t slow = fast;
    for (size_t i = 0; i < GPIB_CFG_TRACE_EVENTS + 5u; ++i) {
        REQUIRE(gpib_diag_visa(&ctx, (uint32_t)i, UINT32_MAX) == GPIB_OK);
        REQUIRE(gpib_diag_poll(&ctx, &fast, i, 0, capture, &out) == GPIB_OK);
        CHECK(strstr(out.data, " lost=0 ev=VISA ") != NULL);
        out.busy = true;
        CHECK(gpib_diag_poll(&ctx, &slow, i, 0, capture, &out) == GPIB_BUSY_RESOURCES);
        CHECK(slow.next == base);
        out.busy = false;
    }
    CHECK(gpib_diag_poll(&ctx, &fast, 0, 0, capture, &out) == GPIB_NO_RESULT);
    REQUIRE(gpib_diag_poll(&ctx, &slow, 0, 0, capture, &out) == GPIB_OK);
    CHECK(strstr(out.data, " lost=5 ev=VISA tag=5 ") != NULL);
    /* Snapshot and heartbeat retries must never consume a ring record. */
    gpib_monitor_capture(&ctx, GPIB_TERM_TIMEOUT, GPIB_FAULT_NONE, -1);
    gpib_monitor_capture(&ctx, GPIB_TERM_IFC, GPIB_FAULT_NONE, -1);
    uint64_t cursor = fast.next;
    out.busy = true;
    CHECK(gpib_diag_poll(&ctx, &fast, 10, 10, capture, &out) == GPIB_BUSY_RESOURCES);
    CHECK(!fast.snapshot_id && fast.next == cursor && !fast.last_beat_us);
    out.busy = false;
    REQUIRE(gpib_diag_poll(&ctx, &fast, 10, 10, capture, &out) == GPIB_OK);
    CHECK(strstr(out.data, " ev=SNAPSHOT ") && strstr(out.data, " reason=TIMEOUT "));
    CHECK(!strstr(out.data, " seq=") && !strstr(out.data, " lost=") && fast.next == cursor);
    REQUIRE(gpib_diag_poll(&ctx, &slow, 10, 10, capture, &out) == GPIB_OK);
    CHECK(slow.snapshot_id == fast.snapshot_id && slow.snapshot_id && slow.next == base + 6u);
    out.busy = true;
    CHECK(gpib_diag_poll(&ctx, &fast, 10, 10, capture, &out) == GPIB_BUSY_RESOURCES);
    CHECK(!fast.last_beat_us && fast.next == cursor);
    out.busy = false;
    REQUIRE(gpib_diag_poll(&ctx, &fast, 10, 10, capture, &out) == GPIB_OK);
    CHECK(strstr(out.data, " ev=HEARTBEAT ") && fast.last_beat_us == 10 && fast.next == cursor);
    REQUIRE(gpib_diag_clear_snapshot(&ctx) == GPIB_OK);
    gpib_monitor_capture(&ctx, GPIB_TERM_IFC, GPIB_FAULT_NONE, -1);
    REQUIRE(gpib_diag_poll(&ctx, &fast, 11, 0, capture, &out) == GPIB_OK);
    CHECK(strstr(out.data, " reason=IFC ") && fast.snapshot_id != slow.snapshot_id);
    /* Seed a full ring just before the 64-bit sequence wraps. */
    ctx.trace_dropped = UINT64_MAX - ctx.trace_count;
    fast.next = UINT64_MAX;
    for (unsigned i = 0; i < 3; ++i) {
        REQUIRE(gpib_diag_visa(&ctx, i, UINT32_MAX) == GPIB_OK);
        CHECK(gpib_diag_poll(&ctx, &fast, 0, 0, capture, &out) == GPIB_OK);
        CHECK(fast.next == i && strstr(out.data, " lost=0 ev=VISA "));
    }
    CHECK(gpib_diag_poll(&ctx, &fast, 0, 0, capture, &out) == GPIB_NO_RESULT);
    REQUIRE(gpib_request_shutdown(&ctx) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(gpib_deinit(&ctx) == GPIB_OK);
}
#endif

void suite_trace(void) {
#if GPIB_CFG_DIAG_LEVEL > 0
    filter_matrix();
    sample_visibility();
    stream_overrun();
    device_loss_reports();
#endif
#if GPIB_CFG_DIAG_LEVEL >= 2 && GPIB_CFG_TRACE_EVENTS >= 16
    trc_01_ordered_events();
    trc_02_wrap_policy();
#endif
#if GPIB_CFG_DIAG_LEVEL > 0 && GPIB_CFG_TRACE_EVENTS >= 2
    trc_03_fault_events();
#endif
    stream_test();
}
