#include <string.h>

#include "gpib/gpib.h"
#include "gpib/gpib_port.h"
#include "gpib/gpib_storage.h"
#include "mock_port.h"
#include "gpib/gpib_diag.h"
#include "test_util.h"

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

void suite_trace(void) {
#if GPIB_CFG_DIAG_LEVEL >= 2 && GPIB_CFG_TRACE_EVENTS >= 16
    trc_01_ordered_events();
    trc_02_wrap_policy();
#endif
#if GPIB_CFG_DIAG_LEVEL > 0 && GPIB_CFG_TRACE_EVENTS >= 2
    trc_03_fault_events();
#endif
    stream_test();
}
