#include "gpib/gpib_api.h"
#include "test_util.h"

#if GPIB_API_ENABLED
#include <string.h>
#include "gpib/gpib_storage.h"
#include "oracle_peer.h"

GPIB_CONTEXT_STORAGE_DEFINE(dut);
static gpib_api_t api;
static oracle_peer_t peer;
static vbus_t bus;
static gpib_client_t c;
static gpib_session_t s;
static gpib_address_t addr = { .primary = 6 };

static void pump(unsigned n) {
    for (unsigned i = 0; i < n; ++i) REQUIRE(gpib_api_process(&api) == GPIB_OK);
}

static void start(void) {
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&peer, &bus, 0, 6);
    gpib_init_params_t ip = { .port = &peer.base, .system_controller = true,
        .own_address = { .primary = 5 } };
    REQUIRE(gpib_init(&dut, &ip) == GPIB_OK);
    REQUIRE(gpib_start(&dut) == GPIB_OK);
    REQUIRE(gpib_api_init(&api, &dut) == GPIB_OK);
    REQUIRE(gpib_api_connect(&api, &c) == GPIB_OK);
    REQUIRE(gpib_api_open(&api, c, addr, &s) == GPIB_OK);
    pump(140);
}

static void stop(void) {
    REQUIRE(gpib_api_disconnect(&api, c) == GPIB_OK);
    pump(32);
    gpib_status_info_t st;
    REQUIRE(gpib_query_status(&dut, &st) == GPIB_OK);
    CHECK(!st.open_transactions && !st.accepted_blocks && !st.unacked_results);
    CHECK(!peer.violations && !peer.trace_overflow && !peer.dr_overflow);
    REQUIRE(gpib_api_deinit(&api) == GPIB_OK);
    REQUIRE(gpib_request_shutdown(&dut) == GPIB_OK);
    REQUIRE(gpib_process(&dut) == GPIB_OK);
    REQUIRE(gpib_deinit(&dut) == GPIB_OK);
}

static gpib_api_result_t wait_for(gpib_session_t owner, gpib_request_id_t id,
                                  gpib_term_reason_t expected) {
    gpib_api_result_t r;
    for (unsigned i = 0; i < 12000 &&
         gpib_api_poll(&api, owner, id, &r) == GPIB_NO_RESULT; ++i) pump(1);
    REQUIRE(gpib_api_poll(&api, owner, id, &r) == GPIB_OK);
    CHECK(r.terminal.reason == expected);
    if (expected == GPIB_TERM_COMPLETED)
        CHECK(r.terminal.status == GPIB_OK && !r.visa_hint);
    CHECK(r.elapsed_us >= r.queued_us);
    return r;
}

static void lifecycle(void) {
    gpib_session_t old, bad;
    gpib_request_id_t id;
    gpib_api_result_t result;
    gpib_handle_t t, b;
    gpib_api_info_t info;
    uint32_t v;
    start();
    CHECK(gpib_api_deinit(&api) == GPIB_BUSY_RESOURCES);
    CHECK(gpib_api_init(&api, &dut) == GPIB_INVALID_STATE);
    CHECK(gpib_api_open(&api, c, (gpib_address_t){ .primary = 31 }, &bad) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_api_open(&api, c, (gpib_address_t){ .primary = 5 }, &bad) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_api_open(&api, 0, addr, &bad) == GPIB_INVALID_HANDLE);
    CHECK(gpib_api_get_attribute(&api, s, GPIB_ATTR_TIMEOUT_MS, &v) == GPIB_OK && v == 1000);
    CHECK(gpib_api_set_attribute(&api, s, GPIB_ATTR_READ_LIMIT, 0) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_api_set_attribute(&api, s, GPIB_ATTR_STOP_DAB, 256) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_api_set_attribute(&api, s, GPIB_ATTR_SEND_TERM, 3) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_api_set_attribute(&api, s, GPIB_ATTR_STOP_COND, 5) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_api_write(&api, s, "A", GPIB_CFG_API_DATA_BYTES+1u, &id) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_api_query(&api, s, NULL, 1, &id) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_api_read(&api, s, NULL) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_serial_poll(&dut, 6, &t, &b) == GPIB_BUSY_RESOURCES);
    REQUIRE(gpib_api_write(&api, s, "A", 1, &id) == GPIB_OK);
    CHECK(gpib_api_inspect(&api, s, id, &info) == GPIB_OK && info.state == GPIB_API_QUEUED);
    CHECK(gpib_api_release(&api, s, id) == GPIB_BUSY_RESOURCES);
    CHECK(gpib_api_close(&api, s) == GPIB_BUSY_RESOURCES);
    CHECK(gpib_api_abort(&api, s, id) == GPIB_OK);
    CHECK(gpib_api_abort(&api, s, id) == GPIB_ALREADY_TERMINAL);
    CHECK(wait_for(s, id, GPIB_TERM_CANCELED).visa_hint == UINT32_C(0xBFFF0030));
    CHECK(!peer.n_cmds);
    CHECK(gpib_api_release(&api, s, id) == GPIB_OK);
    CHECK(gpib_api_release(&api, s, id) == GPIB_INVALID_HANDLE);
    old = s;
    CHECK(gpib_api_close(&api, s) == GPIB_OK);
    CHECK(gpib_api_open(&api, c, addr, &s) == GPIB_OK && old != s);
    CHECK(gpib_api_poll(&api, s, id, &result) == GPIB_INVALID_HANDLE);
    CHECK(gpib_api_read(&api, old, &id) == GPIB_INVALID_HANDLE);
    stop();
}

static void operations(void) {
    gpib_request_id_t id;
    start();
    REQUIRE(gpib_api_clear(&api, s, &id) == GPIB_OK);
    wait_for(s, id, GPIB_TERM_COMPLETED);
    CHECK(peer.n_cmds && peer.cmds[peer.n_cmds-1].cmd == OC_SDC);
    REQUIRE(gpib_api_release(&api, s, id) == GPIB_OK);
    REQUIRE(gpib_api_trigger(&api, s, &id) == GPIB_OK);
    wait_for(s, id, GPIB_TERM_COMPLETED);
    CHECK(peer.n_cmds && peer.cmds[peer.n_cmds-1].cmd == OC_GET);
    REQUIRE(gpib_api_release(&api, s, id) == GPIB_OK);
    REQUIRE(gpib_api_remote(&api, s, &id) == GPIB_OK);
    wait_for(s, id, GPIB_TERM_COMPLETED);
    REQUIRE(gpib_api_release(&api, s, id) == GPIB_OK);
    REQUIRE(gpib_api_local(&api, s, &id) == GPIB_OK);
    wait_for(s, id, GPIB_TERM_COMPLETED);
    CHECK(peer.n_cmds && peer.cmds[peer.n_cmds-1].cmd == OC_GTL);
    REQUIRE(gpib_api_release(&api, s, id) == GPIB_OK);
    oracle_set_stb(&peer, 0x28, false);
    REQUIRE(gpib_api_read_stb(&api, s, &id) == GPIB_OK);
    CHECK(wait_for(s, id, GPIB_TERM_COMPLETED).terminal.stb == 0x28);
    REQUIRE(gpib_api_release(&api, s, id) == GPIB_OK);
    CHECK(gpib_api_find(&api, s, 0, &id) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_api_find(&api, s, 32, &id) == GPIB_INVALID_ARGUMENT);
    REQUIRE(gpib_api_find(&api, s, 0xe0, &id) == GPIB_OK);
    CHECK(wait_for(s, id, GPIB_TERM_COMPLETED).found == 64);
    stop();
}

static void data_path(void) {
    gpib_request_id_t id;
    start();
    uint8_t bytes[] = { 0x80 };
    const uint8_t reply[] = { 0x00, 0x55, 0xff };
    oracle_arm_reply(&peer, reply, sizeof(reply), true);
    REQUIRE(gpib_api_query(&api, s, bytes, 1, &id) == GPIB_OK);
    bytes[0] = 0;
    gpib_api_result_t result = wait_for(s, id, GPIB_TERM_COMPLETED);
    CHECK(result.written == 1 && peer.rx_len == 1 && peer.rx[0] == 0x80);
    size_t expected = GPIB_CFG_API_DATA_BYTES < 3 ? GPIB_CFG_API_DATA_BYTES : 3;
    REQUIRE(result.data && result.length == expected);
    CHECK(!memcmp(result.data, reply, expected));
    CHECK(result.terminal.end_cause == (expected == 3 ? GPIB_END_EOI : GPIB_END_LENGTH));
    stop();

    start();
    oracle_arm_reply(&peer, reply, sizeof(reply), true);
    CHECK(gpib_api_set_attribute(&api, s, GPIB_ATTR_STOP_DAB, 0) == GPIB_OK);
    CHECK(gpib_api_set_attribute(&api, s, GPIB_ATTR_STOP_COND, GPIB_STOP_DAB) == GPIB_OK);
    REQUIRE(gpib_api_read(&api, s, &id) == GPIB_OK);
    CHECK(gpib_api_set_attribute(&api, s, GPIB_ATTR_STOP_COND, GPIB_STOP_EOI) == GPIB_OK);
    result = wait_for(s, id, GPIB_TERM_COMPLETED);
    CHECK(result.length == 1 && result.terminal.end_cause == GPIB_END_CHAR);
    stop();

    start();
    CHECK(gpib_api_set_attribute(&api, s, GPIB_ATTR_SEND_TERM, GPIB_SEND_NL_END) == GPIB_OK);
    REQUIRE(gpib_api_write(&api, s, "X", 1, &id) == GPIB_OK);
    result = wait_for(s, id, GPIB_TERM_COMPLETED);
    CHECK(result.written == 1 && peer.rx_len == 2 && peer.rx[1] == 10);
    stop();
}
static void pool_and_events(void) {
    gpib_request_id_t ids[GPIB_CFG_API_REQUESTS], extra;
    gpib_api_report_t d;
    gpib_api_event_t event;
    uint32_t lost;
    start();
    REQUIRE(gpib_api_subscribe_srq(&api, c, true) == GPIB_OK);
    oracle_set_stb(&peer, 1, true);
    pump(10);
    REQUIRE(gpib_api_next_event(&api, c, &event, &lost) == GPIB_OK);
    CHECK(event.kind == GPIB_API_SRQ && !lost && !event.request);
    CHECK(gpib_api_next_event(&api, c, &event, NULL) == GPIB_NO_RESULT);
    for (size_t i = 0; i < GPIB_CFG_API_REQUESTS; ++i)
        REQUIRE(gpib_api_read(&api, s, &ids[i]) == GPIB_OK);
    CHECK(gpib_api_read(&api, s, &extra) == GPIB_BUSY_RESOURCES);
    for (size_t i = 0; i < GPIB_CFG_API_REQUESTS; ++i)
        CHECK(gpib_api_abort(&api, s, ids[i]) == GPIB_OK);
    CHECK(gpib_api_read(&api, s, &extra) == GPIB_BUSY_RESOURCES);
    REQUIRE(gpib_api_diag(&api, &d) == GPIB_OK);
    CHECK(d.high_water == GPIB_CFG_API_REQUESTS && d.ready == d.high_water);
    CHECK(d.rejected == 2 && d.first_failed == ids[0]);
    REQUIRE(gpib_api_clear_failure(&api) == GPIB_OK);
#if GPIB_CFG_ACK_WARN_US > 0
    peer.now_us += GPIB_CFG_ACK_WARN_US;
    pump(2);
    REQUIRE(gpib_api_diag(&api, &d) == GPIB_OK);
    CHECK(d.late_releases == GPIB_CFG_API_REQUESTS && !d.first_failed);
#endif
    for (size_t i = 0; i < GPIB_CFG_API_REQUESTS; ++i)
        REQUIRE(gpib_api_release(&api, s, ids[i]) == GPIB_OK);
    for (size_t i = 0; i < GPIB_CFG_API_EVENTS; ++i) {
        REQUIRE(gpib_api_read(&api, s, &extra) == GPIB_OK);
        REQUIRE(gpib_api_abort(&api, s, extra) == GPIB_OK);
        REQUIRE(gpib_api_release(&api, s, extra) == GPIB_OK);
    }
    REQUIRE(gpib_api_next_event(&api, c, &event, &lost) == GPIB_OK);
    CHECK(lost == GPIB_CFG_API_REQUESTS && event.kind == GPIB_API_RESULT);
    CHECK(event.request > ids[GPIB_CFG_API_REQUESTS-1]);
    stop();
}

static void interruption(void) {
    gpib_request_id_t id;
    gpib_api_info_t info;
    start();
    REQUIRE(gpib_api_set_attribute(&api, s, GPIB_ATTR_TIMEOUT_MS, 1) == GPIB_OK);
    REQUIRE(gpib_api_query(&api, s, "?", 1, &id) == GPIB_OK);
    oracle_stall_talker(&peer, true);
    pump(80);
    REQUIRE(gpib_api_inspect(&api, s, id, &info) == GPIB_OK);
    CHECK(info.receiving && info.deadline_us - info.submitted_us == 1000);
    peer.now_us += 1000;
    gpib_api_result_t result = wait_for(s, id, GPIB_TERM_TIMEOUT);
    CHECK(result.written == 1 && result.length == 0 && result.visa_hint == UINT32_C(0xBFFF0015));
    stop();

    start();
    REQUIRE(gpib_api_read(&api, s, &id) == GPIB_OK);
    pump(12);
    REQUIRE(gpib_api_abort(&api, s, id) == GPIB_OK);
    CHECK(gpib_api_release(&api, s, id) == GPIB_BUSY_RESOURCES);
    wait_for(s, id, GPIB_TERM_CANCELED);
    stop();

    start();
    REQUIRE(gpib_api_lock(&api, s) == GPIB_OK);
    REQUIRE(gpib_api_read(&api, s, &id) == GPIB_OK);
    pump(12);
    gpib_client_t old = c;
    CHECK(gpib_api_disconnect(&api, c) == GPIB_OK);
    CHECK(gpib_api_deinit(&api) == GPIB_BUSY_RESOURCES);
    CHECK(gpib_api_poll(&api, s, id, &result) == GPIB_INVALID_HANDLE);
    REQUIRE(gpib_api_connect(&api, &c) == GPIB_OK);
    CHECK(old != c);
    pump(40);
    gpib_api_report_t d;
    REQUIRE(gpib_api_diag(&api, &d) == GPIB_OK);
    CHECK(!d.active && !d.ready && !d.sessions && !d.locks);
    REQUIRE(gpib_api_open(&api, c, addr, &s) == GPIB_OK);
    REQUIRE(gpib_api_write(&api, s, "Y", 1, &id) == GPIB_OK);
    wait_for(s, id, GPIB_TERM_COMPLETED);
    stop();
}

static void competing(void) {
#if GPIB_CFG_API_REQUESTS >= 2 && GPIB_CFG_API_CLIENTS >= 2 && GPIB_CFG_API_SESSIONS >= 2
    gpib_client_t other;
    gpib_session_t z;
    gpib_request_id_t first, second;
    gpib_api_result_t r;
    gpib_api_info_t info;
    gpib_api_event_t ev;
    start();
    REQUIRE(gpib_api_connect(&api, &other) == GPIB_OK);
    REQUIRE(gpib_api_open(&api, other, addr, &z) == GPIB_OK);
    CHECK(gpib_api_lock(&api, s) == GPIB_OK);
    CHECK(gpib_api_lock(&api, z) == GPIB_BUSY_RESOURCES);
    CHECK(gpib_api_read(&api, z, &second) == GPIB_BUSY_RESOURCES);
    CHECK(gpib_api_find(&api, z, 64, &second) == GPIB_BUSY_RESOURCES);
    CHECK(gpib_api_unlock(&api, s) == GPIB_OK);
    uint8_t reply = 'R';
    oracle_arm_reply(&peer, &reply, 1, true);
    REQUIRE(gpib_api_query(&api, s, "?", 1, &first) == GPIB_OK);
    CHECK(gpib_api_lock(&api, z) == GPIB_BUSY_RESOURCES);
    REQUIRE(gpib_api_write(&api, z, "Z", 1, &second) == GPIB_OK);
    CHECK(gpib_api_abort(&api, z, first) == GPIB_INVALID_HANDLE);
    CHECK(gpib_api_poll(&api, z, first, &r) == GPIB_INVALID_HANDLE);
    for (unsigned i = 0; i < 500; ++i) {
        pump(1);
        REQUIRE(gpib_api_inspect(&api, s, first, &info) == GPIB_OK);
        if (info.receiving) break;
    }
    REQUIRE(info.receiving);
    CHECK(gpib_api_inspect(&api, z, second, &info) == GPIB_OK && info.state == GPIB_API_QUEUED);
    wait_for(z, second, GPIB_TERM_COMPLETED);
    r = wait_for(s, first, GPIB_TERM_COMPLETED);
    CHECK(r.length == 1 && r.data && *r.data == 'R');
    CHECK(peer.rx_len == 2 && peer.rx[0] == '?' && peer.rx[1] == 'Z');
    REQUIRE(gpib_api_next_event(&api, other, &ev, NULL) == GPIB_OK);
    CHECK(ev.request == second && ev.session == z);
    CHECK(gpib_api_release(&api, z, first) == GPIB_INVALID_HANDLE);
    REQUIRE(gpib_api_release(&api, s, first) == GPIB_OK);
    REQUIRE(gpib_api_release(&api, z, second) == GPIB_OK);
    REQUIRE(gpib_api_set_attribute(&api, s, GPIB_ATTR_TIMEOUT_MS, 0) == GPIB_OK);
    REQUIRE(gpib_api_set_attribute(&api, z, GPIB_ATTR_TIMEOUT_MS, 1) == GPIB_OK);
    REQUIRE(gpib_api_read(&api, s, &first) == GPIB_OK);
    REQUIRE(gpib_api_write(&api, z, "Z", 1, &second) == GPIB_OK);
    pump(5);
    peer.now_us += 1100;
    pump(1);
    r = wait_for(z, second, GPIB_TERM_TIMEOUT);
    CHECK(r.queued_us >= 1000 && !r.written);
    REQUIRE(gpib_api_disconnect(&api, other) == GPIB_OK);
    stop();
#endif
}

#if GPIB_CFG_DIAG_LEVEL > 0
static bool saw_failure;
static bool consume(void *user, const char *line, size_t n) {
    (void)user;
    char buf[GPIB_DIAG_LINE_MAX + 1];
    REQUIRE(n <= GPIB_DIAG_LINE_MAX);
    memcpy(buf, line, n);
    buf[n] = 0;
    if (strstr(buf, "ev=API_FAIL ") && strstr(buf, "reason=TIMEOUT") && strstr(buf, "req="))
        saw_failure = true;
    return true;
}
#endif

static void diagnostics(void) {
    start();
    gpib_request_id_t id;
    gpib_api_report_t d;
    REQUIRE(gpib_api_set_attribute(&api, s, GPIB_ATTR_TIMEOUT_MS, 1) == GPIB_OK);
    REQUIRE(gpib_api_write(&api, s, "!", 1, &id) == GPIB_OK);
    peer.now_us += 1000;
    pump(1);
    CHECK(!peer.n_cmds);
    REQUIRE(gpib_api_diag(&api, &d) == GPIB_OK);
    CHECK(d.timed_out == 1 && d.first_failed == id && d.first_failure.state == GPIB_API_QUEUED);
    CHECK(d.first_failure.client == c && d.first_failure.session == s);
#if GPIB_CFG_DIAG_LEVEL > 0
    gpib_diag_stream_t stream = {0};
    saw_failure = false;
    while (gpib_diag_poll(&dut, &stream, peer.now_us, 0, consume, NULL) == GPIB_OK) {}
    CHECK(saw_failure);
#endif
    CHECK(gpib_api_visa_hint(GPIB_NOT_CIC, GPIB_TERM_NONE) == UINT32_C(0xBFFF0060));
    CHECK(gpib_api_visa_hint(GPIB_OK, GPIB_TERM_NO_ACCEPTOR) == UINT32_C(0xBFFF005F));
    stop();
}
static void tagged_queries(void) {
#if GPIB_CFG_API_DATA_BYTES >= 12
    start();
    gpib_request_id_t id;
    const uint8_t bytes[] = "-222,\"bad\"\n";
    oracle_arm_reply(&peer, bytes, sizeof(bytes)-1, true);
    REQUIRE(gpib_api_query_tagged(&api, s, "SYST:ERR?\n", 10, GPIB_REPLY_SCPI, &id) == GPIB_OK);
    gpib_api_result_t r = wait_for(s, id, GPIB_TERM_COMPLETED);
    REQUIRE(r.data && r.length == sizeof(bytes)-1);
    CHECK(!memcmp(r.data, bytes, r.length));
#if GPIB_CFG_DIAG_LEVEL > 0
    CHECK(r.decode_status == GPIB_OK && r.decoded == -222);
#else
    CHECK(r.decode_status == GPIB_UNSUPPORTED);
#endif
    REQUIRE(gpib_api_release(&api, s, id) == GPIB_OK);
    oracle_arm_reply(&peer, bytes, sizeof(bytes)-1, true);
    REQUIRE(gpib_api_set_attribute(&api, s, GPIB_ATTR_READ_LIMIT, 2) == GPIB_OK);
    REQUIRE(gpib_api_query_tagged(&api, s, "SYST:ERR?\n", 10, GPIB_REPLY_SCPI, &id) == GPIB_OK);
    r = wait_for(s, id, GPIB_TERM_COMPLETED);
    CHECK(r.length == 2 && r.terminal.end_cause == GPIB_END_LENGTH);
    CHECK(r.decode_status == GPIB_NO_RESULT);
    stop();
#endif
}

static void shutdown_and_reuse(void) {
    gpib_request_id_t id;
    gpib_client_t old;
    gpib_session_t stale;
    start();
    old = c;
    stale = s;
    CHECK(gpib_api_owns(&api, c, s));
    REQUIRE(gpib_api_write(&api, s, "X", 1, &id) == GPIB_OK);
    REQUIRE(gpib_request_shutdown(&dut) == GPIB_OK);
    pump(2);
    wait_for(s, id, GPIB_TERM_SHUTDOWN);
    CHECK(gpib_api_query(&api, s, "Y", 1, &id) == GPIB_INVALID_STATE);
    CHECK(!peer.rx_len);
    REQUIRE(gpib_api_disconnect(&api, old) == GPIB_OK);
    REQUIRE(gpib_api_deinit(&api) == GPIB_OK);
    REQUIRE(gpib_deinit(&dut) == GPIB_OK);
    start();
    CHECK(old != c && stale != s && !gpib_api_owns(&api, old, s));
    CHECK(gpib_api_disconnect(&api, old) == GPIB_INVALID_HANDLE);
    CHECK(gpib_api_release(&api, s, id) == GPIB_INVALID_HANDLE);
    CHECK(gpib_api_init_checked(&api, &dut, sizeof(api), gpib_api_config() ^ 1u)
          == GPIB_INVALID_ARGUMENT);
    stop();
}

static void deadlines(void) {
    gpib_request_id_t id;
    gpib_api_info_t info;
    start();
    peer.now_us = UINT64_MAX - 500;
    REQUIRE(gpib_api_set_attribute(&api, s, GPIB_ATTR_TIMEOUT_MS, 1) == GPIB_OK);
    REQUIRE(gpib_api_write(&api, s, "A", 1, &id) == GPIB_OK);
    REQUIRE(gpib_api_inspect(&api, s, id, &info) == GPIB_OK);
    CHECK(info.deadline_us == 499);
    peer.now_us = 500;
    pump(1);
    CHECK(wait_for(s, id, GPIB_TERM_TIMEOUT).queued_us >= 1000);
    CHECK(peer.n_cmds == 0);
    stop();

    start();
    REQUIRE(gpib_api_query(&api, s, "X", 1, &id) == GPIB_OK);
    pump(1);
    REQUIRE(gpib_api_abort(&api, s, id) == GPIB_OK);
    gpib_api_result_t r = wait_for(s, id, GPIB_TERM_CANCELED);
    CHECK(!r.written && !r.length && !peer.n_cmds);
    stop();

#if GPIB_CFG_QUEUE_WARN_US > 0
    start();
    REQUIRE(gpib_api_set_attribute(&api, s, GPIB_ATTR_TIMEOUT_MS, 0) == GPIB_OK);
    REQUIRE(gpib_api_write(&api, s, "A", 1, &id) == GPIB_OK);
    peer.now_us += GPIB_CFG_QUEUE_WARN_US;
    wait_for(s, id, GPIB_TERM_COMPLETED);
    gpib_api_report_t d;
    REQUIRE(gpib_api_diag(&api, &d) == GPIB_OK);
    CHECK(d.queue_warnings == 1 && d.max_queue_us >= GPIB_CFG_QUEUE_WARN_US);
    stop();
#endif
}

static void churn(void) {
    start();
    gpib_request_id_t id, prev = 0;
    for (unsigned i = 0; i < 2048; ++i) {
        REQUIRE(gpib_api_write(&api, s, "!", 1, &id) == GPIB_OK);
        CHECK(id > prev);
        CHECK(gpib_api_abort(&api, s, prev) == GPIB_INVALID_HANDLE);
        REQUIRE(gpib_api_abort(&api, s, id) == GPIB_OK);
        REQUIRE(gpib_api_release(&api, s, id) == GPIB_OK);
        prev = id;
    }
    gpib_api_report_t d;
    REQUIRE(gpib_api_diag(&api, &d) == GPIB_OK);
    CHECK(d.canceled == 2048 && !d.active && !d.ready && !d.queued);
    CHECK(d.first_failed && d.first_failed != prev);
    stop();
}

void suite_api(void) {
    lifecycle();
    operations();
    data_path();
    pool_and_events();
    interruption();
    competing();
    diagnostics();
    tagged_queries();
    shutdown_and_reuse();
    deadlines();
    churn();
}
#else
void suite_api(void) {
    CHECK(!GPIB_API_ENABLED);
    fprintf(stderr, "[api] disabled by configuration\n");
}
#endif
