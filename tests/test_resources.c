/* R27: resource pressure and delayed owner/executor interleavings. */
#include <string.h>
#include "../src/gpib_internal.h"
#include "mock_port.h"
#include "test_util.h"

#if GPIB_CFG_DIAG_LEVEL >= 2
static uint8_t bytes[64];

static void start(gpib_context_t *ctx, mock_port_t *m) {
    mock_init(m);
    gpib_init_params_t p = { .system_controller = true, .own_address.primary = 5, .port = &m->base };
    REQUIRE(gpib_init(ctx, &p) == GPIB_OK);
    REQUIRE(gpib_start(ctx) == GPIB_OK);
    m->bytes_per_transfer = sizeof(bytes);
}

static gpib_request_t write_req(void) {
    return (gpib_request_t){ .kind = GPIB_REQ_WRITE, .address.primary = 6,
        .tx_data = bytes + 8, .tx_len = 8 };
}

static gpib_diag_resources_t stats(gpib_context_t *ctx) {
    gpib_diag_resources_t r;
    REQUIRE(gpib_diag_resources(ctx, &r) == GPIB_OK);
    return r;
}

static gpib_diag_slot_t slot(gpib_context_t *ctx, gpib_handle_t h) {
    gpib_diag_slot_t s;
    REQUIRE(gpib_diag_slot(ctx, (gpib_handle_kind_t)h.kind, h.slot, &s) == GPIB_OK);
    CHECK(s.handle.epoch == h.epoch && s.handle.generation == h.generation &&
          s.handle.slot == h.slot && s.handle.kind == h.kind);
    return s;
}

static gpib_diag_buffer_t owners(gpib_context_t *ctx, const void *p, size_t n) {
    gpib_diag_buffer_t b;
    REQUIRE(gpib_diag_buffer(ctx, p, n, &b) == GPIB_OK);
    return b;
}

static void reuse(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    start(&ctx, &m);
    gpib_request_t r = write_req();
    gpib_handle_t t, b, t2, b2;
    ctx.txn[0].generation = 70000;
    ctx.block[0].generation = 80000;
    REQUIRE(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_NO_RESULT);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_NO_RESULT);
    CHECK(owners(&ctx, bytes, 8).tx == 0);
    CHECK(owners(&ctx, bytes, 9).tx == 1);
    CHECK(owners(&ctx, bytes + 15, 2).tx == 1);
    CHECK(owners(&ctx, bytes + 16, 1).tx == 0);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(slot(&ctx, t).terminal == 1);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    REQUIRE(gpib_submit(&ctx, &r, &t2, &b2) == GPIB_OK);
    CHECK(t.slot == t2.slot && t.generation != t2.generation);
    gpib_diag_slot_t s = slot(&ctx, b);
    CHECK(s.ready && s.capacity == 8 && s.confirmed == 8 && s.external && !s.rx);
    CHECK(s.parent.generation == 70000 && s.parent.slot == t.slot && s.parent.epoch == t.epoch);
    CHECK(owners(&ctx, bytes + 9, 1).tx == 2);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_INVALID_HANDLE);
    gpib_handle_t bad = b;
    bad.slot = UINT16_MAX;
    CHECK(gpib_result_ack(&ctx, bad) == GPIB_INVALID_HANDLE);
    bad = b;
    ++bad.epoch;
    CHECK(gpib_result_ack(&ctx, bad) == GPIB_INVALID_HANDLE);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_INVALID_HANDLE);
    CHECK(owners(&ctx, bytes + 9, 1).first.slot == b2.slot);
    CHECK(gpib_diag_slot(&ctx, GPIB_HANDLE_BLOCK, b.slot, &s) == GPIB_NO_RESULT);
    CHECK(gpib_request_cancel(&ctx, t2) == GPIB_OK);
    CHECK(slot(&ctx, b2).reason == GPIB_TERM_NOT_STARTED);
    CHECK(gpib_result_ack(&ctx, b2) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t2) == GPIB_OK);
    gpib_diag_counts_t c = stats(&ctx).counts;
    CHECK(!c.txns && !c.blocks && !c.queued && !c.txn_ack && !c.block_ack);
    CHECK(c.peak_blocks == 2 && c.peak_txns == 1 && c.early_ack == 2 && c.invalid_ack == 4);
}

static void backpressure(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    start(&ctx, &m);
    gpib_request_t r = { .kind = GPIB_REQ_READ, .address.primary = 6, .rx_data = bytes,
        .rx_cap = 6, .rx_min_bytes = 12 };
    m.rx_generate = true;
    gpib_handle_t t, b;
    REQUIRE(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    const uint8_t *p;
    size_t n;
    REQUIRE(gpib_result_view(&ctx, b, &p, &n) == GPIB_OK);
    CHECK(n == 6 && p == bytes && owners(&ctx, p, n).rx == 1);
    CHECK(slot(&ctx, b).rx && stats(&ctx).borrowed_rx == 1);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(stats(&ctx).waiting_rx == 1 && slot(&ctx, t).waiting_rx);
    CHECK(owners(&ctx, bytes, 6).rx == 0);
    REQUIRE(gpib_submit_block(&ctx, t, bytes, 6, &b) == GPIB_OK);
    CHECK(!slot(&ctx, t).waiting_rx);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(slot(&ctx, t).confirmed == 12);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(owners(&ctx, bytes, 1).rx == 1);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
}

static void pools(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    start(&ctx, &m);
    gpib_request_t r = write_req();
    gpib_handle_t t, b, unused;
    REQUIRE(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
    for (int i = 1; i < GPIB_CFG_MAX_BLOCKS; ++i)
        REQUIRE(gpib_submit_block(&ctx, t, bytes, 2, &b) == GPIB_OK);
    CHECK(gpib_submit_block(&ctx, t, bytes + 32, 2, &unused) == GPIB_BUSY_RESOURCES);
    CHECK(owners(&ctx, bytes + 32, 2).tx == 0);
    CHECK(stats(&ctx).counts.block_full == 1);
    CHECK(gpib_request_cancel(&ctx, t) == GPIB_OK);
    gpib_diag_counts_t c = stats(&ctx).counts;
    CHECK(c.peak_queued == GPIB_CFG_MAX_BLOCKS && !c.queued);
    CHECK(c.block_ack == GPIB_CFG_MAX_BLOCKS && c.peak_block_ack == c.block_ack);
    for (int i = 0; i < GPIB_CFG_MAX_BLOCKS; ++i) {
        gpib_diag_slot_t s;
        REQUIRE(gpib_diag_slot(&ctx, GPIB_HANDLE_BLOCK, (uint16_t)i, &s) == GPIB_OK);
        CHECK(gpib_result_ack(&ctx, s.handle) == GPIB_OK);
    }
    for (int i = 1; i < GPIB_CFG_MAX_OPERATIONS; ++i) {
        REQUIRE(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
        CHECK(gpib_process(&ctx) == GPIB_OK);
        CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    }
    CHECK(gpib_submit(&ctx, &r, &t, &b) == GPIB_BUSY_RESOURCES);
    c = stats(&ctx).counts;
    CHECK(c.txn_full == 1 && c.block_full == 1 && !c.blocks);
    CHECK(c.txn_ack == GPIB_CFG_MAX_OPERATIONS && c.peak_txn_ack == c.txn_ack);
}

static void loans(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    start(&ctx, &m);
    gpib_address_t list[] = { { .primary = 6 }, { .primary = 7 } };
    gpib_request_t r = write_req();
    r.kind = GPIB_REQ_WRITE_MANY;
    r.listeners = list;
    r.listener_count = 2;
    gpib_handle_t t, b;
    REQUIRE(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
    CHECK(owners(&ctx, &list[1], 1).first.kind == GPIB_HANDLE_TXN);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(owners(&ctx, bytes, sizeof(bytes)).tx == 0);
    CHECK(owners(&ctx, &list[1], 1).descriptors == 1);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(!owners(&ctx, list, sizeof(list)).descriptors);
    REQUIRE(gpib_serial_poll(&ctx, 6, &t, &b) == GPIB_OK);
    CHECK(!slot(&ctx, b).external);
    CHECK(!stats(&ctx).borrowed_rx);
    CHECK(gpib_request_cancel(&ctx, t) == GPIB_OK);
    CHECK(!owners(&ctx, &ctx.block[b.slot].internal_payload, 1).rx);
}

static bool no_sample(void *user, gpib_line_snap_t *snap) {
    (void)user;
    (void)snap;
    return false;
}

static void descriptors_and_events(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    start(&ctx, &m);
    for (unsigned i = 0; i < GPIB_CFG_DEVICE_EVENTS + 3u; ++i) {
        mock_push_event(&m, (gpib_port_event_t){ .type = GPIB_PEVT_DEVICE_CMD });
        CHECK(!gpib_executor_pump_events(&ctx, 1));
    }
    CHECK(gpib_executor_pump_events(&ctx, 1));
    gpib_diag_resources_t a = stats(&ctx);
    CHECK(a.device_depth == GPIB_CFG_DEVICE_EVENTS && a.device_drops == 3);
    CHECK(a.counts.full_batches == GPIB_CFG_DEVICE_EVENTS + 3u);
    uint8_t cmd;
    CHECK(gpib_poll_device_event(&ctx, &cmd) == GPIB_OK);
    a = stats(&ctx);
    CHECK(a.device_depth + 1 == a.counts.peak_device);
    m.base.read_lines = no_sample; /* line-mode staging, canceled before dispatch */
    uint8_t addresses[] = {6, 8}, results[2];
    size_t index;
    gpib_handle_t t, b;
    gpib_request_t req = { .kind = GPIB_REQ_FINDRQS, .tx_data = addresses,
        .tx_len = 2, .rx_data = results, .rx_cap = 2, .find_out = &index };
    REQUIRE(gpib_submit(&ctx, &req, &t, &b) == GPIB_OK);
    CHECK(gpib_request_cancel(&ctx, t) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(owners(&ctx, addresses + 1, 1).descriptors == 1);
    CHECK(owners(&ctx, results + 1, 1).descriptors == 1);
    CHECK(owners(&ctx, &index, sizeof(index)).descriptors == 1);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(!owners(&ctx, &index, sizeof(index)).descriptors);
}

static void timers(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    start(&ctx, &m);
    gpib_request_t r = write_req();
    gpib_handle_t t, b;
    uint64_t q = GPIB_CFG_QUEUE_WARN_US, ack = GPIB_CFG_ACK_WARN_US;
    m.now_us = UINT64_MAX - q / 2;
    REQUIRE(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
    if (q) {
        mock_advance_us(&m, q - 1);
        CHECK(gpib_diag_check(&ctx) == GPIB_OK);
        CHECK(!slot(&ctx, b).warned);
        mock_advance_us(&m, 1);
    }
    CHECK(gpib_diag_check(&ctx) == GPIB_OK);
    CHECK(stats(&ctx).oldest_queue_us == q && slot(&ctx, b).warned == !!q);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(stats(&ctx).counts.queue_waits == !!q);
    CHECK(!slot(&ctx, b).warned);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    if (ack) {
        mock_advance_us(&m, ack - 1);
        CHECK(gpib_process(&ctx) == GPIB_OK);
        CHECK(!stats(&ctx).counts.overdue_ack);
        mock_advance_us(&m, 1);
    }
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    gpib_diag_resources_t a = stats(&ctx);
    CHECK(a.oldest_ack_us == ack && a.overdue_txns == !!ack && a.overdue_blocks == !!ack);
    CHECK(a.counts.overdue_ack == (ack ? 2u : 0u));
    CHECK(gpib_deinit(&ctx) == GPIB_BUSY_RESOURCES);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(owners(&ctx, bytes, sizeof(bytes)).tx == 1);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(stats(&ctx).counts.late_ack == a.counts.overdue_ack);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
    start(&ctx, &m);
    CHECK(!stats(&ctx).counts.overdue_ack && stats(&ctx).epoch != a.epoch);
    REQUIRE(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    mock_advance_us(&m, ack);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK); /* no intervening process */
    CHECK(stats(&ctx).counts.late_ack == !!ack);
}

static void mailbox(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    start(&ctx, &m);
    gpib_request_t r = write_req();
    gpib_handle_t t, b;
    uint64_t limit = GPIB_CFG_MAILBOX_WARN_US;
    REQUIRE(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
    REQUIRE(gpib_executor_try_publish(&ctx));
    mock_advance_us(&m, limit);
    CHECK(gpib_diag_check(&ctx) == GPIB_OK);
    CHECK(gpib_diag_check(&ctx) == GPIB_OK);
    gpib_diag_resources_t a = stats(&ctx);
    CHECK(a.action_state == GPIB_ACTION_PUBLISHED && a.mailbox_us == limit);
    CHECK(a.mailbox_stalled == !!limit && !a.executor_stalled);
    REQUIRE(gpib_executor_step(&ctx));
    CHECK(!stats(&ctx).mailbox_stalled);
    REQUIRE(gpib_diag_set_stall_us(&ctx, 50) == GPIB_OK);
    m.bytes_per_transfer = 0;
    mock_advance_us(&m, 51);
    CHECK(gpib_diag_check(&ctx) == GPIB_OK);
    a = stats(&ctx);
    CHECK(a.executor_stalled && !a.mailbox_stalled && a.quiet_us == 51);
    m.bytes_per_transfer = 8;
    CHECK(!gpib_executor_step(&ctx));
    mock_advance_us(&m, limit);
    CHECK(gpib_diag_check(&ctx) == GPIB_OK);
    a = stats(&ctx);
    CHECK(a.action_state == GPIB_ACTION_QUIESCED && a.mailbox_stalled == !!limit);
    CHECK(!a.counts.block_ack && !a.executor_stalled);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_NO_RESULT);
    gpib_executor_account(&ctx);
    a = stats(&ctx);
    CHECK(a.counts.mailbox_waits == (limit ? 2u : 0u) && !a.mailbox_stalled);
    CHECK(a.counts.block_ack == 1 && a.counts.txn_ack == 1);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    m.stuck_quiesce = true;
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    mock_advance_us(&m, limit);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    a = stats(&ctx);
    CHECK(a.detach_pending && a.detach_stalled == !!limit && a.detach_us == limit);
    m.stuck_quiesce = false;
    CHECK(gpib_process(&ctx) == GPIB_OK);
    a = stats(&ctx);
    CHECK(!a.detach_pending && !a.detach_stalled && a.counts.detach_waits == !!limit);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

static void quarantine(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    start(&ctx, &m);
    gpib_request_t r = write_req();
    gpib_handle_t t, b;
    REQUIRE(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
    mock_push_event(&m, (gpib_port_event_t){ .type = GPIB_PEVT_HISTORY_LOST });
    CHECK(gpib_process(&ctx) == GPIB_OK);
    mock_advance_us(&m, GPIB_CFG_ACK_WARN_US);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    gpib_diag_resources_t a = stats(&ctx);
    CHECK(a.quarantined == 1 && !a.counts.overdue_ack && !a.counts.block_ack);
    CHECK(slot(&ctx, b).quarantined && !slot(&ctx, b).ready);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_NO_RESULT);
    CHECK(owners(&ctx, bytes + 8, 1).tx == 1);
}

static bool capture(void *data, const char *line, size_t n) {
    REQUIRE(n <= GPIB_DIAG_LINE_MAX);
    memcpy(data, line, n);
    ((char *)data)[n] = 0;
    return true;
}

static void telemetry(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t m;
    start(&ctx, &m);
    gpib_diag_stream_t stream = {0};
    char line[GPIB_DIAG_LINE_MAX + 1];
    gpib_request_t r = write_req();
    gpib_handle_t t, b;
    ctx.block[0].generation = UINT32_MAX;
    REQUIRE(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
    gpib_status_t status;
    do {
        status = gpib_diag_poll(&ctx, &stream, 0, 0, capture, line);
    } while (status == GPIB_OK);
    CHECK(status == GPIB_NO_RESULT);
    CHECK(strstr(line, "ev=BLOCK_HOLD block=0 txn=0 buf=TX gen=4294967295") != NULL);
    REQUIRE(gpib_diag_poll(&ctx, &stream, 1, 1, capture, line) == GPIB_OK);
    CHECK(strstr(line, " q=1 ta=0 ba=0 mb=0 detach=0") != NULL);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(gpib_diag_exclude(&ctx, GPIB_DIAG_RESOURCES) == GPIB_OK);
    uint64_t before = ctx.trace_dropped + ctx.trace_count;
    mock_advance_us(&m, GPIB_CFG_ACK_WARN_US);
    CHECK(gpib_diag_check(&ctx) == GPIB_OK);
    CHECK(ctx.trace_dropped + ctx.trace_count == before);
    CHECK(stats(&ctx).counts.overdue_ack == (GPIB_CFG_ACK_WARN_US ? 2u : 0u));
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(stats(&ctx).retired_blocks == 1 && stats(&ctx).borrowed_tx == 0);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
}
#endif

void suite_resources(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    gpib_diag_resources_t a;
    gpib_diag_buffer_t b;
    gpib_diag_slot_t s;
    CHECK(gpib_diag_resources(NULL, &a) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_diag_check(NULL) == GPIB_INVALID_ARGUMENT);
#if GPIB_CFG_DIAG_LEVEL >= 2
    CHECK(gpib_diag_resources(&ctx, &a) == GPIB_INVALID_HANDLE);
    CHECK(gpib_diag_buffer(&ctx, bytes, 0, &b) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_diag_slot(&ctx, GPIB_HANDLE_TXN, 0, &s) == GPIB_INVALID_HANDLE);
    reuse();
    backpressure();
    pools();
    loans();
    descriptors_and_events();
    timers();
    mailbox();
    quarantine();
    telemetry();
#else
    CHECK(gpib_diag_resources(&ctx, &a) == GPIB_UNSUPPORTED);
    CHECK(gpib_diag_buffer(&ctx, &a, 1, &b) == GPIB_UNSUPPORTED);
    CHECK(gpib_diag_slot(&ctx, GPIB_HANDLE_TXN, 0, &s) == GPIB_UNSUPPORTED);
    CHECK(gpib_diag_check(&ctx) == GPIB_UNSUPPORTED);
#endif
}
