/* R28. Exercise the same parser and passive diagnostics in both roles. */
#include <string.h>
#include "gpib/gpib_4882.h"
#include "test_util.h"

static gpib_4882_t module;
static void init(void) {
    gpib_4882_init(&module, "ACME,UNIT,0,V");
}

static void feed(const char *line) {
    REQUIRE(gpib_4882_feed(&module, line, strlen(line)));
}

#if GPIB_CFG_DIAG_LEVEL > 0
static gpib_4882_report_t report(void) {
    gpib_4882_report_t r;
    REQUIRE(gpib_4882_diag(&module, &r) == GPIB_OK);
    return r;
}

static void registers(void) {
    init();
    feed("*CLS;*ESE 32;*SRE 32;*BAD\n");
    gpib_4882_report_t r = report();
    CHECK(r.esr == 32 && r.ese == 32 && r.sre == 32 && r.stb == 32);
    CHECK(r.mss && r.reqt && r.enabled == 32 && r.dirty);
    CHECK(r.counts.messages == 1 && r.counts.units == 4 && r.message == 1);
    CHECK(r.last_error.code == -113 && r.last_error.offset == 21 && r.last_error.message == 1);
    CHECK(gpib_4882_stb_dirty(&module));
    r = report();
    CHECK(!r.dirty && r.esr == 32 && r.reqt && !gpib_4882_stb_dirty(&module));
    feed("*ESR?\n");
    r = report();
    CHECK(r.errors == 1 && !r.esr && !r.mss && !r.reqt && r.stb == 16);
    CHECK(r.output == 3 && r.available && r.remaining == 3 && r.counts.responses == 1);
    CHECK(!gpib_4882_confirm(&module, 4));
    CHECK(gpib_4882_confirm(&module, 1));
    r = report();
    CHECK(r.confirmed == 1 && r.remaining == 2 && r.counts.rejected_confirms == 1);
    CHECK(gpib_4882_confirm(&module, 2));
    r = report();
    CHECK(!r.output && !r.stb && r.counts.consumed == 1 && r.counts.peak_output == 3);
    feed("*CLS\n");
    r = report();
    CHECK(!r.errors && r.counts.errors == 1 && r.last_error.code == -113);
    CHECK(!gpib_4882_talk_request(&module));
    CHECK(report().last_error.code == -420);
}

static void framing(void) {
    static char large[GPIB_4882_INPUT_LIMIT + 10u];
    init();
    memset(large, 'x', sizeof(large));
    CHECK(!gpib_4882_feed(&module, large, sizeof(large)));
    gpib_4882_report_t r = report();
    CHECK(r.suppressed && r.counts.suppressed == 1 && r.counts.input_overruns == 1);
    CHECK(r.input == GPIB_4882_INPUT_LIMIT && r.counts.peak_input == r.input);
    CHECK(r.last_error.code == -100 && r.last_error.offset == r.input);
    CHECK(!gpib_4882_feed_end(&module));
    CHECK(!gpib_4882_feed(&module, "#15ab", 5));
    CHECK(report().block_left == 3);
    CHECK(!gpib_4882_feed_end(&module));
    CHECK(report().last_error.code == -161);
    CHECK(!gpib_4882_feed(&module, "'x", 2));
    CHECK(!gpib_4882_feed_end(&module));
    CHECK(report().last_error.code == -151);
    feed("*CLS;*IDN?;*OPC?\n");
    CHECK(report().last_error.code == -440);
    CHECK(gpib_4882_confirm(&module, 1));
    feed("*OPC\n");
    r = report();
    CHECK(r.last_error.code == -410 && r.counts.discarded == 1);
    CHECK(r.counts.suppressed == 3 && r.counts.input_overruns == 1);
    gpib_4882_set_pending(&module, true);
    feed("*SRE?;*WAI;*OPC?\n");
    r = report();
    CHECK(r.waiting && r.pending && !r.available && r.output && !r.remaining);
    CHECK(r.resume_at == 11 && r.counts.waits == 1);
    gpib_4882_set_pending(&module, false);
    r = report();
    CHECK(!r.waiting && !r.pending && r.available && r.counts.resumes == 1);
    gpib_4882_device_clear(&module);
    CHECK(report().counts.discarded == 2);
    gpib_4882_set_pending(&module, true);
    feed("*OPC?\n");
    uint32_t previous = report().counts.errors;
    feed("*OPC\n");
    CHECK(report().counts.errors == previous + 1 && report().last_error.code == -410);
}

static void sources(void) {
    init();
    uint16_t data[1];
    gpib_4882_source_t src[] = {
        { .summary = 1, .queue = true, .fifo = { .items = data, .capacity = 1 } },
        { .summary = 2, .reg = { .rising = 7 } }
    };
    REQUIRE(gpib_4882_bind_sources(&module, src, 2));
    REQUIRE(gpib_4882_enqueue(&module, 1, 23));
    CHECK(!gpib_4882_enqueue(&module, 1, 42));
    REQUIRE(gpib_4882_condition(&module, 2, 5));
    gpib_4882_report_t r = report();
    CHECK(r.source_count == 2 && r.counts.fifo_rejects == 1 && !r.errors);
    CHECK(r.sources[0].count == 1 && r.sources[0].capacity == 1 && r.sources[0].queue);
    CHECK(r.sources[1].events == 5 && r.sources[1].condition == 5 && r.sources[1].enable == 7);
    REQUIRE(gpib_4882_source_query(&module, 1, GPIB_4882_FIFO));
    CHECK(!report().sources[0].count && !memcmp(module.resp, "23\n", 3));
    CHECK(report().sources[1].events == 5);
    init();
}
#endif

#if GPIB_CFG_DIAG_LEVEL > 0 || GPIB_CFG_SCPI_QUERIES
/* Move the head through every physical slot and overflow a wrapped FIFO.
 * With a single slot even the original error is replaced by the marker. */
static void wrapped_errors(void) {
    gpib_4882_error_t e;
    init();
    for (unsigned i = 0; i < GPIB_CFG_ERROR_DEPTH; ++i)
        REQUIRE(gpib_4882_report_error(&module, (int16_t)(i + 1u)) == GPIB_OK);
    for (unsigned i = 0; i < GPIB_CFG_ERROR_DEPTH + 1u; ++i) {
        REQUIRE(gpib_4882_error_pop(&module, &e) == GPIB_OK);
        CHECK(e.code == (int)(i + 1u));
        REQUIRE(gpib_4882_report_error(&module, (int16_t)(GPIB_CFG_ERROR_DEPTH + i + 1u)) == GPIB_OK);
    }
    for (unsigned i = 0; i < 17; ++i)
        REQUIRE(gpib_4882_report_error(&module, -222) == GPIB_OK);
#if GPIB_CFG_DIAG_LEVEL > 0
    gpib_4882_report_t r = report();
    CHECK(r.errors == GPIB_CFG_ERROR_DEPTH && r.counts.lost_errors == 18);
    CHECK(r.last_error.code == -222 && r.counts.errors == 2u * GPIB_CFG_ERROR_DEPTH + 18u);
#endif
    for (unsigned i = 0; i < GPIB_CFG_ERROR_DEPTH; ++i) {
        REQUIRE(gpib_4882_error_peek(&module, 0, &e) == GPIB_OK);
        int expected = i + 1u == GPIB_CFG_ERROR_DEPTH ? -350 : (int)(GPIB_CFG_ERROR_DEPTH + 2u + i);
        CHECK(e.code == expected);
        REQUIRE(gpib_4882_error_pop(&module, &e) == GPIB_OK);
        CHECK(e.code == expected);
    }
    CHECK(gpib_4882_error_pop(&module, &e) == GPIB_NO_RESULT);
}

static void errors(void) {
    gpib_4882_error_t e;
    static const struct { const char *line; int code; unsigned esr; } cases[] = {
        {"*CLS;*BAD 1\n", -113, 32},
        {"*CLS;*XXX?\n", -113, 32}, {"*CLS;*ESE\n", -109, 32},
        {"*CLS;*SRE abc\n", -120, 32}, {"*CLS;*ESE 256\n", -222, 16},
        {"*CLS;*IDN? 2\n", -108, 32}
    };
    for (unsigned i = 0; i < sizeof(cases)/sizeof(*cases); ++i) {
        init();
        feed(cases[i].line);
        CHECK(module.esr == cases[i].esr);
        REQUIRE(gpib_4882_error_peek(&module, 0, &e) == GPIB_OK);
        CHECK(e.code == cases[i].code && e.offset == 5);
        CHECK(gpib_4882_error_peek(&module, SIZE_MAX, &e) == GPIB_NO_RESULT);
        REQUIRE(gpib_4882_error_pop(&module, &e) == GPIB_OK);
        CHECK(gpib_4882_error_peek(&module, 0, &e) == GPIB_NO_RESULT);
        CHECK(module.esr == cases[i].esr);
    }
    init();
    for (int i = 0; i < GPIB_CFG_ERROR_DEPTH; ++i)
        CHECK(gpib_4882_report_error(&module, (int16_t)(i + 1)) == GPIB_OK);
    CHECK(gpib_4882_report_error(&module, -222) == GPIB_OK);
    CHECK(gpib_4882_report_error(&module, -420) == GPIB_OK);
#if GPIB_CFG_DIAG_LEVEL > 0
    gpib_4882_report_t r = report();
    CHECK(r.errors == GPIB_CFG_ERROR_DEPTH && r.counts.lost_errors == 3);
    CHECK(r.counts.peak_errors == GPIB_CFG_ERROR_DEPTH && r.last_error.code == -420);
#endif
    for (int i = 0; i < GPIB_CFG_ERROR_DEPTH; ++i) {
        REQUIRE(gpib_4882_error_pop(&module, &e) == GPIB_OK);
        CHECK(e.code == (i == GPIB_CFG_ERROR_DEPTH - 1 ? -350 : i + 1));
    }
    CHECK(gpib_4882_error_pop(&module, &e) == GPIB_NO_RESULT);
    for (int i = 0; i < GPIB_CFG_ERROR_DEPTH + 3; ++i) {
        gpib_4882_device_error(&module);
        REQUIRE(gpib_4882_error_pop(&module, &e) == GPIB_OK);
        CHECK(e.code == -300 && e.offset == UINT16_MAX);
    }
    CHECK(gpib_4882_report_error(&module, 1) == GPIB_OK);
    gpib_4882_device_clear(&module);
    feed("*RST\n");
    CHECK(gpib_4882_error_peek(&module, 0, &e) == GPIB_OK && e.code == 1);
    feed("*CLS\n");
    CHECK(gpib_4882_error_peek(&module, 0, &e) == GPIB_NO_RESULT);
}
#endif

static void queries(void) {
    init();
    feed("*CLS;*SRE 999\n");
    feed(":system:error:count?\n");
#if GPIB_CFG_SCPI_QUERIES
    CHECK(module.resp_len == 1 && module.resp[0] == '1');
    gpib_4882_response_consumed(&module);
    feed("SYST:ERR:NEXT?;SYST:ERR:COUN?\n");
    const char *expected = "-222,\"Data out of range\";0\n";
    CHECK(module.resp_len + 1u == strlen(expected) && !memcmp(module.resp, expected, strlen(expected)));
    gpib_4882_response_consumed(&module);
    feed("SYST:ERR?\n");
    CHECK(module.resp_len == 12 && !memcmp(module.resp, "0,\"No error\"\n", 13));
    CHECK(module.esr == 16);
    gpib_4882_response_consumed(&module);
    feed("*CLS;SYST:ERRO?\n");
    CHECK(!module.resp_len && module.esr == 32);
#else
    CHECK(!module.resp_len && module.esr == 48);
#endif
}

#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER && GPIB_CFG_DIAG_LEVEL > 0
#include "gpib/gpib_storage.h"
#include "mock_port.h"
static void remote(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t port;
    mock_init(&port);
    gpib_init_params_t p = {.port = &port.base, .system_controller = true, .own_address.primary = 5};
    REQUIRE(gpib_init(&ctx, &p) == GPIB_OK);
    REQUIRE(gpib_start(&ctx) == GPIB_OK);
    static const struct {
        const char *line;
        gpib_diag_reply_t query;
        int code;
        bool valid;
    } vectors[] = {
        {"-222,\"Out of range\"\r\n", GPIB_REPLY_SCPI, -222, true},
        {"+0,\"No error\"\n", GPIB_REPLY_SCPI, 0, true},
        {"123, 'test''s result'", GPIB_REPLY_SCPI, 123, true},
        {"-222,\"unfinished\n", GPIB_REPLY_SCPI, 0, false},
        {"9999999999999", GPIB_REPLY_SCPI, 0, false},
        {" 255\n", GPIB_REPLY_ESR, 255, true},
        {"256\n", GPIB_REPLY_STB, 0, false},
        {"1;2", GPIB_REPLY_STB, 0, false},
        {"-1", GPIB_REPLY_ESE, 0, false},
        {"+64", GPIB_REPLY_SRE, 64, true},
        {"32", GPIB_REPLY_STB, 32, true}
    };
    uint8_t rx[64];
    for (unsigned i = 0; i < sizeof(vectors)/sizeof(*vectors); ++i) {
        size_t n = strlen(vectors[i].line);
        port.rx_src = (const uint8_t *)vectors[i].line;
        port.rx_len = n;
        port.rx_pos = 0;
        port.bytes_per_transfer = sizeof(rx);
        gpib_request_t req = {.kind = GPIB_REQ_READ, .address.primary = 6,
                              .rx_data = rx, .rx_cap = n, .rx_min_bytes = n};
        gpib_handle_t t, b;
        REQUIRE(gpib_submit(&ctx, &req, &t, &b) == GPIB_OK);
        int16_t value = 1234;
        CHECK(gpib_diag_4882_reply(&ctx, b, vectors[i].query, &value) == GPIB_NO_RESULT);
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
        REQUIRE(gpib_result_ack(&ctx, t) == GPIB_OK);
        gpib_status_t rc = gpib_diag_4882_reply(&ctx, b, vectors[i].query, &value);
        CHECK(rc == (vectors[i].valid ? GPIB_OK : GPIB_INVALID_ARGUMENT));
        CHECK(value == (vectors[i].valid ? vectors[i].code : 1234));
        CHECK(!memcmp(rx, vectors[i].line, n) && port.tx_accepted == 0);
        REQUIRE(gpib_result_ack(&ctx, b) == GPIB_OK);
        CHECK(gpib_diag_4882_reply(&ctx, b, vectors[i].query, &value) == GPIB_INVALID_HANDLE);
    }
    REQUIRE(gpib_request_shutdown(&ctx) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(gpib_deinit(&ctx) == GPIB_OK);
}
#endif

void suite_msgdiag(void) {
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER && GPIB_CFG_DIAG_LEVEL > 0
    remote();
#endif
    init();
    CHECK(gpib_4882_diag(&module, NULL) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_4882_error_pop(&module, NULL) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_4882_report_error(&module, 0) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_4882_report_error(&module, -350) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_4882_report_error(&module, -200) == GPIB_OK && module.esr == 144);
#if GPIB_CFG_DIAG_LEVEL > 0
    registers();
    framing();
    sources();
#else
    gpib_4882_report_t r;
    CHECK(gpib_4882_diag(&module, &r) == GPIB_UNSUPPORTED);
#endif
#if GPIB_CFG_DIAG_LEVEL > 0 || GPIB_CFG_SCPI_QUERIES
    errors();
    wrapped_errors();
#else
    gpib_4882_error_t e;
    CHECK(gpib_4882_error_pop(&module, &e) == GPIB_UNSUPPORTED);
#endif
    queries();
}
