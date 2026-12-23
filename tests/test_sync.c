#include "gpib/gpib_4882.h"
#include "test_util.h"
#include <string.h>

void sync_bus(void);

#define SEND(m, s) REQUIRE(gpib_4882_feed((m), (s), sizeof(s)-1))

static void prefix(void) {
    const char *cases[] = { "*ESE?;*OPC?\n", "*SRE?;*WAI\n" };
    for (unsigned i = 0; i < 2; ++i) {
        gpib_4882_t m;
        gpib_4882_init(&m, "AC,M,0,V");
        SEND(&m, "*CLS;*ESE 1;*SRE 48;*OPC\n");
        REQUIRE(m.reqt);
        m.reqt = false; /* emulate successful publication */
        gpib_4882_set_pending(&m, true);
        REQUIRE(gpib_4882_feed(&m, cases[i], strlen(cases[i])));
        CHECK(m.stb == 32 && m.mss && !m.reqt);
        gpib_4882_set_pending(&m, false);
        CHECK(m.stb == 48 && m.reqt);
    }
}

static void expect(gpib_4882_t *m, const char *s) {
    size_t n;
    const char *wire = gpib_4882_wire(m, &n);
    REQUIRE(wire && n == strlen(s) && !memcmp(wire, s, n));
    CHECK(m->stb & 16);
    REQUIRE(gpib_4882_confirm(m, n));
    CHECK(!(m->stb & 16));
}

static void silent(gpib_4882_t *m) {
    size_t n = 1;
    CHECK(!(m->stb & 16) && !gpib_4882_wire(m, &n) && !n);
}

/* Independent oracle: every subset and every completion order of four
 * operations, with and without a fifth (legacy) source of work. */
static void orders(void) {
    for (unsigned subset = 0; subset < 16; ++subset) {
        for (unsigned order = 0; order < 24; ++order) {
            for (unsigned legacy = 0; legacy < 2; ++legacy) {
                gpib_4882_t m;
                uint32_t slots[4], jobs[4];
                gpib_4882_sync_t sync = { .tickets = slots, .capacity = 4 };
                gpib_4882_init(&m, "AC,M,0,V");
                REQUIRE(gpib_4882_bind_sync(&m, &sync));
                gpib_4882_set_pending(&m, legacy != 0);
                for (unsigned i = 0; i < 4; ++i) {
                    jobs[i] = gpib_4882_begin(&m, (subset & (1u << i)) != 0);
                    REQUIRE(jobs[i]);
                }
                CHECK(!gpib_4882_begin(&m, true));
                SEND(&m, "*CLS;*ESE 1;*SRE 48;*OPC;*OPC?\n");
                unsigned remaining = subset, code = order;
                bool taken = false;
                for (unsigned n = 4; ; --n) {
                    bool ready = !remaining && !(legacy && n);
                    CHECK(gpib_4882_nop(&m) == ready);
                    CHECK(m.esr == (ready ? 1 : 0));
                    CHECK(m.opc_armed == !ready);
                    if (ready && !taken) {
                        CHECK(m.stb == 48 && m.reqt);
                        expect(&m, "1\n");
                        taken = true;
                    } else {
                        silent(&m);
                        CHECK(m.stb == (ready ? 32 : 0));
                    }
                    if (!n) break;
                    unsigned k = code % n, i = 0;
                    code /= n;
                    while (!jobs[i] || k) {
                        if (jobs[i]) --k;
                        ++i;
                    }
                    REQUIRE(gpib_4882_finish(&m, jobs[i], GPIB_4882_COMPLETE));
                    CHECK(!gpib_4882_finish(&m, jobs[i], GPIB_4882_EXEC_ERROR));
                    jobs[i] = 0;
                    remaining &= ~(1u << i);
                    if (n == 1) gpib_4882_set_pending(&m, false);
                }
                CHECK(taken && !m.pending);
            }
        }
    }
}

typedef struct {
    uint32_t tickets[12];
    unsigned calls;
    gpib_4882_trigger_result_t mode;
} fixture_t;

static gpib_4882_trigger_result_t launch(void *user, uint32_t id) {
    fixture_t *d = user;
    REQUIRE(id && d->calls < 12);
    d->tickets[d->calls++] = id;
    return d->mode;
}

static void barriers(void) {
    uint32_t slots[2];
    fixture_t d = { .mode = GPIB_4882_TRIGGER_PENDING };
    gpib_4882_sync_t sync = { .tickets = slots, .capacity = 2,
                              .trigger = launch, .user = &d };
    gpib_4882_t m;
    gpib_4882_init(&m, "AC,M,0,V");
    REQUIRE(gpib_4882_bind_sync(&m, &sync));
    SEND(&m, "*CLS;*TRG;*TRG;*WAI;*ESE 8;*TRG;*WAI;*ESE?\n");
    CHECK(d.calls == 2 && !m.ese && gpib_4882_holdoff(&m));
    CHECK(!gpib_4882_get(&m) && !m.esr);
    CHECK(!gpib_4882_accept(&m, "*RST\n", 5));
    gpib_4882_set_pending(&m, false);
    REQUIRE(gpib_4882_finish(&m, d.tickets[1], GPIB_4882_EXEC_ERROR));
    CHECK(m.esr == 16 && !m.ese && gpib_4882_holdoff(&m));
    REQUIRE(gpib_4882_finish(&m, d.tickets[0], GPIB_4882_ABORT));
    CHECK(d.calls == 3 && m.ese == 8 && gpib_4882_holdoff(&m));
    CHECK(!gpib_4882_finish(&m, d.tickets[0], GPIB_4882_COMPLETE));
    silent(&m);
    REQUIRE(gpib_4882_finish(&m, d.tickets[2], GPIB_4882_COMPLETE));
    expect(&m, "8\n");
    CHECK(m.esr == 16 && gpib_4882_nop(&m));

    SEND(&m, "*CLS;*TRG;*OPC;*WAI;*ESR?\n");
    REQUIRE(gpib_4882_finish(&m, d.tickets[3], GPIB_4882_EXEC_ERROR));
    expect(&m, "17\n");
    CHECK(!m.esr);
    SEND(&m, "*TRG;*WAI;*CLS;*RST;*ESE 9\n");
    CHECK(m.ese == 8 && gpib_4882_holdoff(&m));
    REQUIRE(gpib_4882_finish(&m, d.tickets[4], GPIB_4882_COMPLETE));
    CHECK(m.ese == 9 && !gpib_4882_holdoff(&m));

    /* Both schedules of 12.7. No implicit WAI or snapshot at *OPC. */
    SEND(&m, "*CLS;*TRG;*OPC;*TRG\n");
    REQUIRE(gpib_4882_finish(&m, d.tickets[5], GPIB_4882_COMPLETE));
    CHECK(!m.esr);
    CHECK(gpib_4882_get(&m));
    CHECK(!gpib_4882_get(&m) && m.esr == 16 && d.calls == 8);
    REQUIRE(gpib_4882_finish(&m, d.tickets[6], GPIB_4882_COMPLETE));
    CHECK(m.esr == 16);
    REQUIRE(gpib_4882_finish(&m, d.tickets[7], GPIB_4882_COMPLETE));
    CHECK(m.esr == 17);
    SEND(&m, "*CLS;*OPC;*TRG\n");
    CHECK(m.esr == 1 && !gpib_4882_nop(&m));
    SEND(&m, "*ESR?\n");
    expect(&m, "1\n");
    REQUIRE(gpib_4882_finish(&m, d.tickets[8], GPIB_4882_COMPLETE));
    CHECK(!m.esr);
    d.mode = GPIB_4882_TRIGGER_REJECT;
    CHECK(!gpib_4882_get(&m) && m.esr == 16 && gpib_4882_nop(&m));
    d.mode = GPIB_4882_TRIGGER_DONE;
    SEND(&m, "*CLS;*TRG;*OPC?\n");
    expect(&m, "1\n");
    CHECK(!m.esr && gpib_4882_nop(&m) && !slots[0] && !slots[1]);
}

static void cancellation(void) {
    uint32_t slots[2];
    gpib_4882_sync_t sync = { .tickets = slots, .capacity = 2 };
    gpib_4882_t m;
    gpib_4882_init(&m, "AC,M,0,V");
    REQUIRE(gpib_4882_bind_sync(&m, &sync));
    uint32_t old = gpib_4882_begin(&m, true);
    uint32_t background = gpib_4882_begin(&m, false);
    SEND(&m, "*CLS;*OPC;*RST\n");
    CHECK(!m.esr && gpib_4882_nop(&m) && !slots[0] && !slots[1]);
    uint32_t id = gpib_4882_begin(&m, true);
    REQUIRE(id && id != old);
    SEND(&m, "*OPC;*OPC?\n");
    CHECK(!gpib_4882_finish(&m, old, GPIB_4882_COMPLETE));
    CHECK(!gpib_4882_finish(&m, background, GPIB_4882_EXEC_ERROR));
    CHECK(!gpib_4882_talk_request(&m) && !m.esr);
    gpib_4882_device_clear(&m);
    CHECK(!gpib_4882_nop(&m) && !m.opc_armed);
    REQUIRE(gpib_4882_finish(&m, id, GPIB_4882_COMPLETE));
    silent(&m);
    CHECK(!m.esr);
    id = gpib_4882_begin(&m, true);
    SEND(&m, "*OPC;*CLS;*OPC?\n");
    CHECK(!gpib_4882_nop(&m) && !m.opc_armed);
    silent(&m);
    REQUIRE(gpib_4882_finish(&m, id, GPIB_4882_ABORT));
    expect(&m, "1\n");
    CHECK(!m.esr);
    id = gpib_4882_begin(&m, true);
    SEND(&m, "*OPC;*OPC?\n");
    SEND(&m, "*ESR?\n");
    expect(&m, "4\n");
    REQUIRE(gpib_4882_finish(&m, id, GPIB_4882_COMPLETE));
    CHECK(m.esr == 1);
    silent(&m);
    id = gpib_4882_begin(&m, true);
    SEND(&m, "*CLS;*OPC;*WAI;*ESE 7\n");
    CHECK(id && gpib_4882_holdoff(&m));
    gpib_4882_init(&m, "AC,M,0,V");
    REQUIRE(gpib_4882_bind_sync(&m, &sync));
    CHECK(gpib_4882_nop(&m) && !gpib_4882_holdoff(&m) && !m.opc_armed);
    CHECK(m.esr == 128 && !m.ese && !slots[0]);
}

static void limits(void) {
    uint32_t slots[32];
    gpib_4882_sync_t sync = { .tickets = slots };
    gpib_4882_t m;
    gpib_4882_init(&m, "AC,M,0,V");
    CHECK(!gpib_4882_begin(&m, true) && !gpib_4882_bind_sync(&m, &sync));
    sync.capacity = 33;
    CHECK(!gpib_4882_bind_sync(&m, &sync));
    sync.capacity = 32;
    REQUIRE(gpib_4882_bind_sync(&m, &sync));
    CHECK(!gpib_4882_bind_sync(&m, &sync));
    REQUIRE(gpib_4882_begin(&m, false) == 1);
    sync.serial = UINT32_MAX;
    REQUIRE(gpib_4882_begin(&m, false) == 2);
    for (unsigned i = 2; i < 31; ++i) REQUIRE(gpib_4882_begin(&m, false));
    CHECK(gpib_4882_nop(&m));
    uint32_t t = gpib_4882_begin(&m, true);
    REQUIRE(t && !gpib_4882_nop(&m));
    CHECK(!gpib_4882_finish(&m, 0, GPIB_4882_COMPLETE));
    CHECK(!gpib_4882_finish(&m, t, (gpib_4882_completion_t)77));
    CHECK(!gpib_4882_nop(&m));
    REQUIRE(gpib_4882_finish(&m, t, GPIB_4882_COMPLETE));
    CHECK(gpib_4882_nop(&m));
}

static bool defer_test(void *user, uint32_t token, int32_t *value) {
    (void)value;
    *(uint32_t *)user = token;
    return false;
}

static void sequential(void) {
    gpib_4882_t m;
    uint32_t slots[2], test_token = 0;
    gpib_4882_ops_t ops = { .self_test = defer_test, .user = &test_token };
    gpib_4882_sync_t sync = { .tickets = slots, .capacity = 2 };
    gpib_4882_init_ex(&m, "AC,M,0,V", &ops);
    REQUIRE(gpib_4882_bind_sync(&m, &sync));
    uint32_t a = gpib_4882_begin(&m, true);
    uint32_t b = gpib_4882_begin(&m, false);
    SEND(&m, "*CLS;*TST?;*ESE 1;*OPC;*WAI;*ESR?\n");
    CHECK(test_token && !m.ese && !m.opc_armed && !gpib_4882_holdoff(&m));
    silent(&m);
    REQUIRE(gpib_4882_test_done(&m, test_token, 0));
    CHECK(m.ese == 1 && m.opc_armed && gpib_4882_holdoff(&m));
    silent(&m);
    REQUIRE(gpib_4882_finish(&m, a, GPIB_4882_COMPLETE));
    expect(&m, "0;1\n");
    CHECK(!m.esr && gpib_4882_nop(&m));
    REQUIRE(gpib_4882_finish(&m, b, GPIB_4882_EXEC_ERROR));
    CHECK(m.esr == 16);
    /* Completion of a tracked job cannot clear the aggregate group. */
    gpib_4882_set_pending(&m, true);
    a = gpib_4882_begin(&m, true);
    SEND(&m, "*CLS;*OPC;*OPC?\n");
    REQUIRE(gpib_4882_finish(&m, a, GPIB_4882_COMPLETE));
    CHECK(!gpib_4882_nop(&m) && m.opc_armed && !m.esr);
    silent(&m);
    gpib_4882_set_pending(&m, false);
    expect(&m, "1\n");
    CHECK(m.esr == 1);
    /* A resumed self-test may itself run into another barrier. */
    SEND(&m, "*CLS;*ESE 1;*SRE 48;*OPC\n");
    REQUIRE(m.reqt);
    m.reqt = false;
    a = gpib_4882_begin(&m, true);
    SEND(&m, "*TST?;*WAI;*ESE?\n");
    REQUIRE(gpib_4882_test_done(&m, test_token, 0));
    CHECK(gpib_4882_holdoff(&m) && m.stb == 32 && !m.reqt);
    REQUIRE(gpib_4882_finish(&m, a, GPIB_4882_COMPLETE));
    CHECK(m.reqt && m.stb == 48);
    expect(&m, "0;1\n");
    /* A real non-MAV reason must survive suspension. */
    a = gpib_4882_begin(&m, true);
    SEND(&m, "*CLS;*SRE 48;*ESE 16;*ESE?;*SRE 256;*OPC?\n");
    CHECK(m.esr == 16 && m.stb == 32 && m.reqt);
    REQUIRE(gpib_4882_finish(&m, a, GPIB_4882_COMPLETE));
    expect(&m, "16;1\n");
}

void suite_sync(void) {
    sequential();
    limits();
    orders();
    barriers();
    cancellation();
    prefix();
    sync_bus();
}
