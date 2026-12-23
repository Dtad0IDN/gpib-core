#include "gpib/gpib_4882.h"
#include "test_util.h"
#include <string.h>

#define ID "AC,M,0,V"
#define SEND(m, s) REQUIRE(gpib_4882_feed((m), (s), sizeof(s)-1))

typedef struct device {
    unsigned resets, triggers, tests;
    uint32_t token;
    int32_t result;
    bool defer;
    gpib_4882_trigger_result_t mode;
} device_t;

static void reset(void *arg) {
    device_t *d = arg;
    ++d->resets;
}

static gpib_4882_trigger_result_t trigger(void *arg) {
    device_t *d = arg;
    ++d->triggers;
    return d->mode;
}

static bool test(void *arg, uint32_t token, int32_t *result) {
    device_t *d = arg;
    ++d->tests;
    d->token = token;
    *result = d->result;
    return !d->defer;
}

static void init(gpib_4882_t *m, const gpib_4882_ops_t *ops) {
    gpib_4882_init_ex(m, ID, ops);
    SEND(m, "*CLS\n");
}

static void answer(gpib_4882_t *m, const char *expected) {
    size_t n;
    const char *p = gpib_4882_wire(m, &n);
    REQUIRE(p && n == strlen(expected));
    CHECK(!memcmp(p, expected, n));
    CHECK(m->stb & 16);
    REQUIRE(gpib_4882_confirm(m, n));
}

static void silent(gpib_4882_t *m) {
    size_t n;
    CHECK(!(m->stb & 16));
    CHECK(!gpib_4882_response(m, &n) && !n);
    CHECK(!gpib_4882_wire(m, &n) && !n);
    CHECK(!gpib_4882_confirm(m, 1));
}

/* Table 10-2. Unsupported optional headers must be rejected even
 * with otherwise plausible arguments and valid device capabilities. */
static void headers(void) {
    static const char *optional[] = {
        "*AAD","*CAL?","*DDT #10","*DDT?","*DLF","*DMC 'M',#10",
        "*EMC 1","*EMC?","*GMC? 'M'","*LMC?","*LRN?","*OPT?","*PMC",
        "*PSC 1","*PSC?","*PUD #10","*PUD?","*RCL 0","*RDT #10","*RDT?",
        "*SAV 0","*RMC 'M'","*SDS"
    };
    static const char *bad[] = {
        "*CLS?", "*CLS 1","*ESE", "*ESE? 1","*ESR","*ESR? 1","*IDN",
        "*IDN? 1","*IST","*IST? 0","*OPC 1","*OPC? 1","*PCB?","*PCB 1,",
        "*PRE","*PRE? 0","*RST?","*RST 1","*SRE","*SRE? 1","*STB","*STB? 1",
        "*TRG?","*TRG 1","*TST","*TST? 1","*WAI?","*WAI 0","*TRG2"
    };
    device_t d = {0};
    gpib_4882_ops_t ops = { &d, reset, trigger, test, true };
    gpib_4882_t m;
    for (unsigned group = 0; group < 2; ++group) {
        size_t count = group ? sizeof(bad)/sizeof(*bad) : sizeof(optional)/sizeof(*optional);
        for (size_t i = 0; i < count; ++i) {
            const char *s = group ? bad[i] : optional[i];
            init(&m, &ops);
            CHECK(!gpib_4882_feed(&m, s, strlen(s)));
            REQUIRE(gpib_4882_feed_end(&m));
            CHECK(m.esr == 32 && !m.pcb_valid && !m.pre);
            silent(&m);
        }
    }
    CHECK(!d.tests && !d.triggers && !d.resets);
    init(&m, NULL);
    SEND(&m, "*PRE 1\n");
    CHECK(m.esr == 32 && !m.pre);
    SEND(&m, "*CLS;*PRE?\n");
    CHECK(m.esr == 32);
    SEND(&m, "*CLS;*IST?\n");
    CHECK(m.esr == 32);
    SEND(&m, "*CLS;*TRG\n");
    CHECK(m.esr == 32);
    silent(&m);
}

static void identity(void) {
    gpib_4882_t m;
    const char *invalid[] = {NULL, "", "A", "A,B,0", "A,B,0,V,0", ",B,0,V", "A,,0,V",
        "A,B,,V","A,B,0,", "A,B,0, ", "A;B,M,0,V", "A,\x7f,0,V", "A,B,\x80,V"};
    for (size_t i = 0; i < sizeof(invalid)/sizeof(*invalid); ++i) {
        gpib_4882_init(&m, invalid[i]);
        SEND(&m, "*CLS;*IDN?\n");
        CHECK(m.esr == 8);
        silent(&m);
        SEND(&m, "*CLS;*TST?\n");
        answer(&m, "1\n");
    }
    char id[74];
    memset(id, 'A', sizeof(id));
    memcpy(id + 66, ",B,0,0", 6);
    id[72] = 0;
    gpib_4882_init(&m, id);
    SEND(&m, "*idn?\n");
    CHECK(m.resp_len == 72 && !memcmp(m.resp, id, 72));
    id[72] = '1';
    id[73] = 0;
    gpib_4882_init(&m, id);
    SEND(&m, "*CLS;*IDN?\n");
    CHECK(m.esr == 8);
    silent(&m);
    init(&m, NULL);
    SEND(&m, "*TsT?;*iDn?;*eSe 1\n");
    CHECK(!m.esr && m.ese == 1);
    answer(&m, "0;" ID "\n");
}

static void status(void) {
    gpib_4882_t m;
    for (unsigned v = 0; v <= 255; ++v) {
        char s[48], expected[16];
        int n = snprintf(s, sizeof(s), "*ESE %u;*SRE %u;*ESE?;*SRE?\n", v, v);
        REQUIRE(n > 0 && (size_t)n < sizeof(s));
        init(&m, NULL);
        REQUIRE(gpib_4882_feed(&m, s, (size_t)n));
        snprintf(expected, sizeof(expected), "%u;%u\n", v, v & 191u);
        CHECK(!m.esr && m.ese == v && m.sre == (v & 191u));
        answer(&m, expected);
    }
    gpib_4882_init(&m, ID);
    SEND(&m, "*ESE 128;*SRE 32;*STB?;*ESR?;*STB?\n");
    answer(&m, "96;128;16\n");
    CHECK(!m.esr && !m.rsv);
    SEND(&m, "*SRE 255.5;*ESE -0.5;*ESR?\n");
    answer(&m, "16\n");
    CHECK(m.sre == 32 && m.ese == 128);
    SEND(&m, "*PCB 0,0\n");
    CHECK(m.pcb_valid && !m.pcb.primary && m.pcb.secondary_present && !m.pcb.secondary);
    SEND(&m, "*PCB 30.49\n");
    CHECK(m.pcb_valid && m.pcb.primary == 30 && !m.pcb.secondary_present);
    SEND(&m, "*PCB 256\n");
    CHECK(!m.pcb_valid && m.esr == 16);
    m.controller_capable = false;
    SEND(&m, "*CLS;*PCB 3\n");
    CHECK(!m.pcb_valid && m.esr == 32);
}

static void parallel(void) {
    gpib_4882_t m;
    const gpib_4882_ops_t ops = { .pp_capable = true };
    init(&m, &ops);
    CHECK(!m.pre && !gpib_4882_ist(&m));
    SEND(&m, "*pRe 6.55354E4;*pre?\n");
    answer(&m, "65535\n");
    SEND(&m, "*PRE 65535.5;*PRE?;*ESR?\n");
    answer(&m, "65535;16\n");
    SEND(&m, "*PRE -0.5;*ESR?\n");
    answer(&m, "16\n");
    CHECK(m.pre == 65535);
    SEND(&m, "*PRE 16;*IST?;*IST?\n"); /* second query sees MAV */
    CHECK(gpib_4882_ist(&m));
    answer(&m, "0;1\n");
    CHECK(!gpib_4882_ist(&m));
    SEND(&m, "*ESE 1;*PRE 64;*OPC;*IST?;*SRE 32;*IST?\n");
    answer(&m, "0;1\n");
    CHECK(gpib_4882_ist(&m) && m.stb == 32 && m.rsv);
    SEND(&m, "*SRE 0;*PRE 32;*IST?;*CLS;*IST?\n");
    answer(&m, "1;0\n");
    for (unsigned bit = 0; bit < 8; ++bit) {
        char s[24];
        int n = snprintf(s, sizeof(s), "*PRE %u\n", 256u << bit);
        REQUIRE(gpib_4882_feed(&m, s, (size_t)n));
        gpib_4882_stb_dirty(&m);
        gpib_4882_set_conditions(&m, (uint8_t)(1u << bit));
        CHECK(gpib_4882_stb_dirty(&m) && gpib_4882_ist(&m));
        gpib_4882_set_conditions(&m, (uint8_t)~(1u << bit));
        CHECK(!gpib_4882_ist(&m));
    }
    gpib_4882_device_clear(&m);
    SEND(&m, "*RST;*CLS;*PRE?\n");
    answer(&m, "32768\n");
    SEND(&m, "*PRE 0;*PRE?\n");
    answer(&m, "0\n");
}

static void operations(void) {
    gpib_4882_t m;
    device_t d = { .mode = GPIB_4882_TRIGGER_PENDING };
    gpib_4882_ops_t ops = { &d, reset, trigger, test, true };
    init(&m, &ops);
    SEND(&m, "*ESE 1;*SRE 32;*TRG;*OPC\n");
    CHECK(d.triggers == 1 && m.pending && !m.esr && !m.rsv);
    SEND(&m, "*ESE?;*OPC?;*ESR?\n");
    silent(&m);
    CHECK(!gpib_4882_talk_request(&m) && !m.esr);
    CHECK(!gpib_4882_feed_end(&m));
    gpib_4882_response_consumed(&m);
    gpib_4882_set_pending(&m, true);
    silent(&m);
    gpib_4882_set_pending(&m, false);
    answer(&m, "1;1;1\n");
    CHECK(!m.esr && !m.rsv && d.triggers == 1);
    gpib_4882_set_pending(&m, false);
    CHECK(!m.esr);
    silent(&m);

    REQUIRE(gpib_4882_get(&m));
    CHECK(d.triggers == 2 && m.pending);
    SEND(&m, "*OPC\n");
    gpib_4882_set_pending(&m, false);
    CHECK(m.esr == 1 && m.stb == 32 && m.rsv);
    gpib_4882_set_pending(&m, true);
    SEND(&m, "*OPC;*CLS\n");
    CHECK(m.pending);
    gpib_4882_set_pending(&m, false);
    CHECK(!m.esr && !m.rsv);
    SEND(&m, "*PRE 32;*OPC;*ESE?;*TRG;*OPC;*RST;*STB?\n");
    CHECK(d.resets == 1 && !m.pending && !m.opc_armed && m.esr == 1);
    CHECK(m.ese == 1 && m.sre == 32 && m.pre == 32);
    answer(&m, "1;112\n");

    SEND(&m, "*CLS;*SRE 16;*TRG;*OPC?\n");
    CHECK(!m.rsv && !m.esr);
    gpib_4882_set_pending(&m, false);
    CHECK(m.rsv && !m.esr);
    answer(&m, "1\n");
    CHECK(!m.rsv);
    SEND(&m, "*TRG;*OPC?\n");
    SEND(&m, "*ESR?\n");
    answer(&m, "4\n");
    gpib_4882_set_pending(&m, false);
    silent(&m);
    SEND(&m, "*TRG;*OPC;*OPC?\n");
    gpib_4882_device_clear(&m);
    gpib_4882_set_pending(&m, false);
    CHECK(!m.esr);
    silent(&m);

    d.mode = GPIB_4882_TRIGGER_REJECT;
    SEND(&m, "*trg;*ESR?\n");
    answer(&m, "16\n");
    CHECK(!gpib_4882_get(&m) && m.esr == 16);
    d.mode = GPIB_4882_TRIGGER_DONE;
    SEND(&m, "*CLS;*TRG;*OPC?\n");
    answer(&m, "1\n");
}

static void wait_sequence(void) {
    gpib_4882_t m;
    device_t d = { .mode = GPIB_4882_TRIGGER_PENDING };
    gpib_4882_ops_t ops = { &d, reset, trigger, test, false };
    init(&m, &ops);
    const char text[] = "*TRG;*WAI;*ESE 7;*TRG;*WAI;*ESE 9\n*SRE 16\n";
    size_t n = gpib_4882_accept(&m, text, sizeof(text)-1);
    REQUIRE(n == sizeof(text)-1-8 && gpib_4882_holdoff(&m));
    CHECK(!m.ese && !m.sre && d.triggers == 1);
    CHECK(!gpib_4882_get(&m) && !m.esr);
    CHECK(!gpib_4882_accept(&m, text+n, 8));
    gpib_4882_set_pending(&m, false);
    CHECK(m.ese == 7 && d.triggers == 2 && gpib_4882_holdoff(&m));
    gpib_4882_set_pending(&m, false);
    CHECK(m.ese == 9 && !gpib_4882_holdoff(&m));
    CHECK(gpib_4882_accept(&m, text+n, 8) == 8 && m.sre == 16);
    SEND(&m, "*TRG;*WAI;*RST\n");
    gpib_4882_device_clear(&m);
    CHECK(!gpib_4882_holdoff(&m) && m.pending);
    gpib_4882_set_pending(&m, false);
    CHECK(!d.resets && !m.esr);
    SEND(&m, "*TRG;*WAI\n");
    CHECK(gpib_4882_holdoff(&m));
    gpib_4882_set_pending(&m, false);
    SEND(&m, "*OPC?\n");
    answer(&m, "1\n");
}

static void selftest(void) {
    gpib_4882_t m;
    device_t d = { .result = -32767 };
    gpib_4882_ops_t ops = { .user = &d, .self_test = test };
    init(&m, &ops);
    SEND(&m, "*ESE 42;*TST?;*ESE?\n");
    answer(&m, "-32767;42\n");
    d.result = 32767;
    SEND(&m, "*TST?\n");
    answer(&m, "32767\n");
    d.result = 32768;
    SEND(&m, "*TST?;*ESR?\n");
    answer(&m, "-1;8\n");
    d.defer = true;
    SEND(&m, "*ESE?;*TST?;*OPC;*ESR?\n");
    silent(&m);
    CHECK(!m.esr && !gpib_4882_talk_request(&m) && !m.esr);
    CHECK(!gpib_4882_test_done(&m, d.token+1, 0));
    CHECK(gpib_4882_test_done(&m, d.token, -7));
    CHECK(!gpib_4882_test_done(&m, d.token, 0));
    answer(&m, "42;-7;1\n");
    CHECK(d.tests == 4 && m.ese == 42);
    SEND(&m, "*TST?\n");
    uint32_t old = d.token;
    gpib_4882_device_clear(&m);
    SEND(&m, "*TST?\n");
    CHECK(!gpib_4882_test_done(&m, old, 0));
    CHECK(gpib_4882_test_done(&m, d.token, -32768));
    answer(&m, "-1\n");
    CHECK(m.esr == 8);
    SEND(&m, "*CLS;*TST?\n");
    SEND(&m, "*ESR?\n");
    CHECK(!gpib_4882_test_done(&m, d.token, 0));
    answer(&m, "4\n");
}

void suite_common(void) {
    headers();
    identity();
    status();
    parallel();
    operations();
    wait_sequence();
    selftest();
}
