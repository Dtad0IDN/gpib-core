#include "gpib/gpib_4882.h"
#include "gpib/gpib_cfg.h"
#include "test_util.h"
#include <string.h>

void status_bus(void); /* single-round wire fixture in test_async.c */

#define SEND(m, s) REQUIRE(gpib_4882_feed((m), (s), sizeof(s)-1))

static void reply(gpib_4882_t *m, const char *expected) {
    size_t n;
    const char *p = gpib_4882_wire(m, &n);
    REQUIRE(p && n == strlen(expected) && !memcmp(p, expected, n));
    CHECK(m->stb & 16);
    REQUIRE(gpib_4882_confirm(m, n));
}

static void events(void) {
    gpib_4882_t m;
    gpib_4882_init(&m, "AC,M,0,V");
    CHECK(m.esr == 128 && !m.ese && !m.sre && !m.pre && !m.reqt);
    gpib_4882_user_request(&m);
    gpib_4882_user_request(&m);
    CHECK(m.esr == 192 && !m.stb);
    SEND(&m, "*bad\n");
    CHECK(m.esr == 224);
    SEND(&m, "*SRE 256\n");
    CHECK(m.esr == 240);
    gpib_4882_device_error(&m);
    CHECK(m.esr == 248);
    CHECK(!gpib_4882_talk_request(&m) && m.esr == 252);
    gpib_4882_raise_rqc(&m);
    unsigned expected = GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER ? 255u : 253u;
    CHECK(m.esr == expected-1);
    SEND(&m, "*OPC;*ESE 255;*SRE 255\n");
    CHECK(m.esr == expected && m.sre == 191 && m.ese == 255);
    CHECK(m.stb == 32 && gpib_4882_mss(&m) && gpib_4882_rsv(&m) && m.reqt);
    gpib_4882_device_clear(&m);
    SEND(&m, "*RST\n");
    CHECK(m.esr == expected && m.ese == 255 && m.sre == 191 && m.mss);
    SEND(&m, "*ESR?;*ESR?\n");
    CHECK(!m.esr && m.stb == 16 && m.mss);
    reply(&m, expected == 255 ? "255;0\n" : "253;0\n");
    CHECK(!m.stb && !m.mss && !m.reqt);
    SEND(&m, "*OPC;*ESE?;*CLS;*STB?\n");
    reply(&m, "255;80\n");
    CHECK(!m.esr && m.ese == 255 && m.sre == 191);
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    SEND(&m, "*PCB 31,X\n");
    CHECK(m.esr == 32 && !m.pcb_valid); /* only syntax error */
    SEND(&m, "*CLS;*PCB 0,31\n");
    CHECK(m.esr == 16 && !m.pcb_valid);
#endif
}

static void registers(void) {
    gpib_4882_t m;
    gpib_4882_source_t s[] = {
        { .summary = 1, .reg = { .rising = 5, .falling = 6, .programmable = true } },
        { .summary = 128, .reg = { .rising = 0x8000 } }
    };
    const gpib_4882_ops_t ops = { .pp_capable = true };
    gpib_4882_init_ex(&m, "AC,M,0,V", &ops);
    REQUIRE(gpib_4882_bind_sources(&m, s, 2));
    CHECK(s[0].reg.enable == 0 && s[1].reg.enable == 0x8000);
    CHECK(!gpib_4882_enable(&m, 128, 0));
    CHECK(!gpib_4882_enqueue(&m, 128, 0));
    CHECK(!gpib_4882_condition(&m, 0x10, 0));
    CHECK(!gpib_4882_source_query(&m, 1, GPIB_4882_FIFO));
    SEND(&m, "*SRE 129;*PRE 128\n");
    REQUIRE(gpib_4882_condition(&m, 1, 0xffff));
    CHECK(!m.stb && s[0].reg.condition == 7 && s[0].reg.events == 5);
    REQUIRE(gpib_4882_condition(&m, 1, 1));
    CHECK(s[0].reg.events == 7);
    REQUIRE(gpib_4882_enable(&m, 1, 0xffff));
    CHECK(m.stb == 1 && m.mss && !gpib_4882_ist(&m));
    REQUIRE(gpib_4882_condition(&m, 128, 0xffff));
    CHECK(m.stb == 129 && gpib_4882_ist(&m));
    REQUIRE(gpib_4882_source_query(&m, 1, GPIB_4882_ENABLE));
    CHECK(!gpib_4882_source_query(&m, 1, GPIB_4882_EVENTS));
    reply(&m, "7\n");
    REQUIRE(gpib_4882_source_query(&m, 1, GPIB_4882_CONDITION));
    reply(&m, "1\n");
    SEND(&m, "*STB?;*IST?;*ESR?\n");
    reply(&m, "193;1;128\n");
    CHECK(s[0].reg.events == 7 && s[1].reg.events == 32768);
    REQUIRE(gpib_4882_source_query(&m, 1, GPIB_4882_EVENTS));
    CHECK(m.stb == 144 && m.mss && !s[0].reg.events);
    reply(&m, "7\n");
    REQUIRE(gpib_4882_condition(&m, 1, 1));
    REQUIRE(gpib_4882_condition(&m, 1, 0));
    CHECK(!s[0].reg.events); /* rising only */
    REQUIRE(gpib_4882_condition(&m, 1, 4));
    REQUIRE(gpib_4882_source_query(&m, 1, GPIB_4882_EVENTS));
    REQUIRE(gpib_4882_condition(&m, 1, 0)); /* second edge before ACK */
    reply(&m, "4\n");
    CHECK(s[0].reg.events == 4 && m.stb == 129);
    SEND(&m, "*OPC;*RST\n");
    gpib_4882_device_clear(&m);
    CHECK(m.stb == 129 && m.esr == 1);
    REQUIRE(gpib_4882_source_query(&m, 128, GPIB_4882_EVENTS));
    reply(&m, "32768\n");
    CHECK(m.stb == 1 && m.esr == 1);
    /* PRE bit 6 must follow MSS, not a stored bit in the raw STB. */
    SEND(&m, "*PRE 64;*IST?;*SRE 128;*IST?;*PRE 128;*SRE 129\n");
    reply(&m, "1;0\n");
    SEND(&m, "*CLS\n");
    CHECK(!s[0].reg.events && s[0].reg.enable == 7 && s[1].reg.condition == 32768);
    CHECK(!m.stb && !m.mss && !m.esr && m.pre == 128 && m.sre == 129);
}

static void queues(void) {
    uint16_t a[2], b[1];
    gpib_4882_source_t s[] = {
        { .summary = 2, .queue = true, .fifo = { .items = a, .capacity = 2 } },
        { .summary = 8, .queue = true, .fifo = { .items = b, .capacity = 1 } }
    };
    gpib_4882_t m;
    gpib_4882_init(&m, "AC,M,0,V");
    REQUIRE(gpib_4882_bind_sources(&m, s, 2));
    SEND(&m, "*SRE 10\n");
    CHECK(!gpib_4882_source_query(&m, 2, GPIB_4882_FIFO));
    CHECK(!gpib_4882_enable(&m, 2, 1) && !gpib_4882_condition(&m, 2, 1));
    CHECK(gpib_4882_enqueue(&m, 2, 65535) && gpib_4882_enqueue(&m, 2, 0));
    CHECK(!gpib_4882_enqueue(&m, 2, 33) && m.stb == 2 && m.mss);
    CHECK(gpib_4882_enqueue(&m, 8, 77));
    CHECK(!gpib_4882_source_query(&m, 2, GPIB_4882_CONDITION));
    REQUIRE(gpib_4882_source_query(&m, 2, GPIB_4882_FIFO));
    CHECK(m.stb == 26 && !gpib_4882_source_query(&m, 8, GPIB_4882_FIFO));
    CHECK(gpib_4882_enqueue(&m, 2, 123));
    reply(&m, "65535\n");
    gpib_4882_device_clear(&m);
    REQUIRE(gpib_4882_source_query(&m, 2, GPIB_4882_FIFO));
    reply(&m, "0\n");
    CHECK(m.stb == 10);
    REQUIRE(gpib_4882_source_query(&m, 2, GPIB_4882_FIFO));
    reply(&m, "123\n");
    CHECK(m.stb == 8 && m.mss);
    REQUIRE(gpib_4882_source_query(&m, 8, GPIB_4882_FIFO));
    CHECK(m.stb == 16 && !m.mss);
    reply(&m, "77\n");
    CHECK(!m.stb && gpib_4882_enqueue(&m, 2, 42) && gpib_4882_enqueue(&m, 8, 35));
    SEND(&m, "*SRE?;*CLS\n");
    CHECK(!s[0].fifo.count && !s[1].fifo.count && m.stb == 16);
    reply(&m, "10\n");
}

static void validation(void) {
    gpib_4882_t m;
    gpib_4882_init(&m, "AC,M,0,V");
    gpib_4882_source_t s[2] = {
        { .summary = 1, .reg = { .rising = 1 } },
        { .summary = 1, .reg = { .rising = 1 } }
    };
    CHECK(!gpib_4882_bind_sources(&m, s, 0));
    CHECK(!gpib_4882_bind_sources(&m, s, 6));
    CHECK(!gpib_4882_bind_sources(&m, NULL, 1));
    const uint8_t bad[] = {0, 1, 3, 6, 0x10, 0x20, 0x40};
    for (size_t i = 0; i < sizeof(bad); ++i) {
        s[1].summary = bad[i];
        CHECK(!gpib_4882_bind_sources(&m, s, 2) && !m.sources);
    }
    s[1] = (gpib_4882_source_t){ .summary = 4 };
    CHECK(!gpib_4882_bind_sources(&m, s, 2));
    s[1].queue = true;
    CHECK(!gpib_4882_bind_sources(&m, s, 2));
    REQUIRE(gpib_4882_bind_sources(&m, s, 1));
    CHECK(!gpib_4882_bind_sources(&m, s, 1));
}

static void masks(void) {
    gpib_4882_t m;
    char cmd[40];
    /* Direct ESR seeding only in this truth table. Exercise each
     * expression through an actual common command. */
    for (unsigned enable = 0; enable < 256; ++enable) {
        int n = snprintf(cmd, sizeof(cmd), "*ESE %u\n", enable);
        for (unsigned events_byte = 0; events_byte < 256; ++events_byte) {
            gpib_4882_init(&m, "AC,M,0,V");
            m.esr = (uint8_t)events_byte;
            bool esb = (events_byte & enable) != 0;
            CHECK(gpib_4882_feed(&m, cmd, (size_t)n) && m.stb == (esb ? 32 : 0) &&
                  m.esr == events_byte && !m.mss);
        }
    }
    /* Every possible 7-bit STB x every SRE input (including bit 6). */
    gpib_4882_source_t s[5] = {0};
    for (unsigned i = 0; i < 5; ++i) {
        s[i].summary = (uint8_t)(i == 4 ? 128u : 1u << i);
        s[i].reg.rising = 1;
    }
    for (unsigned enable = 0; enable < 256; ++enable) {
        for (unsigned byte = 0; byte < 256; ++byte) {
            if (byte & 64) continue;
            gpib_4882_init(&m, "AC,M,0,V");
            bool ok = gpib_4882_bind_sources(&m, s, 5);
            for (unsigned i = 0; i < 5; ++i)
                if (byte & s[i].summary) ok &= gpib_4882_condition(&m, s[i].summary, 1);
            int n = snprintf(cmd, sizeof(cmd), "*ESE %u;*SRE %u%s\n",
                             byte & 32 ? 128u : 0u, enable, byte & 16 ? ";*OPC?" : "");
            bool mss = (byte & enable) != 0;
            CHECK(ok && gpib_4882_feed(&m, cmd, (size_t)n) && m.stb == byte &&
                  m.sre == (enable & 191) && m.mss == mss && m.reqt == mss);
        }
    }
}

void suite_status(void) {
    events();
    registers();
    queues();
    validation();
    masks();
    status_bus();
}
