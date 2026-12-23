#include "gpib/gpib_4882.h"
#include "gpib/gpib_4882_codec.h"
#include "test_util.h"
#include <string.h>

#define FEED(m, s) gpib_4882_feed((m), (s), sizeof(s)-1)
#define ID "AC,M,0,V"
#define ID71 "AC,0123456789012345678901234567890123456789012345678901234567890123,0,V"

static void fresh(gpib_4882_t *m) {
    gpib_4882_init(m, ID);
    REQUIRE(FEED(m, "*CLS\n"));
}

static void wire(gpib_4882_t *m, const char *expected) {
    size_t n;
    const char *p = gpib_4882_wire(m, &n);
    REQUIRE(p && n == strlen(expected));
    CHECK(!memcmp(p, expected, n));
    CHECK(m->stb & 16);
}

static void empty(gpib_4882_t *m) {
    size_t n;
    CHECK(!gpib_4882_wire(m, &n) && !n);
    CHECK(!gpib_4882_response(m, &n) && !n);
    CHECK(!(m->stb & 16));
}

static void exchange(void) {
    gpib_4882_t m;
    fresh(&m);
    empty(&m);
    CHECK(!m.esr);
    CHECK(!gpib_4882_talk_request(&m) && m.esr == 4);
    CHECK(FEED(&m, "*CLS;*ESE 4;*SRE 48\n*ES"));
    CHECK(!gpib_4882_talk_request(&m) && m.esr == 4);
    CHECK(m.stb == 32 && m.rsv && !m.line_len);
    CHECK(FEED(&m, "*ESR?\n"));
    wire(&m, "4\n");
    CHECK(gpib_4882_talk_request(&m));
    CHECK(!gpib_4882_confirm(&m, 3));
    CHECK(gpib_4882_confirm(&m, 0));
    wire(&m, "4\n");
    CHECK(gpib_4882_confirm(&m, 1));
    wire(&m, "\n");
    CHECK(m.rsv);
    CHECK(!gpib_4882_feed_end(&m));
    CHECK(gpib_4882_confirm(&m, 1));
    empty(&m);
    CHECK(!m.rsv && !m.esr && !gpib_4882_confirm(&m, 1));
    CHECK(!gpib_4882_talk_request(&m) && !m.esr); /* DONE */
    CHECK(FEED(&m, "*IDN?\n"));
    CHECK(gpib_4882_confirm(&m, 3));
    wire(&m, "M,0,V\n");
    CHECK(!FEED(&m, "")); /* neither a pause nor END alone destroys a reply */
    wire(&m, "M,0,V\n");
    CHECK(!FEED(&m, "*"));
    empty(&m);
    CHECK(m.esr == 4 && m.stb == 32 && m.rsv);
    CHECK(FEED(&m, "ESR?\n"));
    wire(&m, "4\n");
    gpib_4882_device_clear(&m);
    empty(&m);
    CHECK(!m.esr && m.sre == 48 && m.ese == 4 && !m.rsv);
    CHECK(!FEED(&m, "*BAD #299a"));
    gpib_4882_device_clear(&m);
    CHECK(!m.esr && FEED(&m, "*OPC\n"));
    CHECK(gpib_4882_get(&m) && m.esr == 1);
    CHECK(FEED(&m, "*SRE?\n"));
    CHECK(gpib_4882_get(&m) && m.esr == 5);
    empty(&m);
    CHECK(!FEED(&m, "*ES"));
    CHECK(!gpib_4882_get(&m) && m.esr == 37);
    CHECK(!gpib_4882_get(&m) && !FEED(&m, "E 7;*CLS\n"));
    CHECK(m.ese == 4 && m.esr == 37);
    gpib_4882_device_clear(&m);
    CHECK(m.esr == 37 && m.rsv);
    CHECK(FEED(&m, "*CLS;*IDN? 2\n"));
    empty(&m);
    CHECK(!gpib_4882_talk_request(&m) && m.esr == 32);
    CHECK(FEED(&m, "*ESR?\n"));
    wire(&m, "36\n");
}

static void compounds(void) {
    gpib_4882_t m;
    fresh(&m);
    CHECK(FEED(&m, "*ESE?;*CLS;*OPC?;*RST;*OPC;*ESR?;*ESR?;*IDN?;*ESE 9\n"));
    wire(&m, "0;1;1;0;" ID "\n");
    CHECK(m.ese == 9 && !m.esr);
    gpib_4882_response_consumed(&m);
    CHECK(FEED(&m, "*SRE 16;*STB?;*STB?;*IDN?;*ESR?;*ESE 4;*OPC?\n"));
    wire(&m, "0;80;" ID "\n");
    CHECK(m.esr == 4 && m.ese == 4 && !m.resp_overflow);
    gpib_4882_response_consumed(&m);
    CHECK(FEED(&m, "*CLS;*ESE?;*BAD;*ESE 1;*OPC?\n"));
    wire(&m, "4\n");
    CHECK(m.esr == 32 && m.ese == 4);
    gpib_4882_response_consumed(&m);
    CHECK(FEED(&m, "*OPC;*ESE 7;*ESE?\n")); /* sticky CME must not block */
    wire(&m, "7\n");
    CHECK(m.esr == 33);
    gpib_4882_response_consumed(&m);
    CHECK(FEED(&m, "*CLS;*ESE 256;*SRE 33;*ESR?\n"));
    wire(&m, "16\n");
    CHECK(m.ese == 7 && m.sre == 33 && !m.esr);

    gpib_4882_init(&m, ID71);
#define SIX "*ESE?;*ESE?;*ESE?;*ESE?;*ESE?;*ESE?;"
    CHECK(FEED(&m, "*CLS;*ESE 255;*SRE 16;" SIX "*IDN?\n"));
    wire(&m, "255;255;255;255;255;255;" ID71 "\n");
    CHECK(m.resp_len == 95 && !m.esr && m.rsv);
    gpib_4882_response_consumed(&m);
    gpib_4882_init(&m, ID71 "2"); /* valid 72-byte identity */
    CHECK(FEED(&m, "*CLS;*ESE 255;*SRE 16;" SIX "*IDN?;*OPC\n"));
    wire(&m, "255;255;255;255;255;255;" ID71 "2\n");
    CHECK(!m.resp_overflow && m.esr == 1 && m.rsv);
    gpib_4882_response_consumed(&m);
    CHECK(FEED(&m, "*ESR?\n"));
    wire(&m, "1\n");
    CHECK(!m.resp_overflow && !m.esr);
    gpib_4882_init(&m, "AC,M,\n,V");
    CHECK(FEED(&m, "*CLS;*IDN?\n"));
    empty(&m);
    CHECK(m.esr == 8);
}

static void syntax(void) {
    gpib_4882_t m;
    fresh(&m);
    static const char *bad[] = {
        "*OPC 1", "*WAI 0", "*RST 5", "*CLS 2", "*IDN? 5", "*ESE 1\r2",
        "*ES\rE 7", "*SRE 2,1", "*ESE +", "*ESE .", "*ESE 1..0", "*ESE e0",
        "*ESE 2e-", "*ESE 3E32001", "*ESE 0e-32001", "*ESE #HFF", "*ESE 2V",
        "*ESE 1 2", "*ESE 1e1.2", "*ESEEVIL 1", "*ESR?X", NULL
    };
    for (size_t i = 0; bad[i]; ++i) {
        fresh(&m);
        CHECK(!gpib_4882_feed(&m, bad[i], strlen(bad[i])));
        CHECK(FEED(&m, ";*SRE 7\n"));
        CHECK(m.esr == 32 && !m.ese && !m.sre);
        empty(&m);
    }
    for (unsigned i = 0; i <= 32; ++i) {
        if (i == 10) continue;
        char s[] = " *eSe 2 ; *ese? \n";
        for (size_t k = 0; k < sizeof(s)-1; ++k)
            s[k] = (char)((s[k] == ' ' ? i : (unsigned char)s[k]) | 128u);
        fresh(&m);
        CHECK(FEED(&m, s) && m.ese == 2 && !m.esr);
        wire(&m, "2\n");
    }
    static const struct { const char *s; unsigned mask, err; } cases[] = {
        {"+2.5",3,0},{"-0.499",0,0},{"-.5",17,16},{"255.4999",255,0},
        {"255.5",17,16},{"0.005e+2",1,0},{"0.004999999999e2",0,0},
        {"000001005 E -1",101,0},{"2.",2,0},{"999999999999999e-14",10,0},
        {"0e32000",0,0},{"1E+32000",17,16},{"-1e-32000",0,0},
        {"1.00000000000000000000000000000000000000000000000001",1,0}
    };
    for (size_t i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i) {
        fresh(&m);
        CHECK(!FEED(&m, "*ESE 17;*ESE "));
        CHECK(!gpib_4882_feed(&m, cases[i].s, strlen(cases[i].s)));
        CHECK(gpib_4882_feed_end(&m));
        CHECK(m.ese == cases[i].mask && m.esr == cases[i].err);
    }
    fresh(&m);
    m.controller_capable = true;
    CHECK(FEED(&m, "*PCB 29.5 \r,\t-0.4\n"));
    CHECK(m.pcb_valid && m.pcb.primary == 30 && m.pcb.secondary_present && !m.pcb.secondary);
    CHECK(FEED(&m, "*PCB 1,30.5\n") && !m.pcb_valid && m.esr == 16);
}

static void framing(void) {
    static const char *vectors[] = {
        "*BAD #18\n*ESE 7\n;*SRE 3\n", "*BAD #3008\n*ESE 7\n\n",
        "*BAD 'a''#0\n*ESE 7\n;*SRE 3;'\n", "*BAD \"x\"\";\n*ESE 7\n\"\n",
        "*BAD #0\n*ESE 7\n;*SRE 3\n", "*BAD #19\xff\n*ESE 7\n\n",
        "*BAD #18\n*ESE 7\n", "*BAD #0\n*ESE 7\nx", "*BAD #299\n*ESE 7\n",
        "*BAD 'x\n*ESE 7\n", "*BAD #9", "*BAD #12x", "*BAD #2x;*ESE 7\n"
    };
    gpib_4882_t m;
    for (size_t i = 0; i < sizeof(vectors)/sizeof(vectors[0]); ++i) {
        const char *s = vectors[i];
        size_t n = strlen(s);
        for (size_t cut = 0; cut <= n; ++cut) {
            fresh(&m);
            gpib_4882_feed(&m, s, cut);
            gpib_4882_feed(&m, s + cut, n - cut);
            gpib_4882_feed_end(&m);
            CHECK(m.esr == 32 && !m.ese && !m.sre);
            empty(&m);
            CHECK(FEED(&m, "*OPC\n") && m.esr == 33);
        }
    }
    fresh(&m);
    /* The second NL is still data. The real PMT is the third NL.
     * With only seven bytes left, the apparent command is still opaque. */
    CHECK(!FEED(&m, "*BAD #19x\n*ESE 7\n"));
    CHECK(!m.ese && !m.esr);
    CHECK(FEED(&m, "\n*OPC\n") && !m.ese && m.esr == 33);
    fresh(&m);
    CHECK(!FEED(&m, "*BAD #0x\n*ESE 7\n"));
    CHECK(!m.ese && !m.esr && gpib_4882_feed_end(&m));
    CHECK(!m.ese && m.esr == 32);
    fresh(&m);
    CHECK(!FEED(&m, "*BAD #0x") && !gpib_4882_feed_end(&m) && m.esr == 32);
    fresh(&m);
    char full[GPIB_4882_INPUT_LIMIT + 1u];
    memset(full, ' ', sizeof(full));
    CHECK(!gpib_4882_feed(&m, full, GPIB_4882_INPUT_LIMIT - 5u));
    CHECK(FEED(&m, "*ESE?\n"));
    wire(&m, "0\n");
    CHECK(!gpib_4882_feed(&m, full, sizeof(full)) && m.esr == 36);
    CHECK(!FEED(&m, "#18\n*ESE 7\n\n") && !m.ese);
    CHECK(FEED(&m, "*CLS;*OPC\n") && m.esr == 1);
}

static void tokens(void) {
    char text[68];
    const char *tokens[] = {"#B11111111", "#Q377", "#HFF"};
    unsigned bases[] = {2,8,16};
    uint64_t v = 0;
    for (size_t i = 0; i < 3; ++i) {
        size_t n = gpib_4882_format_radix(text, sizeof(text), bases[i], 255);
        CHECK(n == strlen(tokens[i]) && !memcmp(text, tokens[i], n));
        CHECK(gpib_4882_parse_radix(text, n, &v) && v == 255);
        n = gpib_4882_format_radix(text, sizeof(text), bases[i], UINT64_MAX);
        CHECK(gpib_4882_parse_radix(text, n, &v) && v == UINT64_MAX);
        text[n] = '0';
        CHECK(!gpib_4882_parse_radix(text, n + 1, &v));
        CHECK(!gpib_4882_format_radix(text, n - 1, bases[i], UINT64_MAX));
    }
    CHECK(gpib_4882_parse_radix("#hAf", 4, &v) && v == 175);
    CHECK(!gpib_4882_parse_radix("#q8", 3, &v));
    CHECK(!gpib_4882_parse_radix("#B2", 3, &v));
    CHECK(!gpib_4882_parse_radix("#H", 2, &v));
    CHECK(!gpib_4882_parse_radix("#hg", 3, &v));
    CHECK(!gpib_4882_format_radix(text, 3, 10, 0));
    CHECK(gpib_4882_format_radix(text, 3, 2, 0) == 3 && !memcmp(text, "#B0", 3));
    size_t n;
    CHECK(gpib_4882_unquote(text, 3, "'a''b'", 6, &n) && n == 3 && !memcmp(text, "a'b", n));
    CHECK(!gpib_4882_unquote(text, 3, "'a'b'", 5, &n));
    CHECK(!gpib_4882_unquote(text, 2, "'abc'", 5, &n));
    CHECK(!gpib_4882_quote(text, 5, "a\"b", 3));
    CHECK(!gpib_4882_quote(text, 6, "\xff", 1));
    CHECK(gpib_4882_quote(text, 8, "a\"\n;\0", 5) == 8);
    CHECK(!memcmp(text, "\"a\"\"\n;\0\"", 8));
    char out[5];
    CHECK(gpib_4882_unquote(out, 5, text, 8, &n) && n == 5 && !memcmp(out, "a\"\n;\0", n));
}

static void blocks(void) {
    uint8_t bytes[256], buf[262];
    for (size_t i = 0; i < 256; ++i) bytes[i] = (uint8_t)i;
    const uint8_t *p;
    size_t n;
    for (unsigned ind = 0; ind < 2; ++ind) {
        size_t total = gpib_4882_format_block(buf, sizeof(buf), bytes, 256, ind != 0);
        REQUIRE(total == (ind ? 259u : 262u));
        CHECK(!memcmp(buf, ind ? "#0" : "#3256", total - 257));
        CHECK(buf[total-1] == '\n');
        CHECK(gpib_4882_parse_block(buf, total, &p, &n) && n == 256 && !memcmp(p, bytes, n));
        CHECK(!gpib_4882_format_block(buf, total-1, bytes, 256, ind != 0));
        CHECK(gpib_4882_parse_block(buf, total-1, &p, &n) == !ind);
        CHECK(!gpib_4882_parse_block(buf, total-2, &p, &n));
        CHECK(!gpib_4882_format_block(buf, sizeof(buf), bytes, SIZE_MAX, ind != 0));
    }
    CHECK(gpib_4882_parse_block((const uint8_t *)"#11\n", 4, &p, &n) && n == 1 && *p == 10);
    CHECK(gpib_4882_parse_block((const uint8_t *)"#0\n", 3, &p, &n) && !n);
    CHECK(gpib_4882_parse_block((const uint8_t *)"#3001\xff", 6, &p, &n) && n == 1 && *p == 255);
    CHECK(!gpib_4882_parse_block((const uint8_t *)"#9999999999", 11, &p, &n));
    CHECK(!gpib_4882_parse_block((const uint8_t *)"#1X", 3, &p, &n));
    CHECK(!gpib_4882_parse_block((const uint8_t *)"#10xx", 5, &p, &n));
}

static void binary(void) {
    uint8_t b[8];
    int64_t s;
    uint64_t u;
    for (size_t w = 1; w <= 8; w *= 2) {
        uint64_t max = UINT64_MAX >> (8 * (8-w));
        int64_t top = (int64_t)(max >> 1);
        CHECK(gpib_4882_put_uint(b, w, max));
        CHECK(gpib_4882_get_uint(b, w, &u) && u == max);
        CHECK(gpib_4882_get_int(b, w, &s) && s == -1);
        CHECK(gpib_4882_put_int(b, w, top) && b[0] == 127);
        CHECK(gpib_4882_get_int(b, w, &s) && s == top);
        CHECK(gpib_4882_put_int(b, w, -top-1) && b[0] == 128);
        CHECK(gpib_4882_get_int(b, w, &s) && s == -top-1);
        if (w != 8) {
            CHECK(!gpib_4882_put_uint(b, w, max + 1));
            CHECK(!gpib_4882_put_int(b, w, top+1));
            CHECK(!gpib_4882_put_int(b, w, -top-2));
        }
    }
    CHECK(!gpib_4882_put_int(b, 3, 1));
    CHECK(!gpib_4882_get_int(b, 9, &s));
    CHECK(!gpib_4882_put_uint(b, 0, 0));
    CHECK(gpib_4882_put_int(b, 4, -2) && !memcmp(b, "\xff\xff\xff\xfe", 4));
    CHECK(gpib_4882_put_uint(b, 4, 0x1234) && !memcmp(b, "\0\0\x12\x34", 4));
    gpib_4882_put_f32(b, 112.0f); /* 9.3.4 */
    CHECK(!memcmp(b, "\x42\xe0\0\0", 4) && gpib_4882_get_f32(b) == 112.0f);
    gpib_4882_put_f64(b, -2.5);
    CHECK(!memcmp(b, "\xc0\x04\0\0\0\0\0\0", 8) && gpib_4882_get_f64(b) == -2.5);
    const uint64_t patterns[] = {0, 1, UINT64_C(0x8000000000000000),
        UINT64_C(0x7ff0000000000000), UINT64_C(0x7ff8000012345678)};
    for (size_t i = 0; i < sizeof(patterns)/sizeof(patterns[0]); ++i) {
        REQUIRE(gpib_4882_put_uint(b, 8, patterns[i]));
        gpib_4882_put_f64(b, gpib_4882_get_f64(b));
        CHECK(gpib_4882_get_uint(b, 8, &u) && u == patterns[i]);
    }
}

void suite_messages(void) {
    exchange();
    compounds();
    syntax();
    framing();
    tokens();
    blocks();
    binary();
}
