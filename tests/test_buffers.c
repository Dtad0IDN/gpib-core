#include "gpib/gpib_4882.h"
#include "test_util.h"
#include <string.h>

#ifdef GPIB_CFG_4882_4K
enum { CAP = 4096, LIMIT = 4096, WIDTH = 2 };
#else
enum { CAP = GPIB_CFG_MESSAGE_BYTES, LIMIT = GPIB_CFG_MESSAGE_BYTES, WIDTH = 2 };
#endif

static gpib_4882_t m;
static char text[LIMIT + 2];

static void input_limits(void) {
    CHECK(sizeof(m.line_buf) == CAP && sizeof(m.resp) == CAP);
    CHECK(sizeof(m.line_len) == WIDTH && sizeof(m.resume_at) == WIDTH);
    CHECK(sizeof(m.resp_sent) == WIDTH && sizeof(m.resp_len) == WIDTH);
    gpib_4882_init(&m, "A,B,0,V");
    for (unsigned end = 0; end < 2; ++end) {
        for (size_t size = LIMIT-1; size <= LIMIT+1; ++size) {
            REQUIRE(gpib_4882_feed(&m, "*CLS;*ESE 0\n", 12));
            memset(text, ' ', size);
            memcpy(text, "*ESE 9", 6);
            text[size] = '\n';
            CHECK(gpib_4882_accept(&m, text, size) == size);
            CHECK(m.line_len == (size > LIMIT ? LIMIT : size));
            bool ok = end ? gpib_4882_feed_end(&m) : gpib_4882_feed(&m, text+size, 1);
            CHECK(ok == (size <= LIMIT));
            CHECK(m.ese == (ok ? 9 : 0) && m.esr == (ok ? 0 : 32));
            CHECK(!m.line_len && !m.line_suppressed);
        }
    }
    REQUIRE(gpib_4882_feed(&m, "*CLS\n", 5));
    /* Suspend at the last separator and at the very last byte. */
    memset(text, ' ', LIMIT);
    memcpy(text + LIMIT - 10, "*WAI;*OPC?", 10);
    gpib_4882_set_pending(&m, true);
    CHECK(gpib_4882_accept(&m, text, LIMIT) == LIMIT);
    REQUIRE(gpib_4882_feed_end(&m));
    CHECK(m.resume_at == LIMIT - 5 && gpib_4882_holdoff(&m));
    gpib_4882_set_pending(&m, false);
    CHECK(m.resp_len == 1 && m.resp[0] == '1' && !m.esr);
    gpib_4882_response_consumed(&m);
    gpib_4882_set_pending(&m, true);
    memset(text, ' ', LIMIT - 5);
    REQUIRE(gpib_4882_accept(&m, text, LIMIT) == LIMIT && gpib_4882_feed_end(&m));
    CHECK(m.resume_at == LIMIT + 1);
    gpib_4882_set_pending(&m, false);
    CHECK(!m.esr && m.resp_len == 1 && !m.waiting);
}

static bool value(void *user, uint32_t token, int32_t *result) {
    (void)user;
    (void)token;
    *result = -32767;
    return true;
}

/* Each *TST? adds six digits/sign and a separator. Fill to the exact
 * wire limit with a final IDN and then exceed it by a single byte. */
static void output_limits(void) {
    const gpib_4882_ops_t ops = { .self_test = value };
    const size_t count = (CAP - 8u) / 7u;
    char id[16] = "A,B,0,V";
    size_t tail = CAP - 1u - count * 7u;
    for (size_t i = 0; i < count; ++i) memcpy(text + 6*i, "*TST?;", 6);
    memcpy(text + 6*count, "*IDN?\n", 6);
    for (unsigned extra = 0; extra <= 1; ++extra) {
        memset(id+6, 'V', tail+extra-6);
        id[tail+extra] = 0;
        gpib_4882_init_ex(&m, id, &ops);
        REQUIRE(gpib_4882_feed(&m, "*CLS\n", 5));
        REQUIRE(gpib_4882_feed(&m, text, 6*count+6));
        size_t n;
        const char *p = gpib_4882_wire(&m, &n);
        if (extra) {
            CHECK(!p && !n && m.resp_overflow && m.esr == 4 && !m.stb);
#if GPIB_CFG_DIAG_LEVEL > 0
            gpib_4882_report_t diag;
            REQUIRE(gpib_4882_diag(&m, &diag) == GPIB_OK);
            CHECK(diag.counts.output_overruns == 1 && diag.last_error.code == -400);
            CHECK(!diag.available && !diag.remaining && diag.overflow);
#endif
            REQUIRE(gpib_4882_feed(&m, "*ESR?\n", 6));
            CHECK(m.resp_len == 1 && m.resp[0] == '4' && !m.esr);
            continue;
        }
        REQUIRE(p && n == CAP && m.resp_len == CAP-1 && !m.esr);
        for (size_t i = 0; i < count; ++i) CHECK(!memcmp(p + 7*i, "-32767;", 7));
        CHECK(!memcmp(p + 7*count, id, tail) && p[n-1] == '\n');
        CHECK(!gpib_4882_confirm(&m, CAP+1));
        for (size_t i = 0; i < CAP; ++i) {
            REQUIRE(gpib_4882_wire(&m, &n) == p+i && n == CAP-i);
            CHECK(m.resp_sent == i && m.stb == 16);
            REQUIRE(gpib_4882_confirm(&m, 1));
        }
        CHECK(!m.stb && !gpib_4882_wire(&m, &n) && !n && !m.resp_sent);
    }
}

void suite_buffers(void) {
    input_limits();
    output_limits();
}
