#include "gpib/gpib_proto.h"
#include "test_util.h"

/* IEEE 488.1-1987, Figures 3/4. Enumerate snapshots, including conflicting
 * inputs for the project's tie-breaking policy. Not every snapshot is a
 * reachable bus history. Ordered rows: first match, otherwise hold.
 * IDs correspond to docs/IEEE488_SH_AH_RU.md. */

typedef struct {
    unsigned from, to;
    bool enabled;
} arc_t;

#define COUNT(a) (sizeof(a) / sizeof((a)[0]))

static unsigned next_state(const arc_t *rows, size_t count, unsigned state,
                           unsigned *hits) {
    for (size_t j = 0; j < count; ++j) {
        if (rows[j].from == state && rows[j].enabled) {
            hits[j]++;
            return rows[j].to;
        }
    }
    return state;
}

static void sh_cross_check(void) {
    /* Table 3. This implementation releases DAV in SWNS. */
    static const struct { bool dav, change; } levels[] = {
        [GPIB_SH_SIDS] = { false, true },
        [GPIB_SH_SGNS] = { false, true },
        [GPIB_SH_SDYS] = { false, false },
        [GPIB_SH_STRS] = { true, false },
        [GPIB_SH_SWNS] = { false, true },
        [GPIB_SH_SIWS] = { false, true }
    };
    unsigned hits[11] = {0};
    for (unsigned m = 0; m < 1024u; ++m) {
        gpib_sh_in_t i = {
            .atn = (m & 1u) != 0, .tacs = (m & 2u) != 0,
            .spas = (m & 4u) != 0, .cacs = (m & 8u) != 0,
            .ctrs = (m & 16u) != 0, .nba = (m & 32u) != 0,
            .rfd = (m & 64u) != 0, .dac = (m & 128u) != 0,
            .t1_us = 2, .now_us = (m & 256u) ? 102 : 101
        };
        bool strict = (m & 512u) != 0;
        bool active = i.tacs || i.spas || i.cacs;
        bool lost = i.atn ? !(i.cacs || i.ctrs) : !(i.tacs || i.spas);
        bool ready = i.rfd && (m & 256u) && !(strict && i.dac);
        const arc_t rows[] = {
            {GPIB_SH_SIDS, GPIB_SH_SGNS, active},          /* S1 */
            {GPIB_SH_SGNS, GPIB_SH_SIDS, lost},            /* S2 */
            {GPIB_SH_SGNS, GPIB_SH_SDYS, i.nba},           /* S3 */
            {GPIB_SH_SDYS, GPIB_SH_SIDS, lost},            /* S4 */
            {GPIB_SH_SDYS, GPIB_SH_STRS, ready},           /* S5 */
            {GPIB_SH_STRS, GPIB_SH_SIWS, lost},            /* S6 */
            {GPIB_SH_STRS, GPIB_SH_SWNS, i.dac},           /* S7 */
            {GPIB_SH_SWNS, GPIB_SH_SIWS, lost},            /* S8 */
            {GPIB_SH_SWNS, GPIB_SH_SGNS, !i.nba},          /* S9 */
            {GPIB_SH_SIWS, GPIB_SH_SWNS, active},          /* S10 */
            {GPIB_SH_SIWS, GPIB_SH_SIDS, !i.nba}           /* S11 */
        };
        _Static_assert(COUNT(rows) == COUNT(hits), "SH rows");
        for (unsigned st = 0; st < COUNT(levels); ++st) {
            gpib_sh_t sh;
            gpib_sh_out_t out = {0};
            gpib_sh_init(&sh);
            sh.state = (gpib_sh_state_t)st;
            sh.require_dac_low = strict;
            sh.t1_start_us = 100;
            sh.t1_deadline_us = 2;
            unsigned want = next_state(rows, COUNT(rows), st, hits);
            unsigned before = g_failures;
            gpib_sh_step(&sh, &i, &out);
            CHECK(sh.state == want);
            CHECK(out.dav_requested == levels[want].dav);
            CHECK(out.may_change_byte == levels[want].change);
            CHECK(out.byte_accepted == (st == GPIB_SH_STRS && want == GPIB_SH_SWNS));
            CHECK(out.role_lost == (lost && st != GPIB_SH_SIDS && st != GPIB_SH_SIWS));
            CHECK(sh.in_flight == (st == GPIB_SH_STRS && want == GPIB_SH_SIWS));
            if (before != g_failures) {
                fprintf(stderr, "SH state=%u mask=0x%03x want=%u got=%d\n",
                        st, m, want, (int)sh.state);
            }
        }
    }
    for (size_t j = 0; j < COUNT(hits); ++j) {
        CHECK(hits[j] > 0);
    }
}

static void ah_cross_check(void) {
    /* Table 6. True means released for both negative-logic lines. */
    static const struct { bool rfd, dac; } levels[] = {
        [GPIB_AH_AIDS] = { true, true },
        [GPIB_AH_ANRS] = { false, false },
        [GPIB_AH_ACRS] = { true, false },
        [GPIB_AH_ACDS] = { false, false },
        [GPIB_AH_AWNS] = { false, true }
    };
    unsigned hits[10] = {0};
    for (unsigned m = 0; m < 128u; ++m) {
        gpib_ah_in_t i = {
            .atn = (m & 1u) != 0, .lads = (m & 2u) != 0,
            .lacs = (m & 4u) != 0, .tcs = (m & 8u) != 0,
            .rdy = (m & 16u) != 0, .dav = (m & 32u) != 0,
            .t3_us = 3, .now_us = (m & 64u) ? 103 : 102
        };
        bool selected = i.atn || i.lads || i.lacs;
        bool ready = !i.tcs && (i.rdy || (i.atn && !i.dav));
        bool accepted = i.atn ? (m & 64u) != 0 : !i.rdy;
        const arc_t rows[] = {
            {GPIB_AH_AIDS, GPIB_AH_ANRS, selected},        /* A1 */
            {GPIB_AH_ANRS, GPIB_AH_AIDS, !selected},       /* A2 */
            {GPIB_AH_ANRS, GPIB_AH_ACRS, ready},           /* A3 */
            {GPIB_AH_ACRS, GPIB_AH_AIDS, !selected},       /* A4 */
            {GPIB_AH_ACRS, GPIB_AH_ACDS, i.dav},           /* A5 */
            {GPIB_AH_ACRS, GPIB_AH_ANRS, !i.atn && !i.rdy},/* A6 */
            {GPIB_AH_ACDS, GPIB_AH_AIDS, !selected},       /* A7 */
            {GPIB_AH_ACDS, GPIB_AH_AWNS, accepted},        /* A8 */
            {GPIB_AH_AWNS, GPIB_AH_AIDS, !selected},       /* A9 */
            {GPIB_AH_AWNS, GPIB_AH_ANRS, !i.dav}           /* A10 */
        };
        _Static_assert(COUNT(rows) == COUNT(hits), "AH rows");
        for (unsigned st = 0; st < COUNT(levels); ++st) {
            gpib_ah_t ah;
            gpib_ah_out_t out = {0};
            gpib_ah_init(&ah);
            ah.state = (gpib_ah_state_t)st;
            ah.t3_start_us = 100;
            ah.t3_deadline_us = 3;
            unsigned want = next_state(rows, COUNT(rows), st, hits);
            unsigned before = g_failures;
            gpib_ah_step(&ah, &i, &out);
            CHECK(ah.state == want);
            CHECK(out.rfd_true == levels[want].rfd);
            CHECK(out.dac_true == levels[want].dac);
            CHECK(out.byte_valid == (st == GPIB_AH_ACRS && want == GPIB_AH_ACDS));
            CHECK(out.accepted_event == (st == GPIB_AH_ACDS && want == GPIB_AH_AWNS));
            if (before != g_failures) {
                fprintf(stderr, "AH state=%u mask=0x%02x want=%u got=%d\n",
                        st, m, want, (int)ah.state);
            }
        }
    }
    for (size_t j = 0; j < COUNT(hits); ++j) {
        CHECK(hits[j] > 0);
    }
}

void suite_s2oracle(void) {
    gpib_sh_t sh;
    gpib_ah_t ah;
    gpib_sh_init(&sh);
    gpib_ah_init(&ah);
    CHECK(sh.state == GPIB_SH_SIDS);
    CHECK(ah.state == GPIB_AH_AIDS);
    sh_cross_check();
    ah_cross_check();
}
