/* Directed histories complement the single-step table in test_s2oracle.c.
 * Negative-logic bus booleans mean asserted, e.g. nrfd == !RFD. */
#include "gpib/gpib.h"
#include "gpib/gpib_storage.h"
#include "oracle_peer.h"
#include "test_util.h"

/* H1/H2: enter the timed state normally. A frozen clock must not
 * advance it. The instant before expiry and expiry straddle uint64 wrap. */
static void timer_edges(uint64_t start) {
    gpib_sh_t sh;
    gpib_sh_out_t so;
    gpib_sh_in_t s = { .tacs = true, .rfd = true, .now_us = start, .t1_us = 2 };
    gpib_sh_init(&sh);
    gpib_sh_step(&sh, &s, &so);
    REQUIRE(sh.state == GPIB_SH_SGNS);
    s.nba = true;
    gpib_sh_step(&sh, &s, &so);
    REQUIRE(sh.state == GPIB_SH_SDYS);
    for (unsigned j = 0; j < 3; ++j) {
        s.now_us = start + j / 2u;
        gpib_sh_step(&sh, &s, &so);
        CHECK(sh.state == GPIB_SH_SDYS && !so.dav_requested && !so.may_change_byte);
    }
    s.now_us = start + 2u;
    gpib_sh_step(&sh, &s, &so);
    CHECK(sh.state == GPIB_SH_STRS && so.dav_requested && !so.may_change_byte);

    gpib_ah_t ah;
    gpib_ah_out_t ao;
    gpib_ah_in_t a = { .atn = true, .now_us = start, .t3_us = 2 };
    gpib_ah_init(&ah);
    gpib_ah_step(&ah, &a, &ao);
    gpib_ah_step(&ah, &a, &ao);
    REQUIRE(ah.state == GPIB_AH_ACRS);
    a.dav = true;
    gpib_ah_step(&ah, &a, &ao);
    REQUIRE(ao.byte_valid && !ao.accepted_event);
    for (unsigned j = 0; j < 3; ++j) {
        a.now_us = start + j / 2u;
        gpib_ah_step(&ah, &a, &ao);
        CHECK(ah.state == GPIB_AH_ACDS && !ao.byte_valid && !ao.accepted_event);
        CHECK(!ao.rfd_true && !ao.dac_true);
    }
    a.now_us = start + 2u;
    gpib_ah_step(&ah, &a, &ao);
    CHECK(ah.state == GPIB_AH_AWNS && ao.accepted_event);
    gpib_ah_step(&ah, &a, &ao);
    CHECK(!ao.byte_valid && !ao.accepted_event && !ao.rfd_true && ao.dac_true);
}

/* H3: rdy stays false throughout the command phase. Only the falling
 * logical ATN edge can take this addressed acceptor back to ANRS. */
static void command_to_data(void) {
    gpib_ah_t ah;
    gpib_ah_in_t in = { .atn = true, .lads = true, .t3_us = 1 };
    gpib_ah_out_t out;
    gpib_ah_init(&ah);
    gpib_ah_step(&ah, &in, &out);
    gpib_ah_step(&ah, &in, &out);
    REQUIRE(ah.state == GPIB_AH_ACRS);
    in.atn = false;
    gpib_ah_step(&ah, &in, &out);
    CHECK(ah.state == GPIB_AH_ANRS && !out.rfd_true && !out.dac_true);
    in.lads = false;
    in.lacs = true;
    in.rdy = true;
    gpib_ah_step(&ah, &in, &out);
    CHECK(ah.state == GPIB_AH_ACRS && out.rfd_true && !out.dac_true);
}

/* H4: each participant drives its own lines. The source must wait for
 * the LAST ready and the LAST accepting listener (2.4.5). */
static void two_listeners(int slow) {
    vbus_t bus;
    gpib_sh_t sh;
    gpib_sh_in_t s = { .tacs = true, .t1_us = 2 };
    gpib_sh_out_t o;
    vbus_init(&bus);
    for (int id = 0; id <= 2; ++id) {
        vbus_attach_as(&bus, id);
    }
    for (int id = 1; id <= 2; ++id) {
        vbus_assert(&bus, id, VBL_NRFD);
        vbus_assert(&bus, id, VBL_NDAC);
    }
    gpib_sh_init(&sh);
    sh.require_dac_low = true;
    gpib_sh_step(&sh, &s, &o);
    REQUIRE(sh.state == GPIB_SH_SGNS);
    s.nba = true;
    gpib_sh_step(&sh, &s, &o);
    s.now_us = 5;
    vbus_release(&bus, 3 - slow, VBL_NRFD);
    s.rfd = !vbus_level(&bus, VBL_NRFD);
    gpib_sh_step(&sh, &s, &o);
    CHECK(sh.state == GPIB_SH_SDYS && !o.dav_requested);
    vbus_release(&bus, slow, VBL_NRFD);
    s.rfd = !vbus_level(&bus, VBL_NRFD);
    gpib_sh_step(&sh, &s, &o);
    CHECK(sh.state == GPIB_SH_STRS && o.dav_requested);
    vbus_assert(&bus, 1, VBL_NRFD);
    vbus_assert(&bus, 2, VBL_NRFD);
    s.rfd = !vbus_level(&bus, VBL_NRFD);
    vbus_release(&bus, slow, VBL_NDAC);
    s.dac = !vbus_level(&bus, VBL_NDAC);
    gpib_sh_step(&sh, &s, &o);
    CHECK(o.dav_requested && !o.byte_accepted && !o.may_change_byte);
    vbus_release(&bus, 3 - slow, VBL_NDAC);
    s.dac = !vbus_level(&bus, VBL_NDAC);
    gpib_sh_step(&sh, &s, &o);
    CHECK(!o.dav_requested && o.byte_accepted);
    gpib_sh_step(&sh, &s, &o);
    CHECK(!o.byte_accepted);
}

static gpib_line_snap_t sample(oracle_peer_t *p) {
    gpib_line_snap_t s;
    REQUIRE(oracle_port_read_lines(p, &s));
    return s;
}

/* H5: exercise the independent peer itself, not just its consumer. */
static void peer_ack(void) {
    vbus_t bus;
    oracle_peer_t p;
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&p, &bus, 0, 6);
    vbus_assert(&bus, 0, VBL_ATN);
    vbus_drive_dio(&bus, 0, 0x26);
    (void)sample(&p);
    gpib_line_snap_t s = sample(&p);
    REQUIRE(!s.nrfd && s.ndac);
    p.freeze_clock = true;
    vbus_assert(&bus, 0, VBL_DAV);
    s = sample(&p);
    CHECK(s.nrfd && s.ndac);
    s = sample(&p);
    CHECK(s.nrfd && s.ndac);
    p.freeze_clock = false;
    (void)sample(&p);
    for (unsigned j = 0; j < 4; ++j) {
        s = sample(&p);
        CHECK(s.dav && s.nrfd && !s.ndac);
    }
    CHECK(p.n_cmds == 1 && p.listen);
    vbus_release(&bus, 0, VBL_DAV);
    s = sample(&p);
    CHECK(s.ndac);
    vbus_release(&bus, 0, VBL_ATN);
    vbus_drive_dio(&bus, 0, 0xff);
    (void)sample(&p);
    s = sample(&p);
    REQUIRE(!s.nrfd && s.ndac);
    vbus_assert(&bus, 0, VBL_DAV);
    for (unsigned j = 0; j < 4; ++j) {
        s = sample(&p);
        CHECK(s.nrfd && !s.ndac);
    }
    CHECK(p.rx_len == 1 && p.rx[0] == 0xff);
    CHECK(!p.violations && !p.trace_overflow);
}

/* H6: 0xff is data, never a substitute for a released DIO driver. */
static void monitor_ff(void) {
    vbus_t bus;
    oracle_peer_t p;
    uint8_t ff = 0xff, other = 0;
    gpib_line_drive_t d = { .dav = true };
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&p, &bus, 0, 6);
    p.base.drive_data(&p, &ff);
    p.base.drive(&p, &d);
    p.base.drive_data(&p, &ff);
    CHECK(p.violations == 0);
    p.base.drive_data(&p, &other);
    CHECK(p.violations == 1);
    d.dav = false;
    p.base.drive(&p, &d);
    p.base.drive_data(&p, &ff);
    d.dav = true;
    p.base.drive(&p, &d);
    p.base.drive_data(&p, NULL);
    CHECK(p.violations == 2);
}

/* H7: a stale talker has prepared its byte but NRFD is still asserted.
 * At takeover it observes ATN on the next sample and releases DIO.
 * No two DIO drivers may overlap, even for one drive callback. */
static void takeover(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    vbus_t bus;
    oracle_peer_t p;
    gpib_init_params_t ip = {0};
    gpib_handle_t t, b;
    gpib_result_t result;
    uint8_t reply = 0xff, cmd = 0x3f;
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&p, &bus, 0, 6);
    ip.system_controller = true;
    ip.own_address.primary = 5;
    ip.port = &p.base;
    REQUIRE(gpib_init(&ctx, &ip) == GPIB_OK);
    REQUIRE(gpib_start(&ctx) == GPIB_OK);
    for (int j = 0; j < 160; ++j) {
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    }
    /* Inject a prior talker's SDYS on an ATN-false bus. */
    vbus_release(&bus, 0, VBL_ATN);
    vbus_assert(&bus, 0, VBL_NDAC);
    vbus_release(&bus, 0, VBL_NRFD);
    p.talk = true;
    oracle_arm_reply(&p, &reply, 1, true);
    gpib_line_snap_t s = sample(&p);
    REQUIRE(s.dio == reply && s.eoi && !s.dav && bus.dio_active[p.self_id]);
    vbus_assert(&bus, 0, VBL_NRFD);
    s = sample(&p);
    CHECK(s.dio == reply && s.eoi && !s.dav);
    s = sample(&p);
    CHECK(s.dio == reply && s.eoi && !s.dav);
    REQUIRE(gpib_send_commands(&ctx, &cmd, 1, &t, &b) == GPIB_OK);
    int guard = 0;
    while (gpib_result_peek(&ctx, t, &result) != GPIB_OK) {
        REQUIRE(++guard < 2000);
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(result.reason == GPIB_TERM_COMPLETED);
    CHECK(p.n_cmds == 1 && p.cmds[0].raw == cmd);
    CHECK(bus.conflicts == 0 && p.violations == 0 && !p.trace_overflow);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

/* Stop the simulated clock for four observations as soon as the
 * source presents data. Counting process calls cannot satisfy T1. */
typedef struct {
    oracle_peer_t peer; /* first member, same user pointer */
    unsigned frozen;
    uint64_t presented;
    bool saw_dav;
} timed_port_t;

static bool timed_sample(void *user, gpib_line_snap_t *s) {
    timed_port_t *port = user;
    oracle_peer_t *p = &port->peer;
    bool data = p->bus->dio_active[p->core_id] && !vbus_level(p->bus, VBL_ATN);
    if (data && port->frozen < 4) {
        if (!port->frozen) {
            port->presented = p->now_us;
        }
        p->freeze_clock = true;
        port->frozen++;
    }
    bool ok = oracle_port_read_lines(p, s);
    if (ok && data && s->dav && !port->saw_dav) {
        /* DAV was already driven before this read advanced the clock. */
        CHECK(!p->freeze_clock && s->now_us - 1u - port->presented >= 2u);
        port->saw_dav = true;
    }
    p->freeze_clock = false;
    return ok;
}

/* H8: inspect the real sequencer through the independent line port.
 * The last byte is 0xff and the listener withholds acceptance. */
static void held_end(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    vbus_t bus;
    timed_port_t port = {0};
    oracle_peer_t *p = &port.peer;
    gpib_init_params_t ip = {0};
    gpib_handle_t t, b;
    gpib_result_t result;
    uint8_t byte = 0xff;
    gpib_request_t r = {0};
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(p, &bus, 0, 6);
    p->base.read_lines = timed_sample;
    p->base.user = &port;
    ip.system_controller = true;
    ip.own_address.primary = 5;
    ip.port = &p->base;
    REQUIRE(gpib_init(&ctx, &ip) == GPIB_OK);
    REQUIRE(gpib_start(&ctx) == GPIB_OK);
    p->hold_byte = true;
    r.kind = GPIB_REQ_WRITE;
    r.address.primary = 6;
    r.tx_data = &byte;
    r.tx_len = 1;
    REQUIRE(gpib_submit(&ctx, &r, &t, &b) == GPIB_OK);
    int guard = 0;
    while (!vbus_level(&bus, VBL_DAV) || vbus_level(&bus, VBL_ATN)) {
        REQUIRE(++guard < 2000);
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    }
    for (unsigned j = 0; j < 3; ++j) {
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
        CHECK(gpib_result_peek(&ctx, t, &result) == GPIB_NO_RESULT);
    }
    p->hold_byte = false;
    while (gpib_result_peek(&ctx, t, &result) != GPIB_OK) {
        REQUIRE(++guard < 2000);
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(port.frozen == 4 && port.saw_dav);
    REQUIRE(!p->trace_overflow && !p->dr_overflow);
    CHECK(result.reason == GPIB_TERM_COMPLETED && result.bytes_confirmed == 1);
    CHECK(p->rx_len == 1 && p->rx[0] == byte && p->violations == 0);
    size_t setup = 0, valid = 0, ack = 0;
    for (size_t j = 0; j < p->trace_len; ++j) {
        const oracle_trace_t *x = &p->trace[j];
        if (x->atn || !x->dav) {
            if (valid) {
                CHECK(ack == 1);
            }
            setup = (!x->atn && x->eoi && x->dio == byte) ? setup + 1 : 0;
            continue;
        }
        if (!valid) {
            CHECK(setup >= 2); /* DIO and END present before DAV */
        }
        ++valid;
        CHECK(x->dio == byte && x->eoi && x->nrfd);
        CHECK(ack == 0); /* source drops DAV on first observed acceptance */
        if (!x->ndac) {
            ++ack;
        }
    }
    CHECK(valid >= 3 && ack == 1);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

void suite_handshake(void) {
    timer_edges(50);
    timer_edges(UINT64_MAX - 1u);
    command_to_data();
    two_listeners(1);
    two_listeners(2);
    peer_ack();
    monitor_ff();
    takeover();
    held_end();
}
