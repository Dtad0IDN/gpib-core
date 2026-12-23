#include <string.h>

#include "gpib/gpib.h"
#include "gpib/gpib_storage.h"
#include "../src/gpib_internal.h"
#include "mock_bus.h"
#include "oracle_peer.h"
#include "test_util.h"

/* IEEE 488.1-1987, Fig. 14 and Tables 34-35. Test the five groups
 * concurrently, without relying on the sequencer to order inputs. */
static gpib_c_in_t inputs(void) {
    return (gpib_c_in_t){ .t6_us = 12, .t7_us = 1, .t8_us = 101,
        .t9_us = 2, .t10_us = 2 };
}

static void main_table(void) {
    static const gpib_c_state_t states[] = {
        GPIB_C_CIDS, GPIB_C_CADS, GPIB_C_CACS, GPIB_C_CTRS, GPIB_C_CSBS,
        GPIB_C_CSHS, GPIB_C_CSWS, GPIB_C_CAWS, GPIB_C_CPWS, GPIB_C_CPPS
    };
    static const bool atn[] = { false, false, true, true, false,
                                false, true, true, true, true };
    gpib_controller_t c;
    gpib_c_out_t out;
    memset(&c, 0xa5, sizeof(c));
    gpib_controller_init(&c);
    CHECK(c.main == GPIB_C_CIDS && c.sc == GPIB_C_SNAS && c.srq == GPIB_C_CSNS);
    CHECK(c.ifc == GPIB_C_SIIS && c.ren == GPIB_C_SRIS);
    CHECK(!c.main_hold && !c.ifc_hold && !c.ren_hold);
    CHECK(!c.main_start_us && !c.main_dur_us && !c.ifc_start_us &&
          !c.ifc_dur_us && !c.ren_t8_us && !c.ren_released_us);
    for (unsigned i = 0; i < sizeof(states) / sizeof(states[0]); ++i) {
        for (unsigned mask = 0; mask < 16; ++mask) {
            gpib_controller_init(&c);
            c.main = states[i];
            c.main_hold = true;
            c.main_dur_us = 10;
            gpib_c_in_t in = inputs();
            in.ifc = (mask & 1u) != 0;
            in.rsc = (mask & 2u) != 0;
            in.srq = (mask & 4u) != 0;
            in.atn = in.strs = in.tcs = true;
            in.rpp = states[i] != GPIB_C_CAWS;
            if (mask & 8u) {
                /* Exercise an enabled local transition against IFC. */
                in.tct_received = in.tads = in.anrs = in.tca = true;
                in.atn = in.strs = false;
                in.now_us = 10;
            }
            gpib_controller_step(&c, &in, &out);
            if (in.ifc && !in.rsc) {
                CHECK(c.main == GPIB_C_CIDS && !out.atn_request && !out.cic);
                CHECK(!c.main_hold && !out.became_cic);
                CHECK(out.lost_cic == (i != 0));
            } else if (!(mask & 8u)) {
                CHECK(c.main == states[i] && out.atn_request == atn[i]);
                CHECK(out.cacs == (i == 2) && out.cic == (i != 0));
                CHECK(!out.became_cic && !out.lost_cic);
            }
            if (in.ifc && i == 0) CHECK(c.main == GPIB_C_CIDS);
            CHECK(out.srq_active == in.srq && (c.srq == GPIB_C_CSRS) == in.srq);
            CHECK((c.sc == GPIB_C_SACS) == in.rsc);
            CHECK(!out.ifc_assert && !out.ren_assert);
        }
    }
}

static void command_guards(void) {
    gpib_controller_t c;
    gpib_c_out_t out;
    for (unsigned mask = 0; mask < 8; ++mask) {
        gpib_c_in_t in = inputs();
        gpib_controller_init(&c);
        in.tct_received = (mask & 1u) != 0;
        in.tads = (mask & 2u) != 0;
        in.ifc = (mask & 4u) != 0;
        in.atn = true;
        gpib_controller_step(&c, &in, &out);
        CHECK(c.main == (mask == 3 ? GPIB_C_CADS : GPIB_C_CIDS));
        CHECK(out.became_cic == (mask == 3) && !out.atn_request);
        in.ifc = in.atn = in.tct_received = false;
        gpib_controller_step(&c, &in, &out);
        CHECK(c.main == (mask == 3 ? GPIB_C_CACS : GPIB_C_CIDS));

        c.main = GPIB_C_CACS;
        in.gts = (mask & 1u) != 0;
        in.rpp = !in.gts;
        in.sdys = (mask & 2u) != 0;
        in.strs = (mask & 4u) != 0;
        gpib_controller_step(&c, &in, &out);
        CHECK(c.main == (mask == 0 ? GPIB_C_CPWS :
                         mask == 1 ? GPIB_C_CSBS : GPIB_C_CACS));
    }
    gpib_c_in_t in = inputs();
    gpib_controller_init(&c);
    c.main = GPIB_C_CACS;
    in.send_tct = in.strs = in.tads = true;
    gpib_controller_step(&c, &in, &out);
    CHECK(out.cacs && !out.lost_cic); /* pass to self */
    in.tads = false;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CTRS && out.atn_request);
    in.send_tct = false;
    gpib_controller_step(&c, &in, &out);
    CHECK(out.cic && !out.lost_cic && c.main == GPIB_C_CTRS);
    in.strs = false;
    gpib_controller_step(&c, &in, &out);
    CHECK(!out.cic && out.lost_cic && !out.atn_request);
}

static void takeover(uint64_t start) {
    gpib_controller_t c;
    gpib_c_in_t in = inputs();
    gpib_c_out_t out;
    gpib_controller_init(&c);
    c.main = GPIB_C_CSBS;
    in.now_us = start;
    in.tcs = true;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CSBS);
    in.anrs = true;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CSHS && !out.atn_request);
    ++in.now_us;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CSHS && !out.atn_request);
    ++in.now_us;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CSWS && out.atn_request);
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CSWS);
    ++in.now_us;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CAWS && out.atn_request);
    in.tcs = false; /* 2.12.5: remove only during CAWS */
    ++in.now_us;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CAWS);
    ++in.now_us;
    gpib_controller_step(&c, &in, &out);
    CHECK(out.cacs);
    in.gts = true;
    gpib_controller_step(&c, &in, &out);
    in.gts = false;
    in.tca = true;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CSWS && out.atn_request);
    in.tca = false;
    in.tads = true;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CAWS); /* TADS bypasses T7 */
    in.rpp = true;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CPWS);
}

static void poll_return(unsigned elapsed) {
    gpib_controller_t c;
    gpib_c_out_t out;
    gpib_c_in_t in = inputs();
    gpib_controller_init(&c);
    c.main = GPIB_C_CACS;
    in.now_us = UINT64_MAX - 5u;
    in.rpp = true;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CPWS);
    in.now_us += elapsed;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == (elapsed < 12 ? GPIB_C_CPWS : GPIB_C_CPPS));
    in.rpp = false;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CAWS && out.atn_request);
    ++in.now_us;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.main == GPIB_C_CAWS && !out.cacs);
    ++in.now_us;
    gpib_controller_step(&c, &in, &out);
    CHECK(out.cacs);
}

static void system_groups(void) {
    gpib_controller_t c;
    gpib_c_in_t in = inputs();
    gpib_c_out_t out;
    gpib_controller_init(&c);
    in.sre = in.sic = true;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.ren == GPIB_C_SRIS && c.ifc == GPIB_C_SIIS && !out.cic);
    in.rsc = true;
    in.now_us = 100;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.ren == GPIB_C_SRIS && !out.ren_assert);
    CHECK(out.ifc_assert && out.became_cic && c.main == GPIB_C_CADS);
    ++in.now_us;
    gpib_controller_step(&c, &in, &out);
    CHECK(out.ren_assert && out.ifc_assert && c.ren == GPIB_C_SRAS);
    in.now_us = 201;
    gpib_controller_step(&c, &in, &out);
    CHECK(out.ifc_assert); /* sic held beyond T8 */
    in.rsc = false;
    gpib_controller_step(&c, &in, &out);
    CHECK(!out.ifc_assert && !out.ren_assert && c.sc == GPIB_C_SNAS);
    CHECK(c.ifc == GPIB_C_SIIS && c.ren == GPIB_C_SRIS);
    in.rsc = true;
    in.sic = false;
    in.now_us = 301;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.ren == GPIB_C_SRIS && !out.ren_assert);
    ++in.now_us;
    gpib_controller_step(&c, &in, &out);
    CHECK(out.ren_assert && c.ifc == GPIB_C_SINS);
    in.sre = false;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.ren == GPIB_C_SRNS && !out.ren_assert);
    in.now_us = 600;
    gpib_controller_step(&c, &in, &out);
    CHECK(c.ren_released_us == 302 && !out.ren_assert);
    in.now_us = 700;
    in.sre = true;
    gpib_controller_step(&c, &in, &out);
    CHECK(!out.ren_assert); /* time before sre does not count in SRNS */
    in.now_us += 100;
    in.sre = false;
    gpib_controller_step(&c, &in, &out);
    CHECK(!out.ren_assert);
    in.now_us = UINT64_MAX - 50u;
    in.sre = in.sic = true;
    gpib_controller_step(&c, &in, &out);
    CHECK(!out.ren_assert && out.ifc_assert);
    in.sic = false;
    in.now_us += 100;
    gpib_controller_step(&c, &in, &out);
    CHECK(!out.ren_assert && out.ifc_assert);
    ++in.now_us;
    gpib_controller_step(&c, &in, &out);
    CHECK(out.ren_assert && !out.ifc_assert);
}

static void start(gpib_context_t *ctx, gpib_port_t *port, bool sc) {
    gpib_init_params_t ip = { .port = port, .system_controller = sc,
        .own_address.primary = 5 };
    REQUIRE(gpib_init(ctx, &ip) == GPIB_OK);
    REQUIRE(gpib_start(ctx) == GPIB_OK);
}

static void stop(gpib_context_t *ctx) {
    REQUIRE(gpib_request_shutdown(ctx) == GPIB_OK);
    REQUIRE(gpib_process(ctx) == GPIB_OK);
    CHECK(gpib_deinit(ctx) == GPIB_OK);
}

static void done(gpib_context_t *ctx, gpib_handle_t t, gpib_handle_t b,
    gpib_term_reason_t reason) {
    gpib_result_t r;
    unsigned guard = 0;
    while (gpib_result_peek(ctx, t, &r) == GPIB_NO_RESULT && guard++ < 2000)
        REQUIRE(gpib_process(ctx) == GPIB_OK);
    REQUIRE(gpib_result_peek(ctx, t, &r) == GPIB_OK);
    CHECK(r.reason == reason);
    CHECK(gpib_result_ack(ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(ctx, t) == GPIB_OK);
}

/* Check actual port edges, including RESET immediately after start,
 * after power-on IFC, and with REN already asserted. */
static void reset_wire(unsigned mode) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    static oracle_peer_t peer;
    vbus_t bus;
    gpib_handle_t t, b;
    uint8_t addr = 6;
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&peer, &bus, 0, 6);
    start(&ctx, &peer.base, true);
    if (mode == 2) REQUIRE(gpib_remote_enable(&ctx, true) == GPIB_OK);
    if (mode != 0) {
        for (unsigned i = 0; i < 140; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    }
    REQUIRE(gpib_system_reset(&ctx, &addr, 1, &t, &b) == GPIB_OK);
    done(&ctx, t, b, GPIB_TERM_COMPLETED);
    bool ifc = false, ren = false;
    unsigned pulses = 0, rise = 0, fall = 0, ren_at = 0, first_cmd = 0;
    for (size_t i = 0; i < peer.dr_n; ++i) {
        const oracle_drive_rec_t *d = &peer.dr_journal[i];
        if (d->ifc && !ifc) {
            rise = d->round;
            ++pulses;
            if (pulses == 2) CHECK(ren && ren_at < rise && fall < rise);
        }
        if (!d->ifc && ifc) {
            fall = d->round;
            CHECK(fall - rise > 100u); /* one us per oracle round */
        }
        if (d->ren && !ren) ren_at = d->round;
        if (ren) CHECK(d->ren);
        if (d->dav && !first_cmd) first_cmd = d->round;
        if (d->ifc) CHECK(!d->dav);
        ifc = d->ifc;
        ren = d->ren;
    }
    CHECK(ren && !ifc && pulses == 2 && first_cmd > fall);
    CHECK(peer.n_cmds >= 1 && peer.cmds[0].cmd == OC_DCL && peer.dcl_count == 1);
    CHECK(peer.rx_len == 5 && !memcmp(peer.rx, "*RST\n", 5));
    CHECK(!peer.violations && !peer.dr_overflow);
    stop(&ctx);
}

/* Observe each exchange. Keep NDAC asserted for an extra five samples
 * while TCT is live. A command cursor is not an ACDS event. */
static void pass_wire(bool self, bool raw, bool cancel) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    shared_bus_t bus;
    bus_port_t port;
    gpib_handle_t t, b;
    shared_bus_init(&bus);
    bus_port_init(&port, &bus, 0);
    vbus_attach_as(&bus.bus, 1);
    start(&ctx, &port.base, true);
    for (unsigned i = 0; i < 120; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    uint8_t addr = self ? 5 : 6;
    uint8_t cmds[] = { (uint8_t)(0x40u + addr), 0x09 };
    if (raw)
        REQUIRE(gpib_send_commands(&ctx, cmds, 2, &t, &b) == GPIB_OK);
    else
        REQUIRE(gpib_pass_control(&ctx, addr, &t, &b) == GPIB_OK);
    REQUIRE(gpib_executor_try_publish(&ctx));
    unsigned holds = 0;
    for (unsigned i = 0; i < 100; ++i) {
        bool dav = vbus_level(&bus.bus, VBL_DAV);
        if (!dav || (bus.bus.dio_value[0] == 9 && holds++ < 5))
            vbus_assert(&bus.bus, 1, VBL_NDAC);
        else
            vbus_release(&bus.bus, 1, VBL_NDAC);
        if (!gpib_executor_step(&ctx)) break;
        bool tct = vbus_level(&bus.bus, VBL_DAV) && bus.bus.dio_value[0] == 9;
        CHECK(ctx.line.ctrl.main == (tct && !self ? GPIB_C_CTRS : GPIB_C_CACS));
        CHECK(vbus_level(&bus.bus, VBL_ATN));
        if (tct && cancel) {
            gpib_result_t r;
            REQUIRE(gpib_request_cancel(&ctx, t) == GPIB_OK);
            REQUIRE(gpib_process(&ctx) == GPIB_OK);
            REQUIRE(gpib_result_peek(&ctx, t, &r) == GPIB_OK);
            CHECK(r.reason == GPIB_TERM_CANCELED && r.last_byte_uncertain);
            CHECK(ctx.line.ctrl.main == GPIB_C_CIDS &&
                !vbus_level(&bus.bus, VBL_ATN) && !vbus_level(&bus.bus, VBL_DAV) &&
                !bus.bus.dio_active[0]);
            done(&ctx, t, b, GPIB_TERM_CANCELED);
            stop(&ctx);
            return;
        }
    }
    CHECK(!cancel);
    REQUIRE(holds == 6);
    CHECK(ctx.line.ctrl.main == (self ? GPIB_C_CACS : GPIB_C_CIDS));
    CHECK(vbus_level(&bus.bus, VBL_ATN) == self && !bus.bus.dio_active[0]);
    done(&ctx, t, b, GPIB_TERM_COMPLETED);
    if (!self && ctx.line.ctrl.main == GPIB_C_CIDS)
        CHECK(gpib_parallel_poll(&ctx, &t, &b) == GPIB_NOT_CIC);
    stop(&ctx);
}

/* Deliberate gap between the first two samples. T8 begins at the
 * drive edge, not at the earlier request or previous read_lines. */
static void ifc_gap(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    shared_bus_t bus;
    bus_port_t port;
    shared_bus_init(&bus);
    bus_port_init(&port, &bus, 0);
    start(&ctx, &port.base, true);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    if (!vbus_level(&bus.bus, VBL_IFC)) {
        bus.now_us += 400;
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    }
    REQUIRE(vbus_level(&bus.bus, VBL_IFC));
    uint64_t rise = bus.now_us;
    while (vbus_level(&bus.bus, VBL_IFC) && bus.now_us - rise < 300)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(bus.now_us - rise > 100 && !vbus_level(&bus.bus, VBL_IFC));
    stop(&ctx);
}

/* A non-SC in CADS must neither publish a command nor seize ATN.
 * A short external IFC during an active transfer must revoke CIC. */
static bool pending_ifc;
static bool poll_ifc(void *user, gpib_port_event_t *ev) {
    (void)user;
    if (!pending_ifc) return false;
    pending_ifc = false;
    *ev = (gpib_port_event_t){ .type = GPIB_PEVT_IFC };
    return true;
}

static void ownership(bool queued) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    shared_bus_t bus;
    bus_port_t port;
    gpib_handle_t t, b;
    uint8_t addr = 6;
    gpib_request_t reset = { .kind = GPIB_REQ_RESET, .tx_data = &addr, .tx_len = 1 };
    shared_bus_init(&bus);
    bus_port_init(&port, &bus, 0);
    start(&ctx, &port.base, false);
    vbus_attach_as(&bus.bus, 1);
    vbus_assert(&bus.bus, 1, VBL_ATN);
    ctx.line.ctrl.main = GPIB_C_CADS;
    REQUIRE(gpib_send_commands(&ctx, (uint8_t[]){ 0x14 }, 1, &t, &b) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(!bus.bus.dio_active[0] && !(bus.bus.assert_mask[0] & (1u << VBL_ATN)));
    CHECK(ctx.line.ctrl.main == GPIB_C_CADS && ctx.line.seq == GPIB_LSEQ_IDLE);
    vbus_release(&bus.bus, 1, VBL_ATN);
    vbus_assert(&bus.bus, 1, VBL_NDAC);
    for (unsigned i = 0; i < 6; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CACS && vbus_level(&bus.bus, VBL_DAV));
    if (queued) {
        port.base.poll_event = poll_ifc;
        pending_ifc = true;
        CHECK(!gpib_executor_step(&ctx) && !pending_ifc);
    } else {
        vbus_assert(&bus.bus, 1, VBL_IFC);
        gpib_lineexec_step(&ctx);
        vbus_release(&bus.bus, 1, VBL_IFC);
    }
    CHECK(ctx.line.ctrl.main == GPIB_C_CIDS && !ctx.line.we_drive_atn);
    CHECK(ctx.action.last_byte_uncertain);
    done(&ctx, t, b, GPIB_TERM_IFC);
    CHECK(!vbus_level(&bus.bus, VBL_ATN) && !bus.bus.dio_active[0]);
    ctx.line.ctrl.main = GPIB_C_CACS;
    gpib_status_t status = gpib_submit(&ctx, &reset, &t, &b);
    CHECK(status == GPIB_UNSUPPORTED);
    if (status == GPIB_OK) {
        REQUIRE(gpib_request_cancel(&ctx, t) == GPIB_OK);
        CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
        CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    }
    CHECK(!ctx.ren_request && !ctx.ifc_request);
    gpib_lineexec_external_ifc(&ctx);
    CHECK(ctx.line.ctrl.main == GPIB_C_CIDS);
    stop(&ctx);
}

/* A source independent of gpib_controller_step. Deliver one ACDS
 * event and leave ATN asserted until the caller explicitly releases it. */
static void receive_cmd(gpib_context_t *ctx, vbus_t *bus, uint8_t cmd) {
    vbus_assert(bus, 1, VBL_ATN);
    for (unsigned i = 0; i < 10 && ctx->line.ah.state != GPIB_AH_ACRS; ++i)
        gpib_lineexec_poll_idle(ctx);
    REQUIRE(ctx->line.ah.state == GPIB_AH_ACRS);
    vbus_drive_dio(bus, 1, cmd);
    vbus_assert(bus, 1, VBL_DAV);
    gpib_lineexec_poll_idle(ctx);
    REQUIRE(ctx->line.ah.state == GPIB_AH_ACDS);
    gpib_lineexec_poll_idle(ctx);
    REQUIRE(!vbus_level(bus, VBL_NDAC));
    vbus_release(bus, 1, VBL_DAV);
    vbus_release_dio(bus, 1);
    gpib_lineexec_poll_idle(ctx);
}

static void receive_control(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    shared_bus_t bus;
    bus_port_t port;
    gpib_status_info_t info;
    shared_bus_init(&bus);
    bus_port_init(&port, &bus, 0);
    vbus_attach_as(&bus.bus, 1);
    start(&ctx, &port.base, false);
    REQUIRE(gpib_set_address(&ctx, (gpib_address_t){ 5, 3, true }) == GPIB_OK);
    receive_cmd(&ctx, &bus.bus, 0x09);
    CHECK(ctx.line.ctrl.main == GPIB_C_CIDS);
    receive_cmd(&ctx, &bus.bus, 0x45);
    receive_cmd(&ctx, &bus.bus, 0x64);
    receive_cmd(&ctx, &bus.bus, 0x09);
    CHECK(ctx.line.ctrl.main == GPIB_C_CIDS);
    vbus_assert(&bus.bus, 1, VBL_SRQ);
    receive_cmd(&ctx, &bus.bus, 0xc5);
    receive_cmd(&ctx, &bus.bus, 0xe3);
    receive_cmd(&ctx, &bus.bus, 0x89);
    CHECK(ctx.line.ctrl.main == GPIB_C_CADS);
    CHECK(ctx.line.ctrl.srq == GPIB_C_CSRS);
    REQUIRE(gpib_query_status(&ctx, &info) == GPIB_OK);
    CHECK(info.srq_active && !(bus.bus.assert_mask[0] & (1u << VBL_ATN)));
    vbus_release(&bus.bus, 1, VBL_ATN);
    vbus_release(&bus.bus, 1, VBL_SRQ);
    for (unsigned i = 0; i < 3; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CACS && vbus_level(&bus.bus, VBL_ATN));
    CHECK(ctx.line.ctrl.srq == GPIB_C_CSNS);
    REQUIRE(gpib_query_status(&ctx, &info) == GPIB_OK);
    CHECK(!info.srq_active);
    CHECK(gpib_remote_enable(&ctx, true) == GPIB_UNSUPPORTED);
    CHECK(gpib_interface_clear(&ctx) == GPIB_UNSUPPORTED);
    stop(&ctx);
}

static void takeover_wire(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    static oracle_peer_t peer;
    vbus_t bus;
    gpib_handle_t t, b;
    gpib_result_t r;
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&peer, &bus, 0, 6);
    start(&ctx, &peer.base, true);
    for (unsigned i = 0; i < 130; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    /* Begin in standby. Even a fast process loop cannot spend T7 or
     * T9 by repeatedly sampling the same timestamp. */
    ctx.line.ctrl.main = GPIB_C_CSBS;
    vbus_release(&bus, 0, VBL_ATN);
    peer.freeze_clock = true;
    REQUIRE(gpib_send_commands(&ctx, (uint8_t[]){ 0x14 }, 1, &t, &b) == GPIB_OK);
    for (unsigned i = 0; i < 3; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CSWS && vbus_level(&bus, VBL_ATN));
    CHECK(!bus.dio_active[0] && !vbus_level(&bus, VBL_DAV));
    peer.now_us += 2;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CAWS && !bus.dio_active[0]);
    ++peer.now_us;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(!bus.dio_active[0] && !vbus_level(&bus, VBL_DAV));
    peer.freeze_clock = false;
    done(&ctx, t, b, GPIB_TERM_COMPLETED);
    REQUIRE(gpib_parallel_poll(&ctx, &t, &b) == GPIB_OK);
    REQUIRE(gpib_executor_try_publish(&ctx));
    unsigned guard = 0;
    while (!vbus_level(&bus, VBL_EOI) && guard++ < 10)
        REQUIRE(gpib_executor_step(&ctx));
    REQUIRE(guard < 10);
    CHECK(ctx.line.ctrl.main == GPIB_C_CPWS && !bus.dio_active[0]);
    peer.freeze_clock = true;
    peer.now_us += GPIB_CFG_T6_SETTLE_US - 1u;
    REQUIRE(gpib_executor_step(&ctx));
    CHECK(ctx.line.ctrl.main == GPIB_C_CPWS && vbus_level(&bus, VBL_EOI));
    ++peer.now_us;
    CHECK(!gpib_executor_step(&ctx));
    CHECK(!vbus_level(&bus, VBL_EOI) && vbus_level(&bus, VBL_ATN));
    done(&ctx, t, b, GPIB_TERM_COMPLETED);
    REQUIRE(gpib_send_commands(&ctx, (uint8_t[]){ 0x01 }, 1, &t, &b) == GPIB_OK);
    ++peer.now_us;
    for (unsigned i = 0; i < 3; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_result_peek(&ctx, t, &r) == GPIB_NO_RESULT);
    CHECK(ctx.line.ctrl.main == GPIB_C_CAWS && vbus_level(&bus, VBL_ATN));
    CHECK(!bus.dio_active[0] && !vbus_level(&bus, VBL_DAV));
    peer.freeze_clock = false;
    done(&ctx, t, b, GPIB_TERM_COMPLETED);
    CHECK(peer.n_cmds == 2 && !peer.violations);
    stop(&ctx);
}

/* A user IFC while waiting for DAC must not leave the old SH
 * running into the pulse. RESET has its own internal IFC phase. */
static void interrupt_command(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    shared_bus_t bus;
    bus_port_t port;
    gpib_handle_t t, b;
    gpib_result_t r;
    uint8_t cmd = 0x14;
    shared_bus_init(&bus);
    bus_port_init(&port, &bus, 0);
    vbus_attach_as(&bus.bus, 1);
    start(&ctx, &port.base, true);
    for (unsigned i = 0; i < 140; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    vbus_assert(&bus.bus, 1, VBL_NDAC);
    REQUIRE(gpib_send_commands(&ctx, &cmd, 1, &t, &b) == GPIB_OK);
    for (unsigned i = 0; i < 5; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(vbus_level(&bus.bus, VBL_DAV));
    REQUIRE(gpib_interface_clear(&ctx) == GPIB_OK);
    bool pulse = false;
    for (unsigned i = 0; i < 130; ++i) {
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
        if (vbus_level(&bus.bus, VBL_IFC)) {
            pulse = true;
            CHECK(!vbus_level(&bus.bus, VBL_DAV) && !bus.bus.dio_active[0]);
        }
    }
    CHECK(pulse && !vbus_level(&bus.bus, VBL_IFC));
    REQUIRE(gpib_result_peek(&ctx, t, &r) == GPIB_OK);
    CHECK(r.last_byte_uncertain);
    done(&ctx, t, b, GPIB_TERM_IFC);
    stop(&ctx);
}

static void raw_transfer(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    static oracle_peer_t peer;
    vbus_t bus;
    gpib_handle_t t, b;
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&peer, &bus, 0, 6);
    start(&ctx, &peer.base, true);
    for (unsigned i = 0; i < 140; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    uint8_t addr = 6;
    REQUIRE(gpib_system_reset(&ctx, &addr, 1, &t, &b) == GPIB_OK);
    CHECK(!ctx.ren_request && !ctx.ifc_request);
    REQUIRE(gpib_request_cancel(&ctx, t) == GPIB_OK);
    done(&ctx, t, b, GPIB_TERM_CANCELED);
    CHECK(!ctx.ren_request && !ctx.ifc_request && !vbus_level(&bus, VBL_REN));
    uint8_t list[] = { 0x46, 0x09, 0x14 };
    REQUIRE(gpib_send_commands(&ctx, list, sizeof(list), &t, &b) == GPIB_OK);
    done(&ctx, t, b, GPIB_TERM_PHASE_INTERRUPTED);
    CHECK(peer.n_cmds == 2 && peer.dcl_count == 0);
    CHECK(ctx.line.ctrl.main == GPIB_C_CIDS && !vbus_level(&bus, VBL_ATN));
    REQUIRE(gpib_remote_enable(&ctx, true) == GPIB_OK);
    for (unsigned i = 0; i < 120; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(vbus_level(&bus, VBL_REN) && !vbus_level(&bus, VBL_ATN));
    REQUIRE(gpib_interface_clear(&ctx) == GPIB_OK);
    for (unsigned i = 0; i < 120; ++i) {
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
        if (vbus_level(&bus, VBL_IFC))
            CHECK(!vbus_level(&bus, VBL_ATN) && !vbus_level(&bus, VBL_DAV));
    }
    CHECK(ctx.line.ctrl.main == GPIB_C_CACS && vbus_level(&bus, VBL_ATN));
    CHECK(!peer.violations);
    /* Sender cannot infer whether a TCT recipient exists. */
    uint8_t bare = 0x09;
    REQUIRE(gpib_send_commands(&ctx, &bare, 1, &t, &b) == GPIB_OK);
    done(&ctx, t, b, GPIB_TERM_COMPLETED);
    CHECK(ctx.line.ctrl.main == GPIB_C_CIDS && !vbus_level(&bus, VBL_ATN));
    stop(&ctx);
}

/* A real terminal byte, followed by a deliberately stretched DAV.
 * Keep DIO and EOI valid throughout the AWNS tail. */
static void c5_wire(bool explicit_request, uint64_t stamp) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    static oracle_peer_t peer;
    vbus_t bus;
    gpib_handle_t t, b;
    gpib_result_t result;
    uint8_t received[2] = {0, 0x7d};
    uint8_t reply = 0x14; /* would be DCL if sampled with ATN */
    gpib_request_t rx = { .kind = GPIB_REQ_RECEIVE, .address.primary = 6,
        .rx_data = received, .rx_cap = 2 };
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&peer, &bus, 0, 6);
    start(&ctx, &peer.base, true);
    for (unsigned i = 0; i < 130; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_take_control_sync(&ctx, &t, &b) == GPIB_INVALID_STATE);
    oracle_arm_reply(&peer, &reply, 1, true);
    REQUIRE(gpib_submit(&ctx, &rx, &t, &b) == GPIB_OK);
    REQUIRE(gpib_executor_try_publish(&ctx));
    unsigned guard = 0;
    while (gpib_executor_step(&ctx)) REQUIRE(++guard < 200);
    REQUIRE(ctx.line.ah.state == GPIB_AH_AWNS && vbus_level(&bus, VBL_DAV));
    peer.stretch_dav = true;
    gpib_executor_account(&ctx);
    REQUIRE(gpib_result_peek(&ctx, t, &result) == GPIB_OK);
    CHECK(result.bytes_confirmed == 1 && result.end_cause == GPIB_END_EOI);
    done(&ctx, t, b, GPIB_TERM_COMPLETED);
    REQUIRE(ctx.line.ctrl.main == GPIB_C_CSBS && ctx.line.addr.lads);
    size_t from = peer.dr_n;
    peer.freeze_clock = true;
    if (explicit_request) {
        REQUIRE(gpib_take_control_sync(&ctx, &t, &b) == GPIB_OK);
    } else {
        REQUIRE(gpib_send_commands(&ctx, (uint8_t[]){0x3f}, 1, &t, &b) == GPIB_OK);
    }
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(ctx.line.ctrl.main == GPIB_C_CSBS && ctx.line.tcs);
    REQUIRE(peer.dr_n > from);
    for (size_t i = from; i < peer.dr_n; ++i) {
        oracle_drive_rec_t d = peer.dr_journal[i];
        CHECK(!d.atn && d.nrfd && !d.ndac && !d.dav && !d.eoi);
    }
    peer.stretch_dav = false;
    peer.now_us = stamp;
    from = peer.dr_n;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CSHS && ctx.line.ah.state == GPIB_AH_ANRS);
    peer.now_us += 2;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CSHS && ctx.line.tcs);
    for (size_t i = from; i < peer.dr_n; ++i) {
        oracle_drive_rec_t d = peer.dr_journal[i];
        CHECK(!d.atn && d.nrfd && d.ndac && !d.dav && !d.eoi);
    }
    ++peer.now_us;
    from = peer.dr_n;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CSWS && ctx.line.tcs);
    ++peer.now_us;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CSWS && ctx.line.ah.state == GPIB_AH_ANRS);
    for (size_t i = from; i < peer.dr_n; ++i) {
        oracle_drive_rec_t d = peer.dr_journal[i];
        CHECK(d.atn && d.nrfd && d.ndac && !d.dav && !d.eoi);
    }
    ++peer.now_us;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CAWS && !ctx.line.tcs);
    peer.now_us += 2;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(!bus.dio_active[0] && !vbus_level(&bus, VBL_DAV));
    CHECK(ctx.line.ctrl.main == GPIB_C_CAWS && vbus_level(&bus, VBL_ATN));
    CHECK(gpib_result_peek(&ctx, t, &result) == GPIB_NO_RESULT);
    ++peer.now_us;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CACS);
    peer.freeze_clock = false;
    done(&ctx, t, b, GPIB_TERM_COMPLETED);
    CHECK(received[0] == 0x14 && received[1] == 0x7d && !peer.dcl_count);
    CHECK(peer.n_cmds == (explicit_request ? 3u : 4u));
    CHECK(!peer.violations && !bus.conflicts && !peer.dr_overflow);
    CHECK(vbus_level(&bus, VBL_ATN));
    stop(&ctx);
}

/* Interrupt a real serial poll at the boundary between the status
 * byte and SPD. Use both active and idle takeover paths. */
enum c5_event { C5_NORMAL, C5_CANCEL, C5_TIMEOUT, C5_IFC, C5_IRQ_IFC, C5_OWN_IFC };

static void c5_poll(enum c5_event event, gpib_c_state_t cut) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    static oracle_peer_t peer;
    vbus_t bus;
    gpib_handle_t t, b;
    gpib_result_t r;
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&peer, &bus, 0, 6);
    bool sc = event != C5_IFC && event != C5_IRQ_IFC;
    start(&ctx, &peer.base, sc);
    if (sc) {
        for (unsigned i = 0; i < 130; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    } else {
        CHECK(gpib_take_control_sync(&ctx, &t, &b) == GPIB_NOT_CIC);
        /* Seed the post-TCT state. receive_control covers the handoff. */
        ctx.line.ctrl.main = GPIB_C_CACS;
        ctx.line.cic_once = true;
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    }
    oracle_set_stb(&peer, 0x14, true);
    peer.stretch_dav = true;
    REQUIRE(gpib_serial_poll(&ctx, 6, &t, &b) == GPIB_OK);
    REQUIRE(gpib_executor_try_publish(&ctx));
    unsigned guard = 0;
    while (!ctx.line.tcs && guard++ < 200) REQUIRE(gpib_executor_step(&ctx));
    REQUIRE(ctx.line.tcs && peer.n_cmds == 4 && ctx.action.committed == 1);
    for (unsigned i = 0; i < 5; ++i) {
        REQUIRE(gpib_executor_step(&ctx));
        CHECK(ctx.line.ctrl.main == GPIB_C_CSBS && ctx.line.tcs);
        CHECK(!vbus_level(&bus, VBL_ATN) && vbus_level(&bus, VBL_DAV));
        CHECK(vbus_level(&bus, VBL_NRFD) && !vbus_level(&bus, VBL_NDAC));
    }
    if (cut != GPIB_C_CSBS) peer.stretch_dav = false;
    guard = 0;
    while (ctx.line.ctrl.main != cut && guard++ < 20) REQUIRE(gpib_executor_step(&ctx));
    REQUIRE(ctx.line.ctrl.main == cut);
    CHECK(!bus.dio_active[0] && peer.n_cmds == 4);
    if (event == C5_NORMAL) {
        peer.stretch_dav = false;
        while (gpib_executor_step(&ctx)) REQUIRE(++guard < 200);
        gpib_executor_account(&ctx);
        REQUIRE(gpib_result_peek(&ctx, t, &r) == GPIB_OK);
        CHECK(r.bytes_confirmed == 1 && r.stb == 0x54);
        done(&ctx, t, b, GPIB_TERM_COMPLETED);
        REQUIRE(peer.n_cmds == 6);
        CHECK(peer.cmds[4].raw == 0x19 && peer.cmds[5].raw == 0x5f);
    } else {
        if (event == C5_IFC) {
            vbus_attach_as(&bus, 3);
            vbus_assert(&bus, 3, VBL_IFC);
        } else if (event == C5_IRQ_IFC) {
            peer.base.poll_event = poll_ifc;
            pending_ifc = true;
        } else if (event == C5_OWN_IFC) {
            REQUIRE(gpib_interface_clear(&ctx) == GPIB_OK);
        } else if (event == C5_CANCEL) {
            REQUIRE(gpib_request_cancel(&ctx, t) == GPIB_OK);
        } else {
            ctx.action.deadline_us = peer.now_us;
        }
        REQUIRE(!gpib_executor_step(&ctx));
        gpib_executor_account(&ctx);
        REQUIRE(gpib_result_peek(&ctx, t, &r) == GPIB_OK);
        CHECK(r.bytes_confirmed == 1 && !r.last_byte_uncertain);
        done(&ctx, t, b, event == C5_CANCEL ? GPIB_TERM_CANCELED :
             event == C5_TIMEOUT ? GPIB_TERM_TIMEOUT : GPIB_TERM_IFC);
        if (!sc) {
            CHECK(!ctx.line.tcs && ctx.line.ctrl.main == GPIB_C_CIDS);
            CHECK(!vbus_level(&bus, VBL_ATN) && !bus.dio_active[0]);
            CHECK(gpib_take_control_sync(&ctx, &t, &b) == GPIB_NOT_CIC);
            if (event == C5_IFC) vbus_release(&bus, 3, VBL_IFC);
        } else {
            CHECK(ctx.line.tcs == (cut != GPIB_C_CAWS));
            CHECK(vbus_level(&bus, VBL_ATN) == (cut == GPIB_C_CSWS || cut == GPIB_C_CAWS));
            if (ctx.line.tcs) {
                CHECK(gpib_set_address(&ctx, (gpib_address_t){.primary = 7}) == GPIB_BUSY_RESOURCES);
                CHECK(gpib_take_control_sync(&ctx, &t, &b) == GPIB_BUSY_RESOURCES);
            }
            peer.stretch_dav = false;
            for (unsigned i = 0; i < 130; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
            CHECK(!ctx.line.tcs && ctx.line.ctrl.main == GPIB_C_CACS);
            CHECK(vbus_level(&bus, VBL_ATN) && !vbus_level(&bus, VBL_DAV));
        }
        CHECK(peer.n_cmds == 4); /* no SPD/UNT from a retired action */
    }
    CHECK(!peer.violations && !bus.conflicts && !peer.dr_overflow);
    stop(&ctx);
}

static void c5_stream(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    gpib_handle_t t, b, t2, b2;
    static oracle_peer_t peer;
    vbus_t bus;
    uint8_t bytes[] = {0x3f, 0x5f}, data[2] = {0};
    gpib_request_t read = {.kind = GPIB_REQ_READ, .address.primary = 6,
                           .rx_data = data, .rx_cap = 1};
    start(&ctx, NULL, true);
    CHECK(gpib_take_control_sync(&ctx, &t, &b) == GPIB_UNSUPPORTED);
    stop(&ctx);
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&peer, &bus, 0, 6);
    start(&ctx, &peer.base, true);
    for (unsigned i = 0; i < 130; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    oracle_arm_reply(&peer, bytes, 2, true);
    REQUIRE(gpib_submit(&ctx, &read, &t, &b) == GPIB_OK);
    for (unsigned i = 0; i < 20; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(ctx.line.rx_session_open && peer.tx_pos == 1 && peer.n_cmds == 3);
    CHECK(gpib_take_control_sync(&ctx, &t2, &b2) == GPIB_BUSY_RESOURCES);
    REQUIRE(gpib_result_ack(&ctx, b) == GPIB_OK);
    REQUIRE(gpib_submit_block(&ctx, t, data + 1, 1, &b) == GPIB_OK);
    done(&ctx, t, b, GPIB_TERM_COMPLETED);
    CHECK(!memcmp(data, bytes, 2) && peer.n_cmds == 3 && !ctx.line.tcs);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ah.state == GPIB_AH_ANRS && !vbus_level(&bus, VBL_ATN));
    REQUIRE(gpib_take_control_sync(&ctx, &t, &b) == GPIB_OK);
    REQUIRE(gpib_take_control_sync(&ctx, &t2, &b2) == GPIB_OK);
    done(&ctx, t, b, GPIB_TERM_COMPLETED);
    done(&ctx, t2, b2, GPIB_TERM_PHASE_INTERRUPTED);
    CHECK(ctx.line.ctrl.main == GPIB_C_CACS && vbus_level(&bus, VBL_ATN));
    CHECK(peer.n_cmds == 3 && !peer.violations && !bus.conflicts);
    stop(&ctx);
}

/* A READ can finish by count without EOI. Retiring the stream must
 * not retract DAC while the talker still has DAV asserted. */
static void c5_counted_read(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    static oracle_peer_t peer;
    vbus_t bus;
    gpib_handle_t t, b;
    uint8_t bytes[] = {0x09, 0x14}, data = 0;
    gpib_request_t read = {.kind = GPIB_REQ_READ, .address.primary = 6,
        .rx_data = &data, .rx_cap = 1, .rx_min_bytes = 1};
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&peer, &bus, 0, 6);
    start(&ctx, &peer.base, true);
    for (unsigned i = 0; i < 130; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    oracle_arm_reply(&peer, bytes, 2, true);
    peer.stretch_dav = true;
    REQUIRE(gpib_submit(&ctx, &read, &t, &b) == GPIB_OK);
    done(&ctx, t, b, GPIB_TERM_COMPLETED);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(!ctx.line.rx_session_open && data == 0x09 && peer.tx_pos == 0);
    CHECK(vbus_level(&bus, VBL_DAV) && vbus_level(&bus, VBL_NRFD));
    CHECK(!vbus_level(&bus, VBL_NDAC) && !vbus_level(&bus, VBL_ATN));
    REQUIRE(gpib_parallel_poll(&ctx, &t, &b) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CSBS && ctx.line.tcs);
    CHECK(!vbus_level(&bus, VBL_ATN) && !vbus_level(&bus, VBL_EOI));
    peer.stretch_dav = false;
    peer.freeze_clock = true;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(ctx.line.ctrl.main == GPIB_C_CSHS && peer.tx_pos == 1);
    /* Late DAV sample. The next clean sample starts a fresh T10. */
    vbus_attach_as(&bus, 3);
    vbus_drive_dio(&bus, 3, 0x14);
    vbus_assert(&bus, 3, VBL_DAV);
    peer.now_us += 9;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(!vbus_level(&bus, VBL_ATN) && vbus_level(&bus, VBL_NDAC));
    vbus_release(&bus, 3, VBL_DAV);
    vbus_release_dio(&bus, 3);
    peer.now_us += 9;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CSHS && !vbus_level(&bus, VBL_ATN));
    peer.now_us += 3;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CSWS && !vbus_level(&bus, VBL_EOI));
    /* Suppress the driver's ATN readback for one sample. */
    vbus_release(&bus, 0, VBL_ATN);
    peer.now_us += 9;
    REQUIRE(gpib_executor_step(&ctx));
    CHECK(ctx.line.ctrl.main == GPIB_C_CSWS && vbus_level(&bus, VBL_ATN));
    peer.now_us += 9;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CSWS && !vbus_level(&bus, VBL_EOI));
    peer.now_us += 2;
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.ctrl.main == GPIB_C_CPWS && vbus_level(&bus, VBL_EOI));
    peer.freeze_clock = false;
    done(&ctx, t, b, GPIB_TERM_COMPLETED);
    CHECK(peer.tx_pos == 1 && peer.n_cmds == 3 && !peer.violations);
    stop(&ctx);
}

void suite_controller(void) {
    c5_counted_read();
    c5_stream();
    c5_poll(C5_NORMAL, GPIB_C_CAWS);
    c5_poll(C5_OWN_IFC, GPIB_C_CSHS);
    const gpib_c_state_t cuts[] = {GPIB_C_CSBS, GPIB_C_CSHS, GPIB_C_CSWS, GPIB_C_CAWS};
    for (unsigned i = 0; i < sizeof(cuts)/sizeof(cuts[0]); ++i) {
        c5_poll(C5_CANCEL, cuts[i]);
        c5_poll(C5_TIMEOUT, cuts[i]);
        c5_poll(C5_IFC, cuts[i]);
        c5_poll(C5_IRQ_IFC, cuts[i]);
    }
    c5_wire(false, 500);
    c5_wire(true, UINT64_MAX - 1u);
    main_table();
    command_guards();
    takeover(0);
    takeover(UINT64_MAX - 1u);
    poll_return(11);
    poll_return(12);
    system_groups();
    reset_wire(0);
    reset_wire(1);
    reset_wire(2);
    pass_wire(false, false, false);
    pass_wire(true, false, false);
    pass_wire(false, true, false);
    pass_wire(true, true, false);
    pass_wire(false, false, true);
    ifc_gap();
    ownership(false);
    ownership(true);
    receive_control();
    takeover_wire();
    interrupt_command();
    raw_transfer();
}
