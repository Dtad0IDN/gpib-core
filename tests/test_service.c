#include "gpib/gpib.h"
#include "gpib/gpib_storage.h"
#include "mock_lines.h"
#include "oracle_peer.h"
#include "test_util.h"

/* IEEE 488.1-1987 Fig. 9. Columns are 2*SPAS + rsv. */
static void sr_table(void) {
    static const gpib_sr_state_t states[] = {
        GPIB_SR_NPRS, GPIB_SR_SRQS, GPIB_SR_APRS
    };
    static const gpib_sr_state_t next[3][4] = {
        { GPIB_SR_NPRS, GPIB_SR_SRQS, GPIB_SR_NPRS, GPIB_SR_NPRS },
        { GPIB_SR_NPRS, GPIB_SR_SRQS, GPIB_SR_APRS, GPIB_SR_APRS },
        { GPIB_SR_NPRS, GPIB_SR_APRS, GPIB_SR_APRS, GPIB_SR_APRS }
    };
    gpib_sr_t sr;
    gpib_sr_init(&sr);
    CHECK(sr.state == GPIB_SR_NPRS);
    for (unsigned i = 0; i < 3; ++i) {
        for (unsigned col = 0; col < 4; ++col) {
            gpib_sr_in_t in = { .spas = col >= 2, .rsv = (col & 1u) != 0 };
            gpib_sr_out_t out;
            sr.state = states[i];
            gpib_sr_step(&sr, &in, &out);
            CHECK(sr.state == next[i][col]);
            CHECK(out.srq_asserted == (next[i][col] == GPIB_SR_SRQS));
            CHECK(out.rqs == (next[i][col] == GPIB_SR_APRS));
        }
    }
}

/* Fig. 10. Only the two public states exist in RL2. Priority of a
 * sampled REN release over a simultaneous command is a local choice. */
static void rl_table(void) {
    static const gpib_rl_state_t states[] = {
        GPIB_RL_LOCS, GPIB_RL_REMS, GPIB_RL_LWLS, GPIB_RL_RWLS
    };
    static const uint8_t bytes[] = { 0x25, 0x01, 0x11, 0x14 };
    for (unsigned profile = 0; profile < 2; ++profile) {
        gpib_rl_t rl;
        gpib_rl_init(&rl, profile != 0);
        CHECK(rl.state == GPIB_RL_LOCS && rl.lockout_capable == (profile != 0));
        for (unsigned s = 0; s < (profile ? 4u : 2u); ++s) {
            for (unsigned k = 0; k < sizeof(bytes); ++k) {
                for (unsigned mask = 0; mask < 16; ++mask) {
                    gpib_rl_in_t in = { 0 };
                    gpib_rl_out_t out;
                    rl.state = states[s];
                    in.ren = (mask & 1u) != 0;
                    in.rtl = (mask & 2u) != 0;
                    in.cmd_valid = (mask & 4u) != 0;
                    in.lads = (mask & 8u) != 0;
                    in.cmd = gpib_decode_atn_byte(bytes[k]);
                    /* Independent representation: remote and lockout bits.
                     * RL2 ties rtl false even for an inconsistent caller. */
                    bool lock = s >= 2;
                    bool remote = (s & 1u) != 0;
                    if (profile && k == 2 && in.cmd_valid) lock = true;
                    if (k == 0 && in.lads && in.cmd_valid) remote = true;
                    if (k == 1 && in.lads && in.cmd_valid) remote = false;
                    if (profile && !lock && in.rtl) remote = false;
                    unsigned n = in.ren ? (2u * lock + remote) : 0;
                    gpib_rl_step(&rl, &in, &out);
                    CHECK(rl.state == states[n]);
                    CHECK(out.entered == states[n]);
                    CHECK(out.changed == (s != n));
                }
            }
        }
    }
}

static void clear_trigger_table(void) {
    /* Four cases: no command, DCL, SDC, GET. */
    for (unsigned mask = 0; mask < 64; ++mask) {
        unsigned cmd = mask & 3u;
        bool active = (mask & 4u) != 0;
        bool selected = (mask & 8u) != 0;
        bool acds = (mask & 16u) != 0;
        bool dc1 = (mask & 32u) != 0;
        gpib_dc_t dc;
        gpib_dt_t dt;
        gpib_dc_in_t ci = { .lads = selected, .acds = acds,
                            .dcl = cmd == 1, .sdc = cmd == 2 };
        gpib_dt_in_t ti = { .lads = selected, .acds = acds, .get = cmd == 3 };
        gpib_dc_out_t co;
        gpib_dt_out_t to;
        gpib_dc_init(&dc, dc1);
        gpib_dt_init(&dt);
        CHECK(dc.state == GPIB_DC_DCIS && dt.state == GPIB_DT_DTIS);
        if (active) {
            dc.state = GPIB_DC_DCAS;
            dt.state = GPIB_DT_DTAS;
        }
        bool clear = acds && (cmd == 1 || (dc1 && selected && cmd == 2));
        bool trigger = acds && selected && cmd == 3;
        gpib_dc_step(&dc, &ci, &co);
        gpib_dt_step(&dt, &ti, &to);
        CHECK(dc.state == (clear ? GPIB_DC_DCAS : GPIB_DC_DCIS));
        CHECK(dt.state == (trigger ? GPIB_DT_DTAS : GPIB_DT_DTIS));
        CHECK(co.clear_pulse == (clear && !active));
        CHECK(to.trigger_pulse == (trigger && !active));
    }
}

/* Independent peer. SRQ must already be released during the first
 * valid STB. A caller-supplied B6 cannot manufacture a request. */
static void poll_wire(bool request) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    vbus_t bus;
    oracle_peer_t peer;
    gpib_init_params_t ip = { 0 };
    gpib_handle_t t = { 0 }, b = { 0 };
    gpib_result_t res;
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&peer, &bus, 0, 6);
    ip.own_address.primary = 5;
    ip.system_controller = true;
    ip.port = &peer.base;
    REQUIRE(gpib_init(&ctx, &ip) == GPIB_OK);
    REQUIRE(gpib_start(&ctx) == GPIB_OK);
    oracle_set_stb(&peer, 0x52, request);
    for (unsigned i = 0; i < 140; ++i)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(vbus_level(&bus, VBL_SRQ) == request);
    REQUIRE(gpib_serial_poll(&ctx, 6, &t, &b) == GPIB_OK);
    unsigned guard = 0;
    while (gpib_result_peek(&ctx, t, &res) != GPIB_OK && guard++ < 1000)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(guard < 1000 && res.reason == GPIB_TERM_COMPLETED);
    uint8_t expected = request ? 0x52 : 0x12;
    CHECK(res.stb == expected);
    bool saw_data = false;
    for (size_t i = 0; i < peer.trace_len; ++i) {
        if (!peer.trace[i].atn && peer.trace[i].dav) {
            saw_data = true;
            CHECK(!peer.trace[i].srq);
            CHECK(peer.trace[i].dio == expected);
        }
    }
    CHECK(saw_data && peer.violations == 0 && !peer.trace_overflow);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

static void shared_srq(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_line_port_t port;
    gpib_init_params_t ip = { 0 };
    mock_lines_init(&port);
    mock_lines_add_second(&port, 7);
    ip.system_controller = true;
    ip.own_address.primary = 5;
    ip.port = &port.base;
    REQUIRE(gpib_init(&ctx, &ip) == GPIB_OK);
    REQUIRE(gpib_start(&ctx) == GPIB_OK);
    mock_lines_set_stb(&port, 0x41, false);
    mock_lines_set_stb_second(&port, 0x02, true);
    for (unsigned i = 0; i < 140; ++i)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(vbus_level(port.ins.bus, VBL_SRQ));
    REQUIRE(gpib_interface_clear(&ctx) == GPIB_OK);
    for (unsigned i = 0; i < 140; ++i) {
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
        CHECK(vbus_level(port.ins.bus, VBL_SRQ));
    }
    for (unsigned i = 0; i < 2; ++i) {
        gpib_handle_t t = { 0 }, b = { 0 };
        gpib_result_t res;
        REQUIRE(gpib_serial_poll(&ctx, (uint8_t)(6 + i), &t, &b) == GPIB_OK);
        unsigned guard = 0;
        while (gpib_result_peek(&ctx, t, &res) != GPIB_OK && guard++ < 1000)
            REQUIRE(gpib_process(&ctx) == GPIB_OK);
        REQUIRE(guard < 1000 && res.reason == GPIB_TERM_COMPLETED);
        CHECK(res.stb == (i ? 0x42 : 0x01));
        CHECK(vbus_level(port.ins.bus, VBL_SRQ) == (i == 0));
        CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
        CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    }
    /* Send GET to 6, SDC to 6, add 7, GET both, DCL everyone. */
    static const uint8_t group[] = { 0x3f, 0x26, 0x08, 0x04, 0x27, 0x08, 0x3f, 0x14 };
    gpib_handle_t tg = { 0 }, bg = { 0 };
    gpib_result_t group_res;
    REQUIRE(gpib_send_commands(&ctx, group, sizeof(group), &tg, &bg) == GPIB_OK);
    unsigned limit = 0;
    while (gpib_result_peek(&ctx, tg, &group_res) != GPIB_OK && limit++ < 1000)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(limit < 1000 && group_res.reason == GPIB_TERM_COMPLETED);
    CHECK(port.ins.dt_triggers == 2 && port.ins2.dt_triggers == 1);
    CHECK(port.ins.dc_clears == 2 && port.ins2.dc_clears == 1);
    CHECK(gpib_result_ack(&ctx, bg) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, tg) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

void suite_service(void) {
    sr_table();
    rl_table();
    clear_trigger_table();
    poll_wire(false);
    poll_wire(true);
    shared_srq();
}
