#include <string.h>

#include "gpib/gpib.h"
#include "gpib/gpib_storage.h"
#include "oracle_peer.h"
#include "test_util.h"

/* IEEE 488.1-1987, 2.5/2.6. Expected results come from wire values,
 * independently of the decoder and the state names used by the port. */
static void command_matrix(void) {
    for (unsigned mode = 0; mode < 16; ++mode) {
        bool ext = (mode & 1u) != 0;
        bool cross = (mode & 2u) != 0;
        bool was_t = (mode & 4u) != 0;
        bool was_l = (mode & 8u) != 0;
        for (unsigned arm = 0; arm < (ext ? 3u : 1u); ++arm) {
            for (unsigned raw = 0; raw < 256; ++raw) {
                unsigned c = raw & 127u;
                bool scg = c >= 96;
                bool mta = c == 0x45;
                bool mla = c == 0x25;
                bool ota = c >= 64 && c < 96 && !mta;
                bool msa = c == 0x63;
                bool ta = ext ? arm == 1 && msa : mta;
                bool la = ext ? arm == 2 && msa : mla;
                bool off_t = ota || (arm == 1 && scg && !msa) ||
                             (cross && la);
                bool off_l = c == 0x3f || (cross && ta);
                gpib_talker_t t;
                gpib_listener_t l;
                gpib_t_in_t ti = { 0 };
                gpib_l_in_t li = { 0 };
                gpib_t_out_t to;
                gpib_l_out_t lo;
                gpib_talker_init_ex(&t, 5, true, cross, ext, 3);
                gpib_listener_init_ex(&l, 5, cross, ext, 3);
                if (was_t) t.state = GPIB_T_TADS;
                if (was_l) l.state = GPIB_L_LADS;
                if (arm == 1) t.sec = GPIB_T_TPAS;
                if (arm == 2) l.sec = GPIB_L_LPAS;
                ti.lpas = arm == 2;
                li.tpas = arm == 1;
                ti.atn = li.atn = ti.cmd_valid = li.cmd_valid = true;
                ti.cmd = li.cmd = gpib_decode_atn_byte((uint8_t)raw);
                gpib_talker_step(&t, &ti, &to);
                gpib_listener_step(&l, &li, &lo);
                bool active_t = was_t ? !off_t : ta;
                bool active_l = was_l ? !off_l : la;
                CHECK(t.state == (active_t ? GPIB_T_TADS : GPIB_T_TIDS));
                CHECK(l.state == (active_l ? GPIB_L_LADS : GPIB_L_LIDS));
                CHECK(to.talk_addressed == (!was_t && ta));
                CHECK(to.talk_released == (was_t && off_t));
                CHECK(lo.listen_addressed == (!was_l && la));
                CHECK(lo.listen_released == (was_l && off_l));
                CHECK((t.sec == GPIB_T_TPAS) == (ext && (scg ? arm == 1 : mta)));
                CHECK((l.sec == GPIB_L_LPAS) == (ext && (scg ? arm == 2 : mla)));
                CHECK(t.sp == (c == 0x18 ? GPIB_T_SPMS : GPIB_T_SPIS));
                CHECK(!to.entered_spas);
            }
        }
    }
}

static void local_and_poll(void) {
    gpib_talker_t t;
    gpib_listener_t l;
    gpib_t_in_t ti = { 0 };
    gpib_l_in_t li = { 0 };
    gpib_t_out_t to;
    gpib_l_out_t lo;
    gpib_talker_init_ex(&t, 0, true, true, true, 30);
    gpib_listener_init_ex(&l, 30, true, true, 0);
    CHECK(t.state == GPIB_T_TIDS && t.sec == GPIB_T_TPIS && t.sp == GPIB_T_SPIS);
    CHECK(l.state == GPIB_L_LIDS && l.sec == GPIB_L_LPIS);
    ti.atn = li.atn = true;
    ti.cmd = gpib_decode_atn_byte(0x40);
    li.cmd = gpib_decode_atn_byte(0x3e);
    gpib_talker_step(&t, &ti, &to);
    gpib_listener_step(&l, &li, &lo);
    CHECK(t.sec == GPIB_T_TPIS && l.sec == GPIB_L_LPIS); /* no ACDS */
    ti.cmd_valid = li.cmd_valid = true;
    gpib_talker_step(&t, &ti, &to);
    gpib_listener_step(&l, &li, &lo);
    CHECK(t.sec == GPIB_T_TPAS && l.sec == GPIB_L_LPAS);
    ti.cmd_valid = li.cmd_valid = false;
    ti.ton = li.lon = ti.ifc = li.ifc = true;
    gpib_talker_step(&t, &ti, &to);
    gpib_listener_step(&l, &li, &lo);
    CHECK(!to.talk_addressed && !lo.listen_addressed);
    CHECK(t.sec == GPIB_T_TPAS && l.sec == GPIB_L_LPAS);
    ti.ton = li.lon = ti.ifc = li.ifc = false;
    ti.cmd = gpib_decode_atn_byte(0x7e);
    li.cmd = gpib_decode_atn_byte(0x60);
    ti.cmd_valid = li.cmd_valid = true;
    gpib_talker_step(&t, &ti, &to);
    gpib_listener_step(&l, &li, &lo);
    CHECK(to.talk_addressed && lo.listen_addressed);
    ti.cmd = gpib_decode_atn_byte(0x18);
    gpib_talker_step(&t, &ti, &to);
    CHECK(t.sp == GPIB_T_SPMS && t.state == GPIB_T_TADS);
    ti.atn = li.atn = ti.cmd_valid = li.cmd_valid = false;
    gpib_talker_step(&t, &ti, &to);
    gpib_listener_step(&l, &li, &lo);
    CHECK(t.state == GPIB_T_SPAS && to.entered_spas);
    CHECK(l.state == GPIB_L_LACS);
    gpib_talker_step(&t, &ti, &to);
    CHECK(!to.entered_spas && t.state == GPIB_T_SPAS);
    ti.atn = li.atn = true;
    gpib_talker_step(&t, &ti, &to);
    gpib_listener_step(&l, &li, &lo);
    CHECK(t.state == GPIB_T_TADS && t.sp == GPIB_T_SPMS);
    CHECK(l.state == GPIB_L_LADS);
    ti.cmd_valid = true;
    ti.cmd = gpib_decode_atn_byte(0x99);
    gpib_talker_step(&t, &ti, &to);
    CHECK(t.sp == GPIB_T_SPIS && t.state == GPIB_T_TADS);
    ti.cmd_valid = ti.atn = li.atn = false;
    gpib_talker_step(&t, &ti, &to);
    gpib_listener_step(&l, &li, &lo);
    CHECK(t.state == GPIB_T_TACS && l.state == GPIB_L_LACS);
    ti.ifc = li.ifc = true;
    gpib_talker_step(&t, &ti, &to);
    gpib_listener_step(&l, &li, &lo);
    CHECK(to.talk_released && lo.listen_released);
    CHECK(t.state == GPIB_T_TIDS && l.state == GPIB_L_LIDS);
    ti.ifc = li.ifc = false;
    ti.ton = li.ltn = ti.atn = li.atn = true;
    gpib_talker_step(&t, &ti, &to);
    gpib_listener_step(&l, &li, &lo);
    CHECK(to.talk_addressed && !lo.listen_addressed);
    li.cacs = true;
    gpib_listener_step(&l, &li, &lo);
    CHECK(lo.listen_addressed);
    li.ltn = li.cacs = false;
    li.lun = true;
    gpib_listener_step(&l, &li, &lo);
    CHECK(!lo.listen_released);
    li.cacs = true;
    gpib_listener_step(&l, &li, &lo);
    CHECK(lo.listen_released);
    li.cacs = li.lun = false;
    li.lon = true;
    gpib_listener_step(&l, &li, &lo);
    CHECK(lo.listen_addressed);
    gpib_talker_init(&t, 5, false, false);
    ti.cmd = gpib_decode_atn_byte(0x18);
    ti.cmd_valid = true;
    gpib_talker_step(&t, &ti, &to);
    CHECK(t.sp == GPIB_T_SPIS);
    ti.ton = ti.cmd_valid = ti.atn = false;
    gpib_talker_step(&t, &ti, &to);
    CHECK(t.state == GPIB_T_TACS && !to.entered_spas);
}

/* Address the oracle first, then another listener. Only address 6 is
 * physically attached. The first listener must still acknowledge data. */
static void multicast(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    vbus_t bus;
    oracle_peer_t peer;
    gpib_init_params_t ip = { 0 };
    gpib_request_t req = { 0 };
    gpib_handle_t t = { 0 }, b = { 0 };
    gpib_result_t res;
    gpib_address_t targets[] = { { 6, 0, false }, { 7, 4, true } };
    static const uint8_t data[] = { 0x00, 0x3f, 0x5f, 0xff };
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&peer, &bus, 0, 6);
    ip.system_controller = true;
    ip.own_address = (gpib_address_t){ 5, 3, true };
    ip.port = &peer.base;
    REQUIRE(gpib_init(&ctx, &ip) == GPIB_OK);
    REQUIRE(gpib_start(&ctx) == GPIB_OK);
    req.kind = GPIB_REQ_WRITE_MANY;
    req.listeners = targets;
    req.listener_count = 2;
    req.tx_data = data;
    req.tx_len = sizeof(data);
    REQUIRE(gpib_submit(&ctx, &req, &t, &b) == GPIB_OK);
    unsigned guard = 0;
    while (gpib_result_peek(&ctx, t, &res) != GPIB_OK && guard++ < 2000)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(guard < 2000);
    CHECK(res.reason == GPIB_TERM_COMPLETED);
    static const uint8_t cmds[] = { 0x45, 0x63, 0x3f, 0x26, 0x27, 0x64 };
    REQUIRE(peer.n_cmds == sizeof(cmds));
    for (size_t i = 0; i < sizeof(cmds); ++i)
        CHECK(peer.cmds[i].raw == cmds[i]);
    CHECK(peer.listen && !peer.talk && peer.violations == 0);
    CHECK(peer.rx_len == sizeof(data) && !memcmp(data, peer.rx, sizeof(data)));
    CHECK(ctx.line.addr.tads && !ctx.line.addr.lads);
    CHECK(ctx.line.tk.state == GPIB_T_TACS);
    REQUIRE(gpib_interface_clear(&ctx) == GPIB_OK);
    /* Observe the SC's own IFC request before it reads back from the
     * bus. Later IFC samples could otherwise hide a missed transition. */
    unsigned ticks = 0;
    while (!ctx.line.sc_ifc && ticks++ < 150)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(ctx.line.sc_ifc);
    CHECK(!ctx.line.addr.tads && ctx.line.tk.state == GPIB_T_TIDS);
    while (ticks++ < 150)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(!ctx.line.sc_ifc && !ctx.line.addr.tads);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

/* Capture controller-generated secondary addresses, including the local
 * listener. The oracle is primary-only, so only the command log proves
 * target SAD emission. Device-side selection is exercised in test_devmode. */
static void controller_pairs(gpib_request_kind_t kind) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    vbus_t bus;
    oracle_peer_t peer;
    gpib_init_params_t ip = { 0 };
    gpib_request_t req = { 0 };
    gpib_handle_t t = { 0 }, b = { 0 };
    gpib_result_t res;
    static const uint8_t reply[] = { 0x3f, 0x5f, 0x63 };
    uint8_t receive[sizeof(reply)] = { 0 };
    static const uint8_t read_seq[] = { 0x3f, 0x25, 0x63, 0x46, 0x7e };
    static const uint8_t poll_seq[] = {
        0x3f, 0x25, 0x63, 0x18, 0x46, 0x7e, 0x19, 0x5f
    };
    static const uint8_t tct_seq[] = { 0x46, 0x7e, 0x09 };
    const uint8_t *expected = tct_seq;
    size_t count = sizeof(tct_seq);
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&peer, &bus, 0, 6);
    ip.system_controller = true;
    ip.own_address = (gpib_address_t){ 5, 3, true };
    ip.port = &peer.base;
    REQUIRE(gpib_init(&ctx, &ip) == GPIB_OK);
    REQUIRE(gpib_start(&ctx) == GPIB_OK);
    req.kind = kind;
    req.address = (gpib_address_t){ 6, 30, true };
    if (kind == GPIB_REQ_READ) {
        expected = read_seq;
        count = sizeof(read_seq);
        oracle_arm_reply(&peer, reply, sizeof(reply), true);
        req.rx_data = receive;
        req.rx_cap = sizeof(receive);
    } else if (kind == GPIB_REQ_SPOLL) {
        expected = poll_seq;
        count = sizeof(poll_seq);
        oracle_set_stb(&peer, 0x02, true);
    }
    REQUIRE(gpib_submit(&ctx, &req, &t, &b) == GPIB_OK);
    unsigned guard = 0;
    while (gpib_result_peek(&ctx, t, &res) != GPIB_OK && guard++ < 2000)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(guard < 2000 && res.reason == GPIB_TERM_COMPLETED);
    REQUIRE(peer.n_cmds == count);
    for (size_t i = 0; i < count; ++i)
        CHECK(peer.cmds[i].raw == expected[i]);
    CHECK(peer.violations == 0 && !peer.trace_overflow);
    CHECK(ctx.line.addr.lads == (kind != GPIB_REQ_TCT));
    if (kind == GPIB_REQ_READ) {
        CHECK(ctx.line.ln.state == GPIB_L_LACS);
        CHECK(res.bytes_confirmed == sizeof(reply));
        CHECK(!memcmp(reply, receive, sizeof(reply)));
    } else if (kind == GPIB_REQ_SPOLL) {
        CHECK(res.stb == 0x42 && ctx.line.tk.sp == GPIB_T_SPIS);
    }
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

static void ifc_states(void) {
    static const gpib_t_state_t ts[] = {
        GPIB_T_TIDS, GPIB_T_TADS, GPIB_T_TACS, GPIB_T_SPAS
    };
    static const gpib_l_state_t ls[] = {
        GPIB_L_LIDS, GPIB_L_LADS, GPIB_L_LACS
    };
    for (size_t i = 0; i < sizeof(ts) / sizeof(ts[0]); ++i) {
        gpib_talker_t t;
        gpib_t_in_t ti = { 0 };
        gpib_t_out_t to;
        gpib_talker_init(&t, 5, true, true);
        t.state = ts[i];
        t.sp = GPIB_T_SPMS;
        ti.atn = ti.ifc = true;
        gpib_talker_step(&t, &ti, &to);
        CHECK(t.state == GPIB_T_TIDS && t.sp == GPIB_T_SPIS);
        CHECK(to.talk_released == (i != 0));
        CHECK(!to.talk_addressed && !to.entered_spas);
        ti.cmd_valid = true;
        ti.cmd = gpib_decode_atn_byte(0x18);
        gpib_talker_step(&t, &ti, &to);
        CHECK(t.sp == GPIB_T_SPIS && !to.talk_released);
    }
    for (size_t i = 0; i < sizeof(ls) / sizeof(ls[0]); ++i) {
        gpib_listener_t l;
        gpib_l_in_t li = { 0 };
        gpib_l_out_t lo;
        gpib_listener_init(&l, 5, true);
        l.state = ls[i];
        li.atn = li.ifc = true;
        gpib_listener_step(&l, &li, &lo);
        CHECK(l.state == GPIB_L_LIDS && !lo.listen_addressed);
        CHECK(lo.listen_released == (i != 0));
    }
}

void suite_addressing(void) {
    ifc_states();
    command_matrix();
    local_and_poll();
    multicast();
    controller_pairs(GPIB_REQ_READ);
    controller_pairs(GPIB_REQ_SPOLL);
    controller_pairs(GPIB_REQ_TCT);
}
