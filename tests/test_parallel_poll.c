#include "gpib/gpib.h"
#include "gpib/gpib_storage.h"
#include "mock_bus.h"
#include "mock_lines.h"
#include "oracle_peer.h"
#include "test_util.h"

/* Fig. 11, Tables 24-27 and 38. Expected values use wire octets,
 * independent of the production decoder and command constructors. */
static void pp_commands(void) {
    for (unsigned raw = 0; raw < 256; ++raw) {
        unsigned code = raw % 128;
        for (unsigned flags = 0; flags < 32; ++flags) {
            bool capable = (flags & 1u) != 0;
            bool valid = (flags & 2u) != 0;
            bool lads = (flags & 4u) != 0;
            bool window = capable && (flags & 8u);
            bool armed = capable && (flags & 16u);
            gpib_pp_t pp;
            gpib_pp_init(&pp, capable);
            CHECK(pp.state == GPIB_PP_PPIS && pp.cfg == GPIB_PP_PUCS);
            if (window) pp.cfg = GPIB_PP_PACS;
            if (armed) pp.state = GPIB_PP_PPSS;
            pp.dio_line = 5;
            pp.sense = true;
            gpib_pp_in_t in = { .atn = true, .lads = lads, .cmd_valid = valid,
                .cmd = gpib_decode_atn_byte((uint8_t)raw) };
            gpib_pp_out_t out;
            gpib_pp_step(&pp, &in, &out);
            bool save = valid && window && code >= 96 && code < 112;
            bool off = valid && (code == 0x15 || (window && code >= 112));
            if (capable && valid && code < 96)
                window = code == 5 && (window || lads);
            CHECK(pp.cfg == (window ? GPIB_PP_PACS : GPIB_PP_PUCS));
            CHECK(pp.state == (save || (armed && !off) ? GPIB_PP_PPSS : GPIB_PP_PPIS));
            CHECK(pp.dio_line == (save ? code % 8 : 5));
            CHECK(pp.sense == (!save || code >= 104));
            CHECK(out.config_changed == (save || (armed && off)));
            CHECK(!out.ppas_active && !out.drive_level);
        }
    }
}

static void pp_outputs(void) {
    for (unsigned line = 0; line < 8; ++line) {
        for (unsigned flags = 0; flags < 32; ++flags) {
            gpib_pp_t pp;
            gpib_pp_init(&pp, true);
            pp.sense = (flags & 1u) != 0;
            pp.dio_line = (uint8_t)line;
            pp.state = flags & 2u ? GPIB_PP_PPAS : GPIB_PP_PPSS;
            gpib_pp_in_t in = { .ist = (flags & 4u) != 0,
                .atn = (flags & 8u) != 0, .eoi = (flags & 16u) != 0 };
            gpib_pp_out_t out;
            gpib_pp_step(&pp, &in, &out);
            bool active = flags >= 24;
            CHECK(pp.state == (active ? GPIB_PP_PPAS : GPIB_PP_PPSS));
            CHECK(out.ppas_active == active && !out.config_changed);
            CHECK(out.drive_level == (active && in.ist == pp.sense));
            CHECK(!active || out.drive_line == line);
            CHECK(pp.ist == in.ist && pp.cfg == GPIB_PP_PUCS);
        }
    }
}

static void start(gpib_context_t *ctx, gpib_port_t *port, uint8_t addr, bool sc) {
    gpib_init_params_t ip = { .port = port, .system_controller = sc,
        .pp_capable = !sc, .own_address.primary = addr };
    REQUIRE(gpib_init(ctx, &ip) == GPIB_OK);
    REQUIRE(gpib_start(ctx) == GPIB_OK);
}

static void stop(gpib_context_t *ctx) {
    REQUIRE(gpib_request_shutdown(ctx) == GPIB_OK);
    REQUIRE(gpib_process(ctx) == GPIB_OK);
    CHECK(gpib_deinit(ctx) == GPIB_OK);
}

typedef struct {
    gpib_context_t *ctrl;
    gpib_context_t *first;
    gpib_context_t *second;
    gpib_handle_t t, b;
} fixture_t;

static void tick(fixture_t *f) {
    REQUIRE(gpib_process(f->ctrl) == GPIB_OK);
    if (f->first) REQUIRE(gpib_process(f->first) == GPIB_OK);
    if (f->second) REQUIRE(gpib_process(f->second) == GPIB_OK);
}

static void complete(fixture_t *f, int expected) {
    gpib_result_t r;
    unsigned guard = 0;
    while (gpib_result_peek(f->ctrl, f->t, &r) != GPIB_OK && guard++ < 500)
        tick(f);
    REQUIRE(guard < 500 && r.reason == GPIB_TERM_COMPLETED);
    if (expected >= 0) {
        CHECK(r.stb == expected);
        REQUIRE(gpib_result_peek(f->ctrl, f->b, &r) == GPIB_OK);
        CHECK(r.stb == expected);
    }
    REQUIRE(gpib_result_ack(f->ctrl, f->b) == GPIB_OK);
    REQUIRE(gpib_result_ack(f->ctrl, f->t) == GPIB_OK);
}

static void send_bytes(fixture_t *f, const uint8_t *bytes, size_t count) {
    REQUIRE(gpib_send_commands(f->ctrl, bytes, count, &f->t, &f->b) == GPIB_OK);
    complete(f, -1);
}

static void poll_byte(fixture_t *f, uint8_t value) {
    REQUIRE(gpib_parallel_poll(f->ctrl, &f->t, &f->b) == GPIB_OK);
    complete(f, value);
}

/* Table 39. Stop time, advance to T6-1, change the answer and then
 * reach exactly T6. Neither an early read nor a cached PPR is valid. */
static void pp_time(fixture_t *f, oracle_peer_t *peer) {
    gpib_result_t r;
    size_t before = peer->dr_n;
    peer->freeze_clock = true;
    REQUIRE(gpib_parallel_poll(f->ctrl, &f->t, &f->b) == GPIB_OK);
    for (unsigned i = 0; i < 16; ++i) tick(f);
    REQUIRE(gpib_result_peek(f->ctrl, f->t, &r) == GPIB_NO_RESULT);
    REQUIRE(peer->dr_n > before);
    peer->now_us += GPIB_CFG_T6_SETTLE_US - 1u;
    tick(f);
    REQUIRE(gpib_result_peek(f->ctrl, f->t, &r) == GPIB_NO_RESULT);
    for (size_t i = before; i < peer->dr_n; ++i)
        CHECK(peer->dr_journal[i].atn && peer->dr_journal[i].eoi &&
              !peer->dr_journal[i].dav);
    CHECK(peer->bus->pp_active[peer->self_id]);
    oracle_set_pp(peer, true, false);
    ++peer->now_us;
    complete(f, 0);
    CHECK(!vbus_level(peer->bus, VBL_EOI));
    CHECK(!peer->dr_overflow && !peer->trace_overflow);

    /* A permanently stopped clock must end in a fault, never success. */
    peer->trace_enabled = false;
    REQUIRE(gpib_parallel_poll(f->ctrl, &f->t, &f->b) == GPIB_OK);
    unsigned guard = 0;
    while (gpib_result_peek(f->ctrl, f->t, &r) == GPIB_NO_RESULT &&
           guard++ < 100100u) {
        if (gpib_process(f->ctrl) != GPIB_OK) break;
    }
    REQUIRE(gpib_result_peek(f->ctrl, f->t, &r) == GPIB_OK);
    CHECK(r.reason == GPIB_TERM_FAULT && !vbus_level(peer->bus, VBL_EOI));
    CHECK(gpib_result_ack(f->ctrl, f->b) == GPIB_OK);
    CHECK(gpib_result_ack(f->ctrl, f->t) == GPIB_OK);
    peer->freeze_clock = false;
    peer->trace_enabled = true;
    oracle_set_pp(peer, true, true);
    poll_byte(f, 0x80);
}

/* Both peers must give the same answers even though only one uses proto.c. */
static void pp_peer(bool independent) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctrl);
    static oracle_peer_t peer;
    vbus_t bus;
    mock_line_port_t port;
    fixture_t f = { .ctrl = &ctrl };
    if (independent) {
        vbus_init(&bus);
        vbus_attach_as(&bus, 0);
        oracle_init(&peer, &bus, 0, 6);
        oracle_set_pp(&peer, false, true);
        start(&ctrl, &peer.base, 5, true);
    } else {
        mock_lines_init(&port);
        port.ins.pp_ist = true;
        start(&ctrl, &port.base, 5, true);
    }
    CHECK(gpib_ppoll_configure(&ctrl, 31, 1, 0, &f.t, &f.b) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_ppoll_configure(&ctrl, 6, 2, 0, &f.t, &f.b) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_ppoll_configure(&ctrl, 6, 0, 8, &f.t, &f.b) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_pp_set_ist(&ctrl, true) == GPIB_UNSUPPORTED);
    send_bytes(&f, (uint8_t[]){ 0x26, 5, 0x69 }, 3);
    poll_byte(&f, 0); /* PP0 */
    if (independent) oracle_set_pp(&peer, true, true);
    else port.ins.pp.capable = true;
    send_bytes(&f, (uint8_t[]){ 0x26, 5, 0x68, 0x6f }, 4);
    poll_byte(&f, 0x80);
    REQUIRE(gpib_interface_clear(&ctrl) == GPIB_OK);
    for (unsigned i = 0; i < GPIB_CFG_T8_STRICT_US + 12u; ++i) tick(&f);
    poll_byte(&f, 0x80);
    /* PPC without LADS cannot close an already open PACS after IFC. */
    send_bytes(&f, (uint8_t[]){ 5, 0x6a }, 2);
    poll_byte(&f, 4);
    const uint8_t close[] = { 0x14, 0x18, 0x19, 0x00, 0x3f };
    for (unsigned i = 0; i < sizeof(close); ++i) {
        send_bytes(&f, (uint8_t[]){ 0x26, 5, 0x6a, close[i], 0x7f }, 5);
        poll_byte(&f, 4);
    }
    send_bytes(&f, (uint8_t[]){ 0x26, 5, 0x7f, 0x60 }, 4);
    poll_byte(&f, 0);
    send_bytes(&f, (uint8_t[]){ 0x68 }, 1);
    poll_byte(&f, 1);
    send_bytes(&f, (uint8_t[]){ 0x3f, 0x15, 0x6f }, 3);
    poll_byte(&f, 0);
    if (independent) {
        CHECK(peer.violations == 0 && !peer.pp_window && !peer.pp_configured);
        REQUIRE(gpib_set_address(&ctrl, (gpib_address_t){ 5, 3, true }) == GPIB_OK);
        size_t pos = peer.n_cmds;
        REQUIRE(gpib_ppoll_configure(&ctrl, 6, 1, 7, &f.t, &f.b) == GPIB_OK);
        complete(&f, -1);
        const uint8_t wire[] = { 0x45, 0x63, 0x3f, 0x26, 5, 0x6f };
        REQUIRE(pos + sizeof(wire) <= ORACLE_CMD_LOG_MAX);
        CHECK(peer.n_cmds == pos + sizeof(wire));
        for (size_t i = 0; i < sizeof(wire); ++i)
            CHECK(peer.cmds[pos + i].raw == wire[i]);
        poll_byte(&f, 0x80);
        pp_time(&f, &peer);
        CHECK(peer.violations == 0);
    } else CHECK(port.own_bus.conflicts == 0);
    stop(&ctrl);
}

/* One controller and two real PP1 instances, including a shared PPR. */
static void pp_bus(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(a);
    GPIB_CONTEXT_STORAGE_DEFINE(b);
    GPIB_CONTEXT_STORAGE_DEFINE(c);
    shared_bus_t bus;
    bus_port_t pa, pb, pc;
    shared_bus_init(&bus);
    bus_port_init(&pa, &bus, 0);
    bus_port_init(&pb, &bus, 1);
    bus_port_init(&pc, &bus, 2);
    start(&a, &pa.base, 1, true);
    start(&b, &pb.base, 2, false);
    start(&c, &pc.base, 3, false);
    fixture_t f = { .ctrl = &a, .first = &b, .second = &c };
    REQUIRE(gpib_pp_set_ist(&c, true) == GPIB_OK);
    REQUIRE(gpib_ppoll_configure(&a, 2, 0, 0, &f.t, &f.b) == GPIB_OK);
    complete(&f, -1);
    REQUIRE(gpib_ppoll_configure(&a, 3, 1, 7, &f.t, &f.b) == GPIB_OK);
    complete(&f, -1);
    poll_byte(&f, 0x81);
    CHECK(!bus.bus.pp_active[1] && !bus.bus.pp_active[2]);
    CHECK(bus.bus.conflicts == 0);
    send_bytes(&f, (uint8_t[]){ 0x68 }, 1); /* C still in PACS */
    poll_byte(&f, 1);
    REQUIRE(gpib_pp_set_ist(&b, true) == GPIB_OK);
    poll_byte(&f, 1);
    REQUIRE(gpib_pp_set_ist(&b, false) == GPIB_OK);
    send_bytes(&f, (uint8_t[]){ 0x70 }, 1); /* disable C only */
    CHECK(c.pp.state == GPIB_PP_PPIS && b.pp.state == GPIB_PP_PPSS);
    poll_byte(&f, 1);
    REQUIRE(gpib_ppoll_unconfigure(&a, &f.t, &f.b) == GPIB_OK);
    complete(&f, -1);
    poll_byte(&f, 0);
    CHECK(bus.bus.conflicts == 0);
    stop(&c);
    stop(&b);
    stop(&a);
}

void suite_parallel_poll(void) {
    pp_commands();
    pp_outputs();
    pp_peer(false);
    pp_peer(true);
    pp_bus();
}
