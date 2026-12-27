#include <string.h>
#include "gpib/gpib.h"
#include "gpib/gpib_storage.h"
#include "oracle_peer.h"
#include "test_util.h"

/* IEEE 488.2-1992 Table 14-2. Literal traces are independent of the
 * encoder. Own PAD=5, optionally SAD=0. The independent peer has PAD=6. */
GPIB_CONTEXT_STORAGE_DEFINE(dut);
static oracle_peer_t peer;
static vbus_t bus;
static const gpib_address_t targets[] = { {6, 0, false}, {30, 30, true} };

static void pump(unsigned n) {
    for (unsigned i = 0; i < n; ++i) REQUIRE(gpib_process(&dut) == GPIB_OK);
}

static void start(bool extended) {
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&peer, &bus, 0, 6);
    gpib_init_params_t ip = { .port = &peer.base, .system_controller = true,
        .own_address = {5, 0, extended} };
    REQUIRE(gpib_init(&dut, &ip) == GPIB_OK);
    REQUIRE(gpib_start(&dut) == GPIB_OK);
    pump(140);
}

static void stop(void) {
    CHECK(!peer.trace_overflow && !peer.dr_overflow && !peer.violations);
    REQUIRE(gpib_request_shutdown(&dut) == GPIB_OK);
    pump(1);
    REQUIRE(gpib_deinit(&dut) == GPIB_OK);
}

static gpib_result_t complete(gpib_handle_t t, gpib_handle_t b,
                              gpib_term_reason_t reason) {
    gpib_result_t r, block;
    for (unsigned i = 0; i < 2000 &&
         gpib_result_peek(&dut, t, &r) == GPIB_NO_RESULT; ++i) pump(1);
    REQUIRE(gpib_result_peek(&dut, t, &r) == GPIB_OK);
    REQUIRE(gpib_result_peek(&dut, b, &block) == GPIB_OK);
    CHECK(r.reason == reason && block.reason == reason);
    CHECK(r.bytes_confirmed == block.bytes_confirmed);
    CHECK(r.end_cause == block.end_cause);
    REQUIRE(gpib_result_ack(&dut, b) == GPIB_OK);
    REQUIRE(gpib_result_ack(&dut, t) == GPIB_OK);
    return r;
}

static gpib_result_t run(gpib_request_t req) {
    gpib_handle_t t, b;
    REQUIRE(gpib_submit(&dut, &req, &t, &b) == GPIB_OK);
    return complete(t, b, GPIB_TERM_COMPLETED);
}

static void commands(const uint8_t *bytes, size_t n) {
    REQUIRE(peer.n_cmds == n);
    for (size_t i = 0; i < n; ++i) CHECK(peer.cmds[i].raw == bytes[i]);
}

static void held(bool atn) {
    size_t from = peer.dr_n;
    pump(5);
    REQUIRE(peer.dr_n > from);
    for (size_t i = from; i < peer.dr_n; ++i) {
        oracle_drive_rec_t d = peer.dr_journal[i];
        CHECK(d.atn == atn && !d.eoi && !d.dav);
    }
}

/* IEEE 488.1 Table 38 permits either DIO8. Our 488.2 SEND COMMAND
 * profile explicitly clears it. Isolate TCT by restarting each case. */
void remote_send(void) {
    for (unsigned raw = 0; raw < 256; ++raw) {
        uint8_t byte = (uint8_t)raw;
        gpib_handle_t t, b;
        start(false);
        REQUIRE(gpib_send_commands(&dut, &byte, 1, &t, &b) == GPIB_OK);
        byte ^= 0xff;
        complete(t, b, GPIB_TERM_COMPLETED);
        REQUIRE(peer.n_cmds == 1);
        CHECK(peer.cmds[0].raw == raw % 128);
        stop();
    }
}

static void raw_and_setup(void) {
    start(true);
    uint8_t raw[] = {0x94, 0xbf, 0xdf};
    gpib_handle_t t, b;
    CHECK(gpib_send_commands(&dut, raw, 0, &t, &b) == GPIB_INVALID_ARGUMENT);
    REQUIRE(gpib_send_commands(&dut, raw, sizeof(raw), &t, &b) == GPIB_OK);
    memset(raw, 0, sizeof(raw)); /* the raw list must have been copied */
    complete(t, b, GPIB_TERM_COMPLETED);
    held(true);
    commands((uint8_t[]){0x14,0x3f,0x5f}, 3);
    stop();

    start(true);
    gpib_address_t list[GPIB_CFG_MAX_LISTENERS];
    for (size_t i = 0; i < GPIB_CFG_MAX_LISTENERS; ++i)
        list[i] = (gpib_address_t){6, (uint8_t)(i % 31u), true};
    gpib_request_t q = { .kind = GPIB_REQ_TRIGGER,
        .listeners = list, .listener_count = GPIB_CFG_MAX_LISTENERS };
    run(q);
    REQUIRE(peer.n_cmds == 4 + 2 * q.listener_count);
    CHECK(peer.cmds[0].raw == 0x45 && peer.cmds[1].raw == 0x60 &&
          peer.cmds[2].raw == 0x3f);
    for (size_t i = 0; i < q.listener_count; ++i) {
        CHECK(peer.cmds[3 + 2*i].raw == 0x26);
        CHECK(peer.cmds[4 + 2*i].raw == 0x60 + list[i].secondary);
    }
    CHECK(peer.cmds[peer.n_cmds-1].raw == 8);
    held(true);
    stop();
}

/* Check DAV edges, including EOI, independently of peer byte storage. */
static void data(size_t from, const uint8_t *bytes, size_t n, bool end) {
    size_t j = 0;
    for (size_t i = from; i < peer.trace_len; ++i) {
        oracle_trace_t d = peer.trace[i];
        if (d.atn) CHECK(!d.eoi);
        if (!d.dav || d.atn || (i && peer.trace[i-1].dav)) continue;
        REQUIRE(j < n);
        CHECK(d.dio == bytes[j]);
        CHECK(d.eoi == (end && j+1 == n));
        ++j;
    }
    CHECK(j == n);
}

static void send_parts(void) {
    start(true);
    run((gpib_request_t){ .kind = GPIB_REQ_SEND_SETUP,
        .listeners = targets, .listener_count = 2 });
    held(true);
    commands((uint8_t[]){0x45,0x60,0x3f,0x26,0x3e,0x7e}, 6);
    CHECK(peer.rx_len == 0);
    const uint8_t payload[] = {0x89,0,0x0a};
    gpib_request_t q = { .kind = GPIB_REQ_SEND_DATA_BYTES,
        .send_term = GPIB_SEND_NULL };
    size_t first = peer.trace_len;
    CHECK(run(q).bytes_confirmed == 0);
    held(false);
    data(first, NULL, 0, false);
    q.tx_data = payload;
    q.tx_len = 2;
    first = peer.trace_len;
    CHECK(run(q).bytes_confirmed == 2);
    held(false);
    data(first, payload, 2, false);
    q.tx_data = payload+2;
    q.tx_len = 1;
    q.send_term = GPIB_SEND_END;
    first = peer.trace_len;
    CHECK(run(q).bytes_confirmed == 1);
    held(false);
    data(first, payload+2, 1, true);
    q = (gpib_request_t){ .kind = GPIB_REQ_SEND_DATA_BYTES };
    first = peer.trace_len;
    CHECK(run(q).bytes_confirmed == 0);
    held(false);
    data(first, (uint8_t[]){10}, 1, true);
    CHECK(peer.rx_len == 4 && !memcmp(peer.rx, "\x89\0\n\n", 4));
    CHECK(peer.n_cmds == 6 && peer.listen);
    stop();

    start(false);
    q = (gpib_request_t){ .kind = GPIB_REQ_SEND, .listeners = targets,
        .listener_count = 1, .tx_data = payload, .tx_len = sizeof(payload) };
    CHECK(run(q).bytes_confirmed == 3);
    held(false);
    commands((uint8_t[]){0x45,0x3f,0x26}, 3);
    data(0, (uint8_t[]){0x89,0,10,10}, 4, true);
    CHECK(peer.rx_len == 4);
    stop();
}

static void receive_parts(void) {
    start(true);
    uint8_t reply[] = {'1',',','2',';',0,10,0x80,'!'};
    uint8_t buf[12];
    oracle_arm_reply(&peer, reply, sizeof(reply), true);
    run((gpib_request_t){ .kind = GPIB_REQ_RECEIVE_SETUP,
        .address = {6,30,true} });
    held(true);
    commands((uint8_t[]){0x3f,0x25,0x60,0x46,0x7e}, 5);
    CHECK(!peer.tx_pos);
    const gpib_stop_cond_t stops[] = { GPIB_STOP_COMMA, GPIB_STOP_SEMICOLON,
        GPIB_STOP_DAB, GPIB_STOP_NL, GPIB_STOP_EOI };
    const size_t lengths[] = {2,2,1,1,2};
    size_t pos = 0;
    for (size_t i = 0; i < 5; ++i) {
        memset(buf, 0xee, sizeof(buf));
        gpib_result_t r = run((gpib_request_t){ .kind = GPIB_REQ_RECEIVE_RESPONSE,
            .rx_data = buf, .rx_cap = sizeof(buf), .stop_cond = stops[i] });
        REQUIRE(r.bytes_confirmed == lengths[i]);
        CHECK(r.end_cause == (i == 4 ? GPIB_END_EOI : GPIB_END_CHAR));
        CHECK(!memcmp(buf, reply+pos, lengths[i]) && buf[lengths[i]] == 0xee);
        pos += lengths[i];
        held(false);
        CHECK(peer.tx_pos == pos && peer.n_cmds == 5 && peer.talk);
        oracle_drive_rec_t d = peer.dr_journal[peer.dr_n-1];
        CHECK(d.nrfd && d.ndac);
    }
    stop();

    start(false);
    oracle_arm_reply(&peer, reply, sizeof(reply), true);
    gpib_request_t q = { .kind = GPIB_REQ_RECEIVE, .address.primary = 6,
                         .rx_data = buf, .rx_cap = 2 };
    gpib_result_t r = run(q);
    held(false);
    CHECK(r.bytes_confirmed == 2 && r.end_cause == GPIB_END_LENGTH);
    CHECK(peer.tx_pos == 2);
    q.kind = GPIB_REQ_RECEIVE_RESPONSE;
    q.rx_data = buf+2;
    q.rx_cap = sizeof(buf)-2;
    r = run(q);
    CHECK(r.bytes_confirmed == 6 && r.end_cause == GPIB_END_EOI);
    CHECK(!memcmp(buf, reply, sizeof(reply)));
    commands((uint8_t[]){0x3f,0x25,0x46}, 3);
    stop();
}

static void selected_commands(void) {
    static const struct {
        gpib_request_kind_t kind;
        unsigned count;
        bool ren;
        size_t n;
        uint8_t bytes[7];
    } cases[] = {
        {GPIB_REQ_DEVICE_CLEAR,0,false,1,{0x14}},
        {GPIB_REQ_DEVICE_CLEAR,2,false,7,{0x45,0x60,0x3f,0x26,0x3e,0x7e,4}},
        {GPIB_REQ_ENABLE_LOCAL,1,true,5,{0x45,0x60,0x3f,0x26,1}},
        {GPIB_REQ_ENABLE_REMOTE,1,true,4,{0x45,0x60,0x3f,0x26}},
        {GPIB_REQ_SET_RWLS,2,true,7,{0x45,0x60,0x3f,0x26,0x3e,0x7e,0x11}},
        {GPIB_REQ_SEND_LLO,0,true,1,{0x11}},
        {GPIB_REQ_TRIGGER,1,false,5,{0x45,0x60,0x3f,0x26,8}},
        {GPIB_REQ_TRIGGER,0,false,1,{8}}
    };
    for (size_t i = 0; i < sizeof(cases)/sizeof(cases[0]); ++i) {
        start(true);
        if (cases[i].kind == GPIB_REQ_ENABLE_LOCAL)
            run((gpib_request_t){ .kind = GPIB_REQ_ENABLE_REMOTE });
        size_t from = peer.dr_n;
        run((gpib_request_t){ .kind = cases[i].kind,
            .listeners = cases[i].count ? targets : NULL,
            .listener_count = cases[i].count });
        held(true);
        commands(cases[i].bytes, cases[i].n);
        for (size_t j = from; j < peer.dr_n; ++j) {
            oracle_drive_rec_t d = peer.dr_journal[j];
            CHECK(!d.eoi && d.atn && !d.ifc);
            if (d.dav) CHECK(d.ren == cases[i].ren &&
                             peer.dr_journal[j-1].ren == cases[i].ren);
        }
        CHECK(!peer.rx_len);
        stop();
    }
}

static void ren_alone(bool enable) {
    size_t from = peer.dr_n;
    REQUIRE(from > 0);
    oracle_drive_rec_t prev = peer.dr_journal[from-1];
    run((gpib_request_t){ .kind = enable ? GPIB_REQ_ENABLE_REMOTE :
                                           GPIB_REQ_ENABLE_LOCAL });
    for (size_t i = from; i < peer.dr_n; ++i) {
        oracle_drive_rec_t d = peer.dr_journal[i];
        CHECK(d.atn == prev.atn && d.nrfd == prev.nrfd && d.ndac == prev.ndac &&
              d.srq == prev.srq && d.dav == prev.dav && d.eoi == prev.eoi &&
              d.ifc == prev.ifc);
    }
    CHECK(vbus_level(&bus, VBL_REN) == enable);
}

static void ren_and_ifc(void) {
    start(false);
    CHECK(!vbus_level(&bus, VBL_IFC));
    size_t pulses = 0;
    for (size_t i = 0; i < peer.trace_len; ++i) {
        oracle_trace_t d = peer.trace[i];
        if (d.ifc) {
            CHECK(!d.atn && !d.ren && !d.dav && !d.eoi);
            ++pulses;
        }
    }
    CHECK(pulses > 100);
    ren_alone(true);
    ren_alone(false);
    uint64_t released = peer.now_us;
    ren_alone(true);
    CHECK(peer.now_us - released >= 100 && !peer.n_cmds);
    size_t from = peer.trace_len;
    REQUIRE(gpib_interface_clear(&dut) == GPIB_OK);
    pump(5);
    REQUIRE(gpib_remote_enable(&dut, false) == GPIB_OK);
    gpib_handle_t t,b;
    REQUIRE(gpib_submit(&dut, &(gpib_request_t){ .kind = GPIB_REQ_DEVICE_CLEAR },
                        &t,&b) == GPIB_OK);
    complete(t,b,GPIB_TERM_COMPLETED);
    pulses = 0;
    for (size_t i = from; i < peer.trace_len; ++i) {
        oracle_trace_t d = peer.trace[i];
        if (d.ifc) {
            CHECK(d.ren && !d.dav && !d.eoi && d.atn);
            ++pulses;
        }
    }
    CHECK(pulses > 100 && !vbus_level(&bus, VBL_REN));
    commands((uint8_t[]){0x14}, 1);
    stop();
}

static void standby(void) {
    start(false);
    const uint8_t bytes[] = {7,8,9};
    uint8_t buf[3] = {0};
    oracle_arm_reply(&peer, bytes, 3, true);
    gpib_request_t q = { .kind = GPIB_REQ_RECEIVE, .address.primary = 6,
                         .rx_data = buf, .rx_cap = 1 };
    CHECK(run(q).end_cause == GPIB_END_LENGTH);
    held(false);
    ren_alone(true);
    ren_alone(false);
    CHECK(peer.tx_pos == 1 && peer.n_cmds == 3);
    q.kind = GPIB_REQ_RECEIVE_RESPONSE;
    q.rx_data = buf+1;
    q.rx_cap = 2;
    CHECK(run(q).end_cause == GPIB_END_EOI);
    CHECK(!memcmp(buf, bytes, 3));
    held(false);
    run((gpib_request_t){ .kind = GPIB_REQ_SEND_LLO });
    commands((uint8_t[]){0x3f,0x25,0x46,0x11}, 4);
    held(true);
    stop();

    /* An explicit character condition is independent of END. */
    start(false);
    oracle_arm_reply(&peer, bytes, 3, true);
    q = (gpib_request_t){ .kind = GPIB_REQ_RECEIVE, .address.primary = 6,
        .rx_data = buf, .rx_cap = 3, .stop_cond = GPIB_STOP_NL };
    CHECK(run(q).end_cause == GPIB_END_LENGTH);
    held(false);
    stop();
}

static void status_byte(void) {
    start(true);
    oracle_set_stb(&peer, 0xa5, true);
    gpib_result_t r = run((gpib_request_t){ .kind = GPIB_REQ_SPOLL,
        .address = {6,0,true} });
    CHECK(r.stb == 0xe5 && r.bytes_confirmed == 1 && r.end_cause != GPIB_END_EOI);
    commands((uint8_t[]){0x3f,0x25,0x60,0x18,0x46,0x60,0x19,0x5f}, 8);
    data(0,(uint8_t[]){0xe5},1,true);
    held(true);
    CHECK(!peer.spe && !peer.talk);
    stop();
}

static void denied_and_cancel(void) {
    gpib_handle_t t,b;
    start(false);
    /* A non-system CIC cannot use the C2/C3 operations. */
    dut.system_controller = false;
    CHECK(gpib_interface_clear(&dut) == GPIB_UNSUPPORTED);
    for (unsigned k = GPIB_REQ_ENABLE_LOCAL; k <= GPIB_REQ_SEND_LLO; ++k) {
        gpib_request_t q = { .kind = (gpib_request_kind_t)k };
        if (q.kind == GPIB_REQ_SET_RWLS) {
            q.listener_count = 1;
            q.listeners = targets;
        }
        CHECK(gpib_submit(&dut,&q,&t,&b) == GPIB_UNSUPPORTED);
    }
    dut.system_controller = true;
    gpib_request_t q = { .kind = GPIB_REQ_SET_RWLS, .listeners = targets,
                         .listener_count = 2 };
    REQUIRE(gpib_submit(&dut,&q,&t,&b) == GPIB_OK);
    pump(8);
    REQUIRE(gpib_request_cancel(&dut,t) == GPIB_OK);
    complete(t,b,GPIB_TERM_CANCELED);
    pump(125);
    CHECK(!vbus_level(&bus, VBL_REN) && !peer.n_cmds);
    held(true);
    stop();
}

static void invalid_requests(void) {
    start(false);
    gpib_handle_t t,b;
    uint8_t x = 1;
    gpib_request_t q = { .kind = GPIB_REQ_SEND_SETUP };
    CHECK(gpib_submit(&dut,&q,&t,&b) == GPIB_INVALID_ARGUMENT);
    q.kind = GPIB_REQ_SET_RWLS;
    CHECK(gpib_submit(&dut,&q,&t,&b) == GPIB_INVALID_ARGUMENT);
    q.listener_count = GPIB_CFG_MAX_LISTENERS+1u;
    q.listeners = targets;
    CHECK(gpib_submit(&dut,&q,&t,&b) == GPIB_INVALID_ARGUMENT);
    q.listener_count = 2;
    q.listeners = (gpib_address_t[]){{6,0,false},{7,31,true}};
    CHECK(gpib_submit(&dut,&q,&t,&b) == GPIB_UNSUPPORTED_ADDRESSING);
    q.listeners = targets;
    q.kind = GPIB_REQ_SEND_LLO;
    CHECK(gpib_submit(&dut,&q,&t,&b) == GPIB_INVALID_ARGUMENT);
    q.kind = GPIB_REQ_SEND;
    CHECK(gpib_submit(&dut,&q,&t,&b) == GPIB_INVALID_ARGUMENT);
    q = (gpib_request_t){ .kind = GPIB_REQ_SEND_DATA_BYTES, .send_term = GPIB_SEND_END };
    CHECK(gpib_submit(&dut,&q,&t,&b) == GPIB_INVALID_ARGUMENT);
    q.tx_len = 1;
    q.tx_data = &x;
    q.send_term = (gpib_send_term_t)99;
    CHECK(gpib_submit(&dut,&q,&t,&b) == GPIB_INVALID_ARGUMENT);
    q.send_term = GPIB_SEND_END;
    REQUIRE(gpib_submit(&dut,&q,&t,&b) == GPIB_OK);
    complete(t,b,GPIB_TERM_PHASE_INTERRUPTED);
    q = (gpib_request_t){ .kind = GPIB_REQ_RECEIVE_RESPONSE, .rx_data = &x,
        .rx_cap = 1, .stop_cond = (gpib_stop_cond_t)99 };
    CHECK(gpib_submit(&dut,&q,&t,&b) == GPIB_INVALID_ARGUMENT);
    q.stop_cond = GPIB_STOP_EOI;
    REQUIRE(gpib_submit(&dut,&q,&t,&b) == GPIB_OK);
    complete(t,b,GPIB_TERM_PHASE_INTERRUPTED);
    CHECK(!peer.n_cmds && !peer.rx_len && !vbus_level(&bus, VBL_REN));
    q = (gpib_request_t){ .kind = GPIB_REQ_SEND_SETUP, .listeners = targets,
                          .listener_count = 1 };
    REQUIRE(gpib_submit(&dut,&q,&t,&b) == GPIB_OK);
    gpib_handle_t extra;
    CHECK(gpib_submit_block(&dut,t,&x,1,&extra) == GPIB_INVALID_STATE);
    complete(t,b,GPIB_TERM_COMPLETED);
    REQUIRE(gpib_interface_clear(&dut) == GPIB_OK);
    pump(140);
    q = (gpib_request_t){ .kind = GPIB_REQ_SEND_DATA_BYTES, .tx_data = &x,
                          .tx_len = 1 };
    REQUIRE(gpib_submit(&dut,&q,&t,&b) == GPIB_OK);
    complete(t,b,GPIB_TERM_PHASE_INTERRUPTED);
    CHECK(!peer.rx_len);
    stop();
}

/* Abort with SPE on the wire and the instrument still addressed.
 * A following read must get the reply, and a write must not be followed
 * by an unsolicited status byte while the controller is in standby. */
static void interrupted_poll(void) {
    for (unsigned mode = 0; mode < 3; ++mode) {
        start(false);
        gpib_handle_t t, b;
        oracle_set_stb(&peer, 0x21, false);
        oracle_stall_talker(&peer, true);
        REQUIRE(gpib_serial_poll(&dut, 6, &t, &b) == GPIB_OK);
        for (unsigned i = 0; i < 200 && !(peer.spe && peer.talk &&
             !vbus_level(&bus, VBL_ATN)); ++i) pump(1);
        REQUIRE(peer.spe && peer.talk && !vbus_level(&bus, VBL_ATN));
        REQUIRE(gpib_request_cancel(&dut, t) == GPIB_OK);
        complete(t, b, GPIB_TERM_CANCELED);
        oracle_stall_talker(&peer, false);
        size_t before = peer.n_cmds;
        if (mode == 2) {
            REQUIRE(gpib_interface_clear(&dut) == GPIB_OK);
            pump(140);
            CHECK(!peer.spe);
        }
        if (mode == 0) {
            const uint8_t sample[] = { 0x5a };
            uint8_t rx = 0;
            oracle_arm_reply(&peer, sample, 1, true);
            run((gpib_request_t){ .kind = GPIB_REQ_RECEIVE, .address.primary = 6,
                .rx_data = &rx, .rx_cap = 1, .deadline_us = peer.now_us + 1000 });
            CHECK(rx == sample[0]);
        } else {
            run((gpib_request_t){ .kind = GPIB_REQ_SEND, .listeners = targets,
                .listener_count = 1, .tx_data = "X", .tx_len = 1,
                .send_term = GPIB_SEND_END, .deadline_us = peer.now_us + 1000 });
            pump(32);
            CHECK(peer.rx_len == 1 && peer.rx[0] == 'X');
            CHECK(!dut.spas_tx_active);
        }
        CHECK(!peer.spe && dut.line.tk.sp == GPIB_T_SPIS);
        REQUIRE(peer.n_cmds > before);
        CHECK(peer.cmds[before].raw == (mode == 2 ? 0x45 : 0x19));
        stop();
    }
}

void suite_section16(void) {
    interrupted_poll();
    raw_and_setup();
    send_parts();
    receive_parts();
    selected_commands();
    ren_and_ifc();
    standby();
    status_byte();
    denied_and_cancel();
    invalid_requests();
}
