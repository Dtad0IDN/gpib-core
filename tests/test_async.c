/* Integration checks for 488.1-1987, 2.3-2.7 and 2.12.
 * Port 1 supplies edges, not protocol FSM outputs. Step a single owner
 * exchange so no short-lived violation can hide behind a process loop. */
#include <string.h>
#include "gpib/gpib.h"
#include "gpib/gpib_4882.h"
#include "gpib/gpib_storage.h"
#include "../src/gpib_internal.h"
#include "mock_bus.h"
#include "test_util.h"

GPIB_CONTEXT_STORAGE_DEFINE(dut);
static shared_bus_t bus;
static bus_port_t port;
static gpib_port_event_t events[GPIB_CFG_PROCESS_BUDGET + 3u];
static unsigned head, tail;
static gpib_handle_t txn, block;

static bool pop_event(void *user, gpib_port_event_t *ev) {
    (void)user;
    if (head == tail) return false;
    *ev = events[head++];
    return true;
}

static void enqueue(uint8_t kind, uint16_t tag) {
    REQUIRE(tail < sizeof(events) / sizeof(events[0]));
    events[tail++] = (gpib_port_event_t){ .type = kind, .tag = tag };
}

static void start(void) {
    gpib_init_params_t ip = { .own_address.primary = 5, .port = &port.base };
    shared_bus_init(&bus);
    bus_port_init(&port, &bus, 0);
    port.base.poll_event = pop_event;
    head = tail = 0;
    vbus_attach_as(&bus.bus, 1);
    REQUIRE(gpib_init(&dut, &ip) == GPIB_OK);
    REQUIRE(gpib_start(&dut) == GPIB_OK);
}

static void stop(void) {
    CHECK(bus.bus.conflicts == 0);
    REQUIRE(gpib_request_shutdown(&dut) == GPIB_OK);
    REQUIRE(gpib_process(&dut) == GPIB_OK);
    REQUIRE(gpib_deinit(&dut) == GPIB_OK);
}

static void step(void) {
    if (dut.action.state == GPIB_ACTION_ACTIVE)
        (void)gpib_executor_step(&dut);
    else
        gpib_lineexec_poll_idle(&dut);
}

static void publish(void) {
    REQUIRE(gpib_executor_try_publish(&dut));
    REQUIRE(gpib_executor_step(&dut));
}

static void result(gpib_term_reason_t reason, size_t count, bool uncertain) {
    gpib_result_t t, b;
    REQUIRE(dut.action.state == GPIB_ACTION_QUIESCED);
    gpib_executor_account(&dut);
    REQUIRE(gpib_result_peek(&dut, txn, &t) == GPIB_OK);
    REQUIRE(gpib_result_peek(&dut, block, &b) == GPIB_OK);
    CHECK(t.reason == reason && b.reason == reason);
    CHECK(t.bytes_confirmed == count && b.bytes_confirmed == count);
    CHECK(t.last_byte_uncertain == uncertain && b.last_byte_uncertain == uncertain);
    if (reason != GPIB_TERM_COMPLETED)
        CHECK(t.end_cause == GPIB_END_NONE && b.end_cause == GPIB_END_NONE);
    REQUIRE(gpib_result_ack(&dut, block) == GPIB_OK);
    REQUIRE(gpib_result_ack(&dut, txn) == GPIB_OK);
}

static void ready(void) {
    for (unsigned i = 0; i < 10 && dut.line.ah.state != GPIB_AH_ACRS; ++i)
        step();
    REQUIRE(dut.line.ah.state == GPIB_AH_ACRS);
    REQUIRE(!vbus_level(&bus.bus, VBL_NRFD) && vbus_level(&bus.bus, VBL_NDAC));
}

static void put(uint8_t byte) {
    vbus_drive_dio(&bus.bus, 1, byte);
    vbus_assert(&bus.bus, 1, VBL_DAV);
    step();
    REQUIRE(dut.line.ah.state == GPIB_AH_ACDS);
    CHECK(vbus_level(&bus.bus, VBL_NRFD) && vbus_level(&bus.bus, VBL_NDAC));
}

static void drop(void) {
    vbus_release(&bus.bus, 1, VBL_DAV);
    vbus_release_dio(&bus.bus, 1);
    vbus_release(&bus.bus, 1, VBL_EOI);
}

static void command(uint8_t cmd) {
    vbus_assert(&bus.bus, 1, VBL_ATN);
    step();
    ready();
    put(cmd);
    step();
    REQUIRE(!vbus_level(&bus.bus, VBL_NDAC));
    drop();
    step();
}

static void wait_dav(void) {
    for (unsigned i = 0; i < 12 && !vbus_level(&bus.bus, VBL_DAV); ++i)
        step();
    REQUIRE(vbus_level(&bus.bus, VBL_DAV) && bus.bus.dio_active[0]);
}

/* The service request sampled during a negative poll must survive
 * until SPAS ends. A positive response remains APRS while rsv stays
 * true. Neither IFC nor an ATN abort acknowledges the STB. */
static void serial_abort(bool positive, bool ifc) {
    start();
    REQUIRE(gpib_device_set_stb(&dut, 0x22) == GPIB_OK);
    REQUIRE(gpib_device_service_request(&dut, positive) == GPIB_OK);
    step();
    CHECK(vbus_level(&bus.bus, VBL_SRQ) == positive);
    command(0x18);
    command(0x45);
    vbus_assert(&bus.bus, 1, VBL_NDAC);
    vbus_release(&bus.bus, 1, VBL_ATN);
    wait_dav();
    CHECK(dut.line.tk.state == GPIB_T_SPAS);
    CHECK(bus.bus.dio_value[0] == (positive ? 0x62 : 0x22));
    REQUIRE(gpib_device_service_request(&dut, true) == GPIB_OK);
    REQUIRE(gpib_device_set_stb(&dut, 0x11) == GPIB_OK);
    for (unsigned i = 0; i < 4; ++i) {
        step();
        CHECK(bus.bus.dio_value[0] == (positive ? 0x62 : 0x22));
        CHECK(vbus_level(&bus.bus, VBL_DAV) && !vbus_level(&bus.bus, VBL_SRQ));
    }
    vbus_assert(&bus.bus, 1, VBL_ATN);
    if (ifc) vbus_assert(&bus.bus, 1, VBL_IFC);
    step();
    CHECK(!bus.bus.dio_active[0] && !vbus_level(&bus.bus, VBL_DAV));
    CHECK(!dut.spas_tx_active && dut.device_rsv);
    CHECK(dut.line.tk.state == (ifc ? GPIB_T_TIDS : GPIB_T_TADS));
    CHECK(dut.line.tk.sp == (ifc ? GPIB_T_SPIS : GPIB_T_SPMS));
    CHECK(dut.sr.state == (positive ? GPIB_SR_APRS : GPIB_SR_SRQS));
    CHECK(vbus_level(&bus.bus, VBL_SRQ) == !positive);
    vbus_release(&bus.bus, 1, VBL_IFC);
    vbus_release(&bus.bus, 1, VBL_NDAC);
    REQUIRE(gpib_device_service_request(&dut, false) == GPIB_OK);
    step();
    CHECK(dut.sr.state == GPIB_SR_NPRS && !vbus_level(&bus.bus, VBL_SRQ));
    stop();
}

#if GPIB_CFG_ROLE == GPIB_ROLE_DEVICE
/* Queue a user action *inside* the other side's command or serial
 * poll. The application cannot restart AH or SH by installing a buffer. */
static void publish_during_poll(bool serial, unsigned cancel) {
    uint8_t data[] = { 0xa5 };
    uint8_t cmd = 0;
    start();
    if (serial) {
        REQUIRE(gpib_device_set_stb(&dut, 0x21) == GPIB_OK);
        command(0x18);
        command(0x45);
        vbus_assert(&bus.bus, 1, VBL_NDAC);
        vbus_release(&bus.bus, 1, VBL_ATN);
        wait_dav();
        REQUIRE(gpib_device_set_stb(&dut, 0x02) == GPIB_OK);
    } else {
        vbus_assert(&bus.bus, 1, VBL_ATN);
        ready();
        put(0x14);
    }
    REQUIRE(gpib_device_supply(&dut, data, 1, &txn, &block) == GPIB_OK);
    REQUIRE(gpib_executor_try_publish(&dut));
    if (cancel != 1) REQUIRE(gpib_executor_step(&dut));
    if (cancel) {
        REQUIRE(gpib_request_cancel(&dut, txn) == GPIB_OK);
        CHECK(!gpib_executor_step(&dut));
        if (serial) CHECK(vbus_level(&bus.bus, VBL_DAV) && bus.bus.dio_value[0] == 0x21);
        else CHECK(vbus_level(&bus.bus, VBL_NDAC) && vbus_level(&bus.bus, VBL_NRFD));
        result(GPIB_TERM_CANCELED, 0, false);
    }
    for (unsigned i = 0; i < 5; ++i) {
        step();
        if (serial) {
            CHECK(vbus_level(&bus.bus, VBL_DAV) && bus.bus.dio_value[0] == 0x21);
        } else {
            CHECK(dut.line.ah.state == GPIB_AH_AWNS && !vbus_level(&bus.bus, VBL_NDAC));
        }
    }
    if (!serial) {
        CHECK(gpib_poll_device_event(&dut, &cmd) == GPIB_OK && cmd == 0x14);
        CHECK(gpib_poll_device_event(&dut, &cmd) == GPIB_NO_RESULT);
        drop();
    }
    vbus_assert(&bus.bus, 1, VBL_IFC);
    step();
    CHECK(!vbus_level(&bus.bus, VBL_DAV) && !bus.bus.dio_active[0]);
    if (!cancel) result(GPIB_TERM_IFC, 0, false);
    stop();
}

enum cut { ATN, IFC, IRQ_IFC, CANCEL, DEADLINE };
static void interrupt(enum cut cause) {
    if (cause == CANCEL) {
        REQUIRE(gpib_request_cancel(&dut, txn) == GPIB_OK);
    } else if (cause == DEADLINE) {
        enqueue(GPIB_PEVT_DEADLINE, dut.action.generation);
    } else if (cause == IRQ_IFC) {
        enqueue(GPIB_PEVT_IFC, 0);
    } else {
        vbus_assert(&bus.bus, 1, VBL_ATN);
        if (cause == IFC) vbus_assert(&bus.bus, 1, VBL_IFC);
    }
    step();
}

static gpib_term_reason_t reason_for(enum cut cause) {
    return cause == ATN ? GPIB_TERM_PHASE_INTERRUPTED :
           cause == CANCEL ? GPIB_TERM_CANCELED :
           cause == DEADLINE ? GPIB_TERM_TIMEOUT : GPIB_TERM_IFC;
}

static void tx_cut(enum cut cause, bool accepted) {
    const uint8_t data[] = { 0x81, 0x24, 0x48 };
    start();
    REQUIRE(gpib_device_supply(&dut, data, sizeof(data), &txn, &block) == GPIB_OK);
    publish();
    command(0x45);
    vbus_release(&bus.bus, 1, VBL_ATN);
    vbus_assert(&bus.bus, 1, VBL_NDAC);
    wait_dav();
    REQUIRE(bus.bus.dio_value[0] == data[0]);
    vbus_release(&bus.bus, 1, VBL_NDAC);
    step();
    REQUIRE(dut.action.committed == 1);
    vbus_assert(&bus.bus, 1, VBL_NDAC);
    wait_dav();
    REQUIRE(bus.bus.dio_value[0] == data[1]);
    /* A stale IFC and a sideband interrupt cannot consume a byte. */
    enqueue(GPIB_PEVT_IFC, (uint16_t)(dut.action.generation + 1));
    enqueue(GPIB_PEVT_SRQ, 0);
    step();
    CHECK(dut.srq_events == 1 && dut.dropped_stale_events == 1);
    CHECK(dut.action.committed == 1 && dut.line.tk.state == GPIB_T_TACS);
    REQUIRE(gpib_device_service_request(&dut, true) == GPIB_OK);
    step();
    CHECK(vbus_level(&bus.bus, VBL_SRQ) && vbus_level(&bus.bus, VBL_DAV));
    if (accepted) {
        vbus_release(&bus.bus, 1, VBL_NDAC);
        step();
        REQUIRE(dut.action.committed == 2);
    }
    interrupt(cause);
    CHECK(!vbus_level(&bus.bus, VBL_DAV) && !bus.bus.dio_active[0]);
    CHECK(vbus_level(&bus.bus, VBL_SRQ));
    if (cause == ATN) {
        CHECK(dut.line.tk.state == GPIB_T_TADS);
        CHECK(dut.line.sh.state == GPIB_SH_SIWS);
    } else if (cause == IFC || cause == IRQ_IFC) {
        CHECK(dut.line.tk.state == GPIB_T_TIDS && !dut.line.addr.tads);
    }
    result(reason_for(cause), accepted ? 2 : 1, !accepted);
    stop();
}

/* ACDS is capture only. Check both sides of the AWNS commit point. */
static void rx_cut(enum cut cause, bool accepted) {
    uint8_t data[5] = { 0 };
    start();
    REQUIRE(gpib_device_sink(&dut, data, 4, &txn, &block) == GPIB_OK);
    publish();
    command(0x25);
    vbus_release(&bus.bus, 1, VBL_ATN);
    step();
    ready();
    put(0x23);
    step();
    REQUIRE(dut.action.committed == 1);
    drop();
    ready();
    put(0x14);
    REQUIRE(data[0] == 0x23 && data[1] == 0x14);
    if (accepted) {
        step();
        REQUIRE(dut.action.committed == 2);
    }
    interrupt(cause);
    CHECK(!bus.bus.dio_active[0]);
    if (cause == ATN) CHECK(dut.line.ln.state == GPIB_L_LADS);
    if (cause == IFC || cause == IRQ_IFC)
        CHECK(dut.line.ln.state == GPIB_L_LIDS && !dut.line.addr.lads);
    result(reason_for(cause), accepted ? 2 : 1, !accepted);
    if (cause == ATN) {
        uint8_t cmd;
        step();
        drop();
        command(0x3f);
        CHECK(!dut.line.addr.lads);
        CHECK(gpib_poll_device_event(&dut, &cmd) == GPIB_NO_RESULT);
    }
    CHECK(data[2] == 0 && data[4] == 0);
    stop();
}

/* A late ATN edge and DAV can share a sample. Treat this byte as
 * ambiguous, never replay a DAB (here 0x14) as a fresh DCL. */
static void overlap(void) {
    uint8_t data[2] = { 0 }, cmd = 0;
    start();
    REQUIRE(gpib_device_sink(&dut, data, 2, &txn, &block) == GPIB_OK);
    publish();
    command(0x25);
    vbus_release(&bus.bus, 1, VBL_ATN);
    step();
    ready();
    vbus_drive_dio(&bus.bus, 1, 0x14);
    vbus_assert(&bus.bus, 1, VBL_DAV);
    vbus_assert(&bus.bus, 1, VBL_ATN);
    step();
    result(GPIB_TERM_PHASE_INTERRUPTED, 0, true);
    for (unsigned i = 0; i < 6; ++i) step();
    CHECK(data[0] == 0 && gpib_poll_device_event(&dut, &cmd) == GPIB_NO_RESULT);
    drop();
    command(0x14);
    CHECK(gpib_poll_device_event(&dut, &cmd) == GPIB_OK && cmd == 0x14);
    CHECK(gpib_poll_device_event(&dut, &cmd) == GPIB_NO_RESULT);
    stop();
}

/* Withdraw a sink after capture and install a new one with the
 * previous DAV still high. No access to retired storage is permitted. */
static void canceled_sink(void) {
    uint8_t old[2] = {0}, fresh[2] = {0};
    start();
    REQUIRE(gpib_device_sink(&dut, old, 2, &txn, &block) == GPIB_OK);
    publish();
    command(0x25);
    vbus_release(&bus.bus, 1, VBL_ATN);
    step();
    ready();
    put(0x31);
    interrupt(CANCEL);
    result(GPIB_TERM_CANCELED, 0, true);
    memset(old, 0xee, sizeof(old));
    REQUIRE(gpib_device_sink(&dut, fresh, 2, &txn, &block) == GPIB_OK);
    publish();
    for (unsigned i = 0; i < 5; ++i) {
        step();
        CHECK(vbus_level(&bus.bus, VBL_NRFD) && !vbus_level(&bus.bus, VBL_NDAC));
        CHECK(fresh[0] == 0 && dut.action.committed == 0);
    }
    drop();
    ready();
    vbus_assert(&bus.bus, 1, VBL_EOI);
    put(0x32);
    step();
    result(GPIB_TERM_COMPLETED, 1, false);
    CHECK(old[0] == 0xee && old[1] == 0xee && fresh[0] == 0x32);
    stop();
}

/* The first byte ended with EOI. Keep DAV high across ACK and
 * submission of the next sink. The old byte must never be copied again. */
static void next_sink(bool hold_dav) {
    uint8_t first[2] = {0}, next[4] = {0};
    start();
    REQUIRE(gpib_device_sink(&dut, first, 2, &txn, &block) == GPIB_OK);
    publish();
    command(0x25);
    vbus_release(&bus.bus, 1, VBL_ATN);
    step();
    ready();
    vbus_assert(&bus.bus, 1, VBL_EOI);
    put(0x37);
    step();
    result(GPIB_TERM_COMPLETED, 1, false);
    if (!hold_dav) drop();
    REQUIRE(gpib_device_sink(&dut, next, 2, &txn, &block) == GPIB_OK);
    publish();
    CHECK(dut.line.rx_captured == 0 && !dut.line.rx_eoi);
    if (hold_dav) {
        for (unsigned i = 0; i < 6; ++i) {
            step();
            CHECK(!vbus_level(&bus.bus, VBL_NDAC) && vbus_level(&bus.bus, VBL_NRFD));
            CHECK(dut.action.committed == 0 && next[0] == 0);
        }
        drop();
    }
    if (dut.action.state == GPIB_ACTION_ACTIVE) {
        ready();
        put(0x56);
        step();
        drop();
        CHECK(dut.action.state == GPIB_ACTION_ACTIVE);
    }
    if (dut.action.state == GPIB_ACTION_ACTIVE) {
        ready();
        put(0x78);
        step();
        drop();
    }
    CHECK(first[0] == 0x37 && next[0] == 0x56 && next[1] == 0x78);
    CHECK(next[2] == 0 && next[3] == 0);
    result(GPIB_TERM_COMPLETED, 2, false);
    /* Once the block has retired, DEV_WAIT must still pump G3 facts. */
    enqueue(GPIB_PEVT_SRQ, 0);
    enqueue(GPIB_PEVT_IFC, 0);
    REQUIRE(gpib_process(&dut) == GPIB_OK);
    CHECK(head == tail && dut.srq_events == 1 && !dut.line.addr.lads);
    CHECK(!vbus_level(&bus.bus, VBL_NRFD) && !vbus_level(&bus.bus, VBL_NDAC));
    stop();
}
#else
/* Hand over control to the DUT, then revoke it while TCT is waiting
 * for DAC. A preceding SRQ edge must not allow the old owner to finish. */
static void revoke(unsigned mode) {
    start();
    command(0x45);
    command(0x09);
    REQUIRE(dut.line.ctrl.main == GPIB_C_CADS);
    vbus_release(&bus.bus, 1, VBL_ATN);
    step();
    step();
    REQUIRE(dut.line.ctrl.main == GPIB_C_CACS);
    REQUIRE(gpib_pass_control(&dut, 6, &txn, &block) == GPIB_OK);
    publish();
    vbus_assert(&bus.bus, 1, VBL_NDAC);
    wait_dav();
    REQUIRE(bus.bus.dio_value[0] == 0x46);
    vbus_release(&bus.bus, 1, VBL_NDAC);
    step();
    vbus_assert(&bus.bus, 1, VBL_NDAC);
    wait_dav();
    REQUIRE(dut.line.ctrl.main == GPIB_C_CTRS && bus.bus.dio_value[0] == 9);
    vbus_assert(&bus.bus, 1, VBL_SRQ);
    if (mode == 0) {
        vbus_assert(&bus.bus, 1, VBL_IFC);
    } else {
        if (mode == 2) enqueue(GPIB_PEVT_SRQ, 0);
        if (mode == 3) {
            for (unsigned i = 0; i < GPIB_CFG_PROCESS_BUDGET; ++i)
                enqueue(GPIB_PEVT_SRQ, 0);
        }
        enqueue(GPIB_PEVT_IFC, 0);
    }
    vbus_release(&bus.bus, 1, VBL_NDAC);
    step();
    if (mode == 3) {
        CHECK(head == GPIB_CFG_PROCESS_BUDGET && tail == head + 1);
        CHECK(dut.action.state == GPIB_ACTION_ACTIVE && vbus_level(&bus.bus, VBL_DAV));
        if (dut.action.state == GPIB_ACTION_ACTIVE) step();
        CHECK(dut.srq_events == GPIB_CFG_PROCESS_BUDGET && head == tail);
    }
    if (mode == 0) CHECK(dut.line.ctrl.srq == GPIB_C_CSRS);
    if (mode == 2) CHECK(dut.srq_events == 1 && head == tail);
    CHECK(dut.line.ctrl.main == GPIB_C_CIDS && !vbus_level(&bus.bus, VBL_ATN));
    CHECK(!vbus_level(&bus.bus, VBL_DAV) && !bus.bus.dio_active[0]);
    result(GPIB_TERM_IFC, 0, true);
    vbus_release(&bus.bus, 1, VBL_IFC);
    REQUIRE(gpib_process(&dut) == GPIB_OK);
    CHECK(dut.line.ctrl.srq == GPIB_C_CSRS);
    CHECK(gpib_parallel_poll(&dut, &txn, &block) == GPIB_NOT_CIC);
    stop();
}

static void ifc_on_tct(bool queued) {
    start();
    command(0x45);
    ready();
    put(0x09);
    CHECK(dut.line.ctrl.main == GPIB_C_CADS);
    if (queued) enqueue(GPIB_PEVT_IFC, 0);
    else vbus_assert(&bus.bus, 1, VBL_IFC);
    vbus_assert(&bus.bus, 1, VBL_SRQ);
    drop();
    vbus_release(&bus.bus, 1, VBL_ATN);
    REQUIRE(gpib_process(&dut) == GPIB_OK);
    CHECK(head == tail);
    CHECK(dut.line.ctrl.main == GPIB_C_CIDS && !dut.line.addr.tads);
    CHECK(dut.line.ctrl.srq == GPIB_C_CSRS);
    CHECK(!vbus_level(&bus.bus, VBL_ATN));
    vbus_release(&bus.bus, 1, VBL_IFC);
    for (unsigned i = 0; i < 4; ++i) {
        step();
        CHECK(dut.line.ctrl.main == GPIB_C_CIDS && !vbus_level(&bus.bus, VBL_ATN));
    }
    stop();
}
#endif

/* Let ATN fall after addressing us as a talker. A short IFC has
 * already occurred, but the queue has one full batch of SRQ first.
 * No spurious TACS sample may slip in ahead of the reset. */
static void idle_burst(void) {
    start();
    command(0x45);
    vbus_release(&bus.bus, 1, VBL_ATN);
    for (unsigned i = 0; i < GPIB_CFG_PROCESS_BUDGET; ++i)
        enqueue(GPIB_PEVT_SRQ, 0);
    enqueue(GPIB_PEVT_IFC, 0);
    REQUIRE(gpib_process(&dut) == GPIB_OK);
    CHECK(dut.line.tk.state != GPIB_T_TACS && head == GPIB_CFG_PROCESS_BUDGET);
    REQUIRE(gpib_process(&dut) == GPIB_OK);
    CHECK(head == tail && dut.line.tk.state == GPIB_T_TIDS);
    CHECK(dut.srq_events == GPIB_CFG_PROCESS_BUDGET);
    stop();
}

/* IEEE 488.2 11.2/11.3.3: sample DIO separately from the module.
 * No poll result or RQS bit is injected by the test. */
static void status_begin(uint8_t expected) {
    command(0x18);
    command(0x45);
    vbus_assert(&bus.bus, 1, VBL_NDAC);
    vbus_release(&bus.bus, 1, VBL_ATN);
    step();
    step();
    REQUIRE(dut.line.sh.state == GPIB_SH_SDYS);
    CHECK(bus.bus.dio_active[0] && bus.bus.dio_value[0] == expected);
    CHECK(!vbus_level(&bus.bus, VBL_EOI) && !vbus_level(&bus.bus, VBL_SRQ));
}

static void status_finish(uint8_t expected) {
    wait_dav();
    CHECK(bus.bus.dio_value[0] == expected);
    CHECK(!vbus_level(&bus.bus, VBL_EOI) && !vbus_level(&bus.bus, VBL_SRQ));
    vbus_release(&bus.bus, 1, VBL_NDAC);
    step();
    CHECK(!vbus_level(&bus.bus, VBL_DAV));
    command(0x19);
    command(0x5f);
}

/* Observe the intermediate port calls as well as end-of-step levels.
 * An active local DAV must never outlive its byte. */
static void (*drive_bytes)(void *, const uint8_t *);
static unsigned early_release;

static void watch_bytes(void *user, const uint8_t *data) {
    if ((bus.bus.assert_mask[0] & (1u << VBL_DAV)) && bus.bus.dio_active[0] &&
        (!data || *data != bus.bus.dio_value[0])) ++early_release;
    drive_bytes(user, data);
}

static void watch_start(void) {
    start();
    early_release = 0;
    drive_bytes = port.base.drive_data;
    port.base.drive_data = watch_bytes;
}

static void poll_order(void) {
    for (unsigned cut = 0; cut < 4; ++cut) {
        watch_start();
        REQUIRE(gpib_device_set_stb(&dut, 0x95) == GPIB_OK);
        status_begin(0x95);
        wait_dav();
        if (!cut) {
            vbus_release(&bus.bus, 1, VBL_NDAC);
            step();
        } else if (cut == 3) {
            enqueue(GPIB_PEVT_IFC, 0);
            REQUIRE(gpib_process(&dut) == GPIB_OK);
        } else {
            vbus_assert(&bus.bus, 1, cut == 1 ? VBL_ATN : VBL_IFC);
            step();
        }
        CHECK(early_release == 0);
        CHECK(!vbus_level(&bus.bus, VBL_DAV) && !bus.bus.dio_active[0]);
        vbus_release(&bus.bus, 1, VBL_NDAC);
        vbus_release(&bus.bus, 1, VBL_IFC);
        stop();
    }
}

static void command_wire(void) {
    for (unsigned addressed = 0; addressed < 2; ++addressed) {
        for (unsigned raw = 0; raw < 256; ++raw) {
            unsigned c = raw % 128;
            uint8_t observed = 0;
            gpib_df_event_t ev;
            start();
            if (addressed) command(0x25);
            vbus_assert(&bus.bus, 1, VBL_ATN);
            step();
            ready();
            vbus_drive_dio(&bus.bus, 1, (uint8_t)raw);
            step(); /* no DAV */
            CHECK(gpib_poll_device_event(&dut, &observed) == GPIB_NO_RESULT);
            CHECK(gpib_poll_df_event(&dut, &ev) == GPIB_NO_RESULT);
            CHECK(dut.line.addr.lads == (addressed != 0) && !dut.line.addr.tads);
            put((uint8_t)raw);
            CHECK(dut.line.addr.tads == (c == 69));
            CHECK(dut.line.addr.lads == (c == 37 || (addressed && c != 63 && c != 69)));
            CHECK((dut.line.tk.sp == GPIB_T_SPMS) == (c == 24));
            bool service = c == 1 || c == 4 || c == 5 || c == 8 || c == 9 ||
                           c == 17 || c == 20 || c == 21 || c == 24 || c == 25;
            if (service) {
                REQUIRE(gpib_poll_device_event(&dut, &observed) == GPIB_OK);
                CHECK(observed == raw);
            }
            if (c == 20 || (addressed && c == 4)) {
                REQUIRE(gpib_poll_df_event(&dut, &ev) == GPIB_OK);
                CHECK(ev.kind == GPIB_DF_CLEAR && ev.origin == c);
            } else if (addressed && c == 8) {
                REQUIRE(gpib_poll_df_event(&dut, &ev) == GPIB_OK);
                CHECK(ev.kind == GPIB_DF_TRIGGER);
            }
            step();
            step(); /* hold DAV through AWNS: no second capture */
            CHECK(!vbus_level(&bus.bus, VBL_NDAC) && vbus_level(&bus.bus, VBL_NRFD));
            CHECK(gpib_poll_device_event(&dut, &observed) == GPIB_NO_RESULT);
            CHECK(gpib_poll_df_event(&dut, &ev) == GPIB_NO_RESULT);
            drop();
            step();
            stop();
        }
    }
}

static void status_wire(void) {
    for (unsigned rqs = 0; rqs < 2; ++rqs) {
        for (unsigned raw = 0; raw < 256; ++raw) {
            watch_start();
            REQUIRE(gpib_device_set_stb(&dut, (uint8_t)raw) == GPIB_OK);
            REQUIRE(gpib_device_service_request(&dut, rqs != 0) == GPIB_OK);
            step();
            CHECK(vbus_level(&bus.bus, VBL_SRQ) == (rqs != 0));
            uint8_t expected = (uint8_t)((raw & 0xbf) + 64*rqs);
            status_begin(expected);
            wait_dav();
            REQUIRE(gpib_device_set_stb(&dut, (uint8_t)~raw) == GPIB_OK);
            step();
            CHECK(bus.bus.dio_value[0] == expected && vbus_level(&bus.bus, VBL_DAV));
            status_finish(expected);
            CHECK(!early_release);
            stop();
        }
    }
}

static void identify_wire(void) {
    for (unsigned line = 0; line < 8; ++line) {
        start();
        /* Enable PP1 on the fixture before the first handshake. */
        gpib_pp_init(&dut.pp, true);
        command(0xa5);
        command(0x85);
        command((uint8_t)(0xe0 + line)); /* sense 0, ist 0 */
        uint8_t byte;
        REQUIRE(gpib_poll_device_event(&dut, &byte) == GPIB_OK && byte == 0x85);
        vbus_assert(&bus.bus, 1, VBL_EOI);
        for (unsigned mask = 0; mask < 256; ++mask) {
            vbus_pp_drive(&bus.bus, 1, (uint8_t)mask);
            step();
            CHECK(!vbus_level(&bus.bus, VBL_DAV));
            CHECK(bus.bus.pp_active[0] && bus.bus.pp_value[0] == (1u << line));
            CHECK(vbus_dio_level(&bus.bus, &byte) == 0 && byte == (mask | (1u << line)));
            CHECK(gpib_poll_device_event(&dut, &byte) == GPIB_NO_RESULT);
            CHECK(dut.line.addr.lads && !dut.line.addr.tads);
        }
        vbus_pp_release(&bus.bus, 1);
        vbus_release(&bus.bus, 1, VBL_EOI);
        step();
        CHECK(!bus.bus.pp_active[0] && !bus.bus.dio_active[0]);
        command(0xff); /* high DIO8 and all don't-care PPD bits set */
        CHECK(dut.pp.state == GPIB_PP_PPIS);
        stop();
    }
}

#if GPIB_CFG_ROLE == GPIB_ROLE_DEVICE
/* EOS is a device-selected DAB, not an EOI line sample. A byte
 * differing only on DIO8 must not terminate this binary stream. */
static void eos_wire(void) {
    for (unsigned raw = 0; raw < 256; ++raw) {
        uint8_t data[] = {0, 0, 0xa5};
        gpib_request_t req = { .kind = GPIB_REQ_DEV_RX, .rx_data = data,
            .rx_cap = 3, .stop_cond = GPIB_STOP_DAB, .stop_dab = (uint8_t)raw };
        start();
        REQUIRE(gpib_submit(&dut, &req, &txn, &block) == GPIB_OK);
        publish();
        command(0x25);
        vbus_release(&bus.bus, 1, VBL_ATN);
        step();
        ready();
        put((uint8_t)(raw ^ 0x80));
        step();
        drop();
        REQUIRE(dut.action.state == GPIB_ACTION_ACTIVE && dut.action.committed == 1);
        ready();
        put((uint8_t)raw);
        step();
        drop();
        CHECK(dut.action.char_terminated && !dut.action.eoi_terminated);
        CHECK(data[0] == (raw ^ 0x80) && data[1] == raw && data[2] == 0xa5);
        result(GPIB_TERM_COMPLETED, 2, false);
        stop();
    }
}

static void data_wire(void) {
    for (unsigned raw = 0; raw < 256; ++raw) {
        uint8_t data[3] = {0, 0, 0xa5};
        start();
        REQUIRE(gpib_device_sink(&dut, data, 3, &txn, &block) == GPIB_OK);
        publish();
        command(0xa5);
        vbus_release(&bus.bus, 1, VBL_ATN);
        step();
        for (unsigned end = 0; end < 2; ++end) {
            ready();
            if (end) vbus_assert(&bus.bus, 1, VBL_EOI);
            put((uint8_t)raw);
            CHECK(data[end] == raw && dut.action.committed == end);
            step();
            CHECK(dut.action.committed == end+1 && !vbus_level(&bus.bus, VBL_NDAC));
            drop();
        }
        CHECK(dut.action.eoi_terminated && data[2] == 0xa5);
        uint8_t cmd;
        gpib_df_event_t ev;
        CHECK(gpib_poll_device_event(&dut, &cmd) == GPIB_NO_RESULT);
        CHECK(gpib_poll_df_event(&dut, &ev) == GPIB_NO_RESULT);
        result(GPIB_TERM_COMPLETED, 2, false);
        stop();

        watch_start();
        REQUIRE(gpib_device_supply(&dut, data, 2, &txn, &block) == GPIB_OK);
        publish();
        command(0xc5);
        vbus_release(&bus.bus, 1, VBL_ATN);
        for (unsigned end = 0; end < 2; ++end) {
            vbus_assert(&bus.bus, 1, VBL_NDAC);
            wait_dav();
            CHECK(dut.line.sh.state == GPIB_SH_STRS && bus.bus.dio_value[0] == raw);
            CHECK(vbus_level(&bus.bus, VBL_EOI) == (end != 0));
            step();
            CHECK(vbus_level(&bus.bus, VBL_DAV) && bus.bus.dio_value[0] == raw);
            vbus_release(&bus.bus, 1, VBL_NDAC);
            step();
            CHECK(!vbus_level(&bus.bus, VBL_DAV));
        }
        CHECK(!early_release && !bus.bus.dio_active[0]);
        result(GPIB_TERM_COMPLETED, 2, false);
        stop();
    }
}
#endif

void remote_bus(void) {
    poll_order();
    command_wire();
    status_wire();
    identify_wire();
#if GPIB_CFG_ROLE == GPIB_ROLE_DEVICE
    data_wire();
    eos_wire();
#endif
}

static void status_publish(gpib_4882_t *m) {
    REQUIRE(gpib_4882_publish(&dut, m) == GPIB_OK);
    step();
}

static void status_cmd(gpib_4882_t *m, const char *s) {
    REQUIRE(gpib_4882_feed(m, s, strlen(s)));
    status_publish(m);
}

static gpib_4882_trigger_result_t sync_external(void *user, uint32_t ticket) {
    *(uint32_t *)user = ticket;
    return GPIB_4882_TRIGGER_PENDING;
}

/* Drive GET and the DCAS causes as bus commands. The owner maps the
 * resulting typed event to Module E and reports external completion. */
static void sync_clear_bus(uint8_t clear) {
    uint32_t slot, id = 0;
    gpib_4882_sync_t sync = { .tickets = &slot, .capacity = 1,
                              .trigger = sync_external, .user = &id };
    gpib_4882_t m;
    gpib_df_event_t ev;
    start();
    gpib_4882_init(&m, "AC,M,0,V");
    REQUIRE(gpib_4882_bind_sync(&m, &sync));
    command(0x25);
    command(0x08);
    REQUIRE(gpib_poll_df_event(&dut, &ev) == GPIB_OK && ev.kind == GPIB_DF_TRIGGER);
    REQUIRE(gpib_4882_get(&m) && id);
    status_cmd(&m, "*CLS;*ESE 1;*SRE 32;*OPC;*WAI;*ESE 7\n");
    CHECK(gpib_4882_holdoff(&m) && !vbus_level(&bus.bus, VBL_SRQ));
    command(0x3f);
    command(0x04); /* SDC after UNL is not ours */
    CHECK(gpib_poll_df_event(&dut, &ev) == GPIB_NO_RESULT);
    if (clear == 0x04) command(0x25);
    command(clear);
    REQUIRE(gpib_poll_df_event(&dut, &ev) == GPIB_OK &&
            ev.kind == GPIB_DF_CLEAR && ev.origin == clear);
    gpib_4882_device_clear(&m);
    CHECK(!gpib_4882_holdoff(&m) && !gpib_4882_nop(&m));
    REQUIRE(gpib_4882_finish(&m, id, GPIB_4882_COMPLETE));
    status_publish(&m);
    CHECK(m.ese == 1 && !m.esr && !vbus_level(&bus.bus, VBL_SRQ));
    stop();
}

static void sync_poll_bus(void) {
    gpib_4882_t m;
    uint32_t slots[2];
    gpib_4882_sync_t sync = { .tickets = slots, .capacity = 2 };
    start();
    gpib_4882_init(&m, "AC,M,0,V");
    REQUIRE(gpib_4882_bind_sync(&m, &sync));
    uint32_t a = gpib_4882_begin(&m, true);
    uint32_t b = gpib_4882_begin(&m, true);
    status_cmd(&m, "*CLS;*ESE 1;*SRE 32;*OPC\n");
    REQUIRE(gpib_4882_finish(&m, b, GPIB_4882_COMPLETE));
    status_publish(&m);
    CHECK(!vbus_level(&bus.bus, VBL_SRQ));
    status_begin(0);
    wait_dav();
    REQUIRE(gpib_4882_finish(&m, a, GPIB_4882_COMPLETE));
    status_publish(&m);
    status_finish(0);
    CHECK(vbus_level(&bus.bus, VBL_SRQ) && m.esr == 1);
    status_begin(0x60);
    status_finish(0x60);
    CHECK(!vbus_level(&bus.bus, VBL_SRQ));
    status_begin(0x20);
    status_finish(0x20);
    for (unsigned enabled = 0; enabled < 2; ++enabled) {
        a = gpib_4882_begin(&m, true);
        status_cmd(&m, enabled ? "*CLS;*SRE 16;*OPC?\n" : "*CLS;*SRE 0;*OPC?\n");
        CHECK(!gpib_4882_talk_request(&m) && !vbus_level(&bus.bus, VBL_SRQ));
        REQUIRE(gpib_4882_finish(&m, a, GPIB_4882_COMPLETE));
        status_publish(&m);
        CHECK(vbus_level(&bus.bus, VBL_SRQ) == (enabled != 0));
        CHECK(!m.esr && gpib_4882_talk_request(&m) && m.stb == 16);
        if (enabled) {
            status_begin(0x50);
            status_finish(0x50);
        }
        CHECK(m.resp_len == 1 && !memcmp(m.resp, "1\n", 2));
        REQUIRE(gpib_4882_confirm(&m, 1));
        CHECK(m.stb == 16);
        REQUIRE(gpib_4882_confirm(&m, 1));
        status_publish(&m);
        CHECK(!m.stb && !vbus_level(&bus.bus, VBL_SRQ));
    }
    stop();
}

/* ESB has already been polled. A prefix of a suspended reply cannot
 * request service until the module can actually transfer the response. */
void sync_bus(void) {
    sync_clear_bus(0x04);
    sync_clear_bus(0x14);
    sync_poll_bus();
    gpib_4882_t m;
    start();
    gpib_4882_init(&m, "AC,M,0,V");
    status_cmd(&m, "*CLS;*ESE 1;*SRE 48;*OPC\n");
    status_begin(0x60);
    status_finish(0x60);
    CHECK(!vbus_level(&bus.bus, VBL_SRQ));
    gpib_4882_set_pending(&m, true);
    status_cmd(&m, "*ESE?;*OPC?\n");
    CHECK(m.stb == 32 && !gpib_4882_talk_request(&m));
    CHECK(!vbus_level(&bus.bus, VBL_SRQ));
    gpib_4882_set_pending(&m, false);
    status_publish(&m);
    CHECK(vbus_level(&bus.bus, VBL_SRQ));
    status_begin(0x70);
    status_finish(0x70);
    CHECK(m.resp_len == 3 && !memcmp(m.resp, "1;1\n", 4));
    stop();
}

void status_bus(void) {
    gpib_4882_t m;
    start();
    gpib_4882_init(&m, "AC,M,0,V");
    status_cmd(&m, "*CLS;*ESE 1;*SRE 32;*OPC\n");
    CHECK(vbus_level(&bus.bus, VBL_SRQ));
    status_begin(0x60);
    status_finish(0x60);
    CHECK(!vbus_level(&bus.bus, VBL_SRQ));
    CHECK(m.esr == 1 && m.stb == 32 && m.rsv);
    status_publish(&m);
    CHECK(!vbus_level(&bus.bus, VBL_SRQ));
    status_cmd(&m, "*STB?\n");
    CHECK(m.resp_len == 2 && !memcmp(m.resp,"96",2));
    gpib_4882_response_consumed(&m);
    status_publish(&m);
    CHECK(!vbus_level(&bus.bus, VBL_SRQ));
    status_begin(0x20);
    status_finish(0x20);
    CHECK(m.esr == 1 && m.stb == 32);
    stop();

    /* Hold the previous ESB reason active and add MAV during APRS. */
    start();
    gpib_4882_init(&m, "AC,M,0,V");
    status_cmd(&m, "*CLS;*ESE 1;*SRE 48;*OPC\n");
    status_begin(0x60);
    status_cmd(&m, "*ESE?\n");
    CHECK(m.stb == 48 && !vbus_level(&bus.bus, VBL_SRQ));
    status_finish(0x60);
    CHECK(vbus_level(&bus.bus, VBL_SRQ));
    status_begin(0x70);
    status_publish(&m);
    status_finish(0x70);
    CHECK(!vbus_level(&bus.bus, VBL_SRQ));
    CHECK(m.resp_len == 1 && m.resp[0] == '1' && m.esr == 1);
    gpib_4882_response_consumed(&m);
    status_publish(&m);
    CHECK(!vbus_level(&bus.bus, VBL_SRQ));
    stop();

    /* Real local event at DAV, while the old request was caused by
     * an unread response. Do not lose the event or consume the reply. */
    start();
    gpib_4882_init(&m, "AC,M,0,V");
    status_cmd(&m, "*CLS;*ESE 64;*SRE 48;*OPC?\n");
    status_begin(0x50);
    wait_dav();
    gpib_4882_user_request(&m);
    status_publish(&m);
    CHECK(!dut.device_rsv && m.esr == 64 && m.stb == 48);
    status_finish(0x50);
    CHECK(vbus_level(&bus.bus, VBL_SRQ));
    status_begin(0x70);
    status_finish(0x70);
    CHECK(gpib_4882_confirm(&m, 1));
    status_publish(&m);
    CHECK(!vbus_level(&bus.bus, VBL_SRQ) && m.stb == 48);
    CHECK(gpib_4882_confirm(&m, 1));
    status_publish(&m);
    CHECK(!vbus_level(&bus.bus, VBL_SRQ) && m.stb == 32 && m.mss);
    status_begin(0x20);
    status_finish(0x20);
    stop();

    /* Enable an existing status bit, then re-enable it between two
     * publications. A change inside the same ESB is not a new STB bit. */
    start();
    gpib_4882_init(&m, "AC,M,0,V");
    status_cmd(&m, "*CLS;*ESE 65;*OPC\n");
    CHECK(!vbus_level(&bus.bus, VBL_SRQ));
    status_cmd(&m, "*SRE 32\n");
    CHECK(vbus_level(&bus.bus, VBL_SRQ));
    status_begin(0x60);
    CHECK(!dut.device_rsv && m.mss);
    status_finish(0x60);
    gpib_4882_user_request(&m);
    status_publish(&m);
    CHECK(m.esr == 65 && !vbus_level(&bus.bus, VBL_SRQ));
    status_cmd(&m, "*SRE 0;*SRE 32\n");
    CHECK(vbus_level(&bus.bus, VBL_SRQ));
    status_begin(0x60);
    status_finish(0x60);
    status_cmd(&m, "*CLS;*OPC\n");
    CHECK(vbus_level(&bus.bus, VBL_SRQ));
    status_cmd(&m, "*ESE 0\n");
    CHECK(!vbus_level(&bus.bus, VBL_SRQ) && m.esr == 1);
    stop();

    /* A negative poll must stay negative. A late local user request
     * while DAV is asserted becomes visible after SPAS. */
    start();
    gpib_4882_init(&m, "AC,M,0,V");
    status_cmd(&m, "*CLS;*ESE 64;*SRE 32\n");
    status_begin(0);
    wait_dav();
    gpib_4882_user_request(&m);
    status_publish(&m);
    CHECK(!vbus_level(&bus.bus, VBL_SRQ) && bus.bus.dio_value[0] == 0);
    status_finish(0);
    CHECK(vbus_level(&bus.bus, VBL_SRQ));

    /* A new reason arrives in APRS, then disappears along with MSS. */
    status_begin(0x60);
    status_cmd(&m, "*SRE 48;*ESE?\n");
    CHECK(!dut.device_rsv && m.mss);
    status_cmd(&m, "*CLS\n");
    CHECK(!m.mss && !m.reqt);
    status_finish(0x60);
    CHECK(!vbus_level(&bus.bus, VBL_SRQ));
    status_begin(0);
    status_finish(0);
    stop();

    /* Failed publish must not consume reqt. A transition after the data
     * handshake but before ATN must also survive the end of APRS. */
    start();
    gpib_4882_init(&m, "AC,M,0,V");
    status_cmd(&m, "*CLS;*ESE 1;*SRE 48;*OPC\n");
    status_begin(0x60);
    wait_dav();
    vbus_release(&bus.bus, 1, VBL_NDAC);
    step();
    REQUIRE(!vbus_level(&bus.bus, VBL_DAV) && dut.sr.state == GPIB_SR_APRS);
    REQUIRE(gpib_4882_feed(&m, "*OPC?\n", 6));
    CHECK(gpib_4882_publish(NULL, &m) == GPIB_INVALID_ARGUMENT && m.reqt);
    CHECK(gpib_4882_stb_dirty(&m) && m.reqt);
    REQUIRE(gpib_4882_publish(&dut, &m) == GPIB_OK);
    CHECK(!m.reqt && !dut.device_rsv);
    command(0x19);
    command(0x5f);
    CHECK(vbus_level(&bus.bus, VBL_SRQ));
    stop();
}

void suite_async(void) {
    idle_burst();
    for (unsigned mask = 0; mask < 4; ++mask)
        serial_abort((mask & 1u) != 0, (mask & 2u) != 0);
#if GPIB_CFG_ROLE == GPIB_ROLE_DEVICE
    for (unsigned i = 0; i < 3; ++i) {
        publish_during_poll(false, i);
        publish_during_poll(true, i);
    }
    for (enum cut cause = ATN; cause <= DEADLINE; ++cause) {
        tx_cut(cause, false);
        tx_cut(cause, true);
        rx_cut(cause, false);
        rx_cut(cause, true);
    }
    next_sink(false);
    next_sink(true);
    overlap();
    canceled_sink();
#else
    ifc_on_tct(false);
    ifc_on_tct(true);
    for (unsigned mode = 0; mode < 4; ++mode)
        revoke(mode);
#endif
}
