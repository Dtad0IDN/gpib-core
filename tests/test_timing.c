#include "gpib/gpib.h"
#include "gpib/gpib_storage.h"
#include "../src/gpib_internal.h"
#include "mock_bus.h"
#include "test_util.h"

/* IEEE 488.1-1987 Table 39. The core sees floor(ns / 1000) only.
 * Advance physical time independently of snapshots and driver calls.
 * All delays are injected, never a measurement of host CPU speed. */
GPIB_CONTEXT_STORAGE_DEFINE(dut);
static shared_bus_t bus;
static bus_port_t port;
static gpib_handle_t txn, block;
static uint64_t ns, epoch, drive_lag, data_lag;
static bool (*sample)(void *, gpib_line_snap_t *);
static void (*lines)(void *, const gpib_line_drive_t *);
static void (*data)(void *, const uint8_t *);

static uint64_t clock_us(void *user) {
    (void)user;
    return epoch + ns / 1000u;
}

static bool read_at(void *user, gpib_line_snap_t *snap) {
    if (!sample(user, snap)) return false;
    snap->now_us = clock_us(user);
    return true;
}

static void drive_at(void *user, const gpib_line_drive_t *req) {
    ns += drive_lag;
    drive_lag = 0;
    lines(user, req);
}

static void data_at(void *user, const uint8_t *byte) {
    ns += data_lag;
    data_lag = 0;
    data(user, byte);
}

static bool level(vbus_line_t line) {
    return vbus_level(&bus.bus, line);
}

static void set(vbus_line_t line, bool active) {
    if (active) vbus_assert(&bus.bus, 1, line);
    else vbus_release(&bus.bus, 1, line);
}

static void start(bool sc, uint64_t base) {
    ns = drive_lag = data_lag = 0;
    epoch = base;
    shared_bus_init(&bus);
    bus_port_init(&port, &bus, 0);
    vbus_attach_as(&bus.bus, 1);
    sample = port.base.read_lines;
    lines = port.base.drive;
    data = port.base.drive_data;
    port.base.read_lines = read_at;
    port.base.drive = drive_at;
    port.base.drive_data = data_at;
    port.base.now_us = clock_us;
    gpib_init_params_t init = { .system_controller = sc, .port = &port.base,
        .pp_capable = !sc, .own_address.primary = 5 };
    REQUIRE(gpib_init(&dut, &init) == GPIB_OK);
    REQUIRE(gpib_start(&dut) == GPIB_OK);
}

static void run(void) {
    REQUIRE(gpib_process(&dut) == GPIB_OK);
}

static void stop(void) {
    CHECK(bus.bus.conflicts == 0);
    REQUIRE(gpib_request_shutdown(&dut) == GPIB_OK);
    run();
    REQUIRE(gpib_deinit(&dut) == GPIB_OK);
}

static void ready(uint64_t base) {
    start(true, base - GPIB_CFG_T8_STRICT_US);
    run();
    run();
    REQUIRE(level(VBL_IFC));
    ns = (uint64_t)GPIB_CFG_T8_STRICT_US * 1000;
    for (unsigned i = 0; i < 6; ++i) run();
    REQUIRE(dut.line.ctrl.main == GPIB_C_CACS && level(VBL_ATN));
}

static void complete(gpib_term_reason_t why) {
    gpib_result_t r;
    run();
    REQUIRE(gpib_result_peek(&dut, txn, &r) == GPIB_OK);
    CHECK(r.reason == why);
    REQUIRE(gpib_result_ack(&dut, block) == GPIB_OK);
    REQUIRE(gpib_result_ack(&dut, txn) == GPIB_OK);
}

/* T1. DIO becomes stable at the end of a tick. The next sample can
 * still be in the same tick, even though SGNS and SDYS are distinct. */
static void source(uint64_t base, unsigned phase) {
    ready(base);
    set(VBL_NDAC, true);
    uint8_t cmd = 0x14;
    REQUIRE(gpib_send_commands(&dut, &cmd, 1, &txn, &block) == GPIB_OK);
    data_lag = phase;
    run();
    REQUIRE(bus.bus.dio_active[0] && bus.bus.dio_value[0] == cmd);
    uint64_t stable = ns;
    CHECK(!level(VBL_DAV));
    ns = stable - phase + 2000;
    run();
    CHECK(ns - stable >= 2000 || !level(VBL_DAV));
    ns = stable - phase + (uint64_t)GPIB_CFG_T1_SOURCE_US * 1000;
    run();
    CHECK(ns - stable >= 2000 && level(VBL_DAV));
    set(VBL_NDAC, false);
    complete(GPIB_TERM_COMPLETED);
    stop();
}

/* T3 for a received command, including a one-tick counter wrap.
 * The application observes a single capture even if DAV stays true. */
static void accept(void) {
    start(false, UINT64_MAX);
    set(VBL_ATN, true);
    run();
    run();
    REQUIRE(!level(VBL_NRFD) && level(VBL_NDAC));
    ns = 999;
    vbus_drive_dio(&bus.bus, 1, 0x14);
    set(VBL_DAV, true);
    for (unsigned i = 0; i < 5; ++i) run();
    CHECK(dut.line.ah.state == GPIB_AH_ACDS && level(VBL_NDAC));
    ++ns;
    run();
    CHECK(dut.line.ah.state == GPIB_AH_AWNS && !level(VBL_NDAC));
    uint8_t cmd;
    CHECK(gpib_poll_device_event(&dut, &cmd) == GPIB_OK && cmd == 0x14);
    CHECK(gpib_poll_device_event(&dut, &cmd) == GPIB_NO_RESULT);
    set(VBL_DAV, false);
    vbus_release_dio(&bus.bus, 1);
    run();
    CHECK(level(VBL_NDAC));
    stop();
}

/* T8 starts at the physical edge. The first snapshot is old when
 * drive() returns. Its subtraction must not simulate a timer wrap. */
static void ifc(uint64_t base) {
    start(true, base);
    run();
    drive_lag = 150999;
    run();
    REQUIRE(level(VBL_IFC));
    uint64_t rise = ns;
    run();
    CHECK(level(VBL_IFC));
    ns += 100000;
    run();
    run();
    CHECK(level(VBL_IFC));
    ns = rise + (uint64_t)GPIB_CFG_T8_STRICT_US * 1000;
    run();
    run();
    CHECK(!level(VBL_IFC));
    stop();
}

static void ren(uint64_t base) {
    ready(base);
    REQUIRE(gpib_remote_enable(&dut, true) == GPIB_OK);
    run();
    ns += (uint64_t)GPIB_CFG_T8_STRICT_US * 1000;
    run();
    run();
    REQUIRE(level(VBL_REN));
    REQUIRE(gpib_remote_enable(&dut, false) == GPIB_OK);
    run(); /* request sampled, previous value still on the wire */
    REQUIRE(gpib_remote_enable(&dut, true) == GPIB_OK);
    drive_lag = 207999;
    run();
    REQUIRE(!level(VBL_REN));
    uint64_t fall = ns;
    run();
    run();
    CHECK(!level(VBL_REN));
    ns = fall + 100000;
    run();
    run();
    CHECK(!level(VBL_REN));
    ns = fall + (uint64_t)GPIB_CFG_T8_STRICT_US * 1000;
    run();
    run();
    CHECK(level(VBL_REN));
    stop();
}

/* T6 and T9 on opposite edges of one IDY pulse. */
static void poll_edges(uint64_t base, bool cancel) {
    ready(base);
    REQUIRE(gpib_parallel_poll(&dut, &txn, &block) == GPIB_OK);
    REQUIRE(gpib_executor_try_publish(&dut));
    REQUIRE(gpib_executor_step(&dut));
    drive_lag = 30999;
    REQUIRE(gpib_executor_step(&dut));
    REQUIRE(level(VBL_ATN) && level(VBL_EOI));
    uint64_t rise = ns;
    if (cancel) {
        REQUIRE(gpib_request_cancel(&dut, txn) == GPIB_OK);
        CHECK(!gpib_executor_step(&dut));
        CHECK(level(VBL_ATN) && !level(VBL_EOI));
        complete(GPIB_TERM_CANCELED);
        stop();
        return;
    }
    ns = rise + (uint64_t)(GPIB_CFG_T6_SETTLE_US - 1u) * 1000;
    bool waiting = gpib_executor_step(&dut);
    CHECK(waiting && level(VBL_EOI) && dut.line.ctrl.main == GPIB_C_CPWS);
    if (waiting) {
        vbus_pp_drive(&bus.bus, 1, 0x42);
        ns += 1000;
        drive_lag = 10999;
        CHECK(!gpib_executor_step(&dut));
        vbus_pp_release(&bus.bus, 1);
        CHECK(ns - rise >= 2000 && level(VBL_ATN) && !level(VBL_EOI));
        CHECK(dut.line.ctrl.main == GPIB_C_CAWS);
        run();
        CHECK(dut.line.ctrl.main == GPIB_C_CAWS);
        ns += 2000;
        run();
        CHECK(dut.line.ctrl.main == GPIB_C_CAWS);
        ns += 1000;
        run();
        CHECK(dut.line.ctrl.main == GPIB_C_CACS);
        gpib_result_t r;
        REQUIRE(gpib_result_peek(&dut, txn, &r) == GPIB_OK);
        CHECK(r.stb == 0x42);
    }
    complete(GPIB_TERM_COMPLETED);
    stop();
}

/* Table 39 lower-case limits. The fixture injects the latency of a
 * single externally visible edge. The independent nanosecond clock
 * distinguishes pass/fail examples that have the same core timestamp.
 * This only verifies logical reaction and the test oracle. */
static void responses(unsigned lag) {
    start(false, 0);
    dut.line.ln.state = GPIB_L_LACS;
    dut.line.addr.lads = true;
    set(VBL_ATN, true);
    uint64_t edge = ns;
    drive_lag = lag;
    run();
    CHECK(dut.line.ln.state == GPIB_L_LADS && level(VBL_NRFD) && level(VBL_NDAC));
    CHECK((ns - edge <= 200) == (lag <= 200)); /* t2 */
    CHECK(clock_us(NULL) == 0);

    dut.pp.state = GPIB_PP_PPSS;
    dut.pp.sense = false;
    dut.pp.dio_line = 2;
    for (unsigned i = 0; i < 2; ++i) {
        set(VBL_EOI, !i);
        edge = ns;
        data_lag = lag;
        run();
        CHECK(bus.bus.pp_active[0] == !i);
        CHECK(dut.pp.state == (i ? GPIB_PP_PPSS : GPIB_PP_PPAS));
        CHECK((ns - edge <= 200) == (lag <= 200)); /* t5, both edges */
    }
    stop();
}

static void clear_response(unsigned lag) {
    start(false, 0);
    /* Seed a non-system CIC with an addressed listener and REN. */
    dut.line.ctrl.main = GPIB_C_CACS;
    dut.line.ln.state = GPIB_L_LADS;
    dut.rl.state = GPIB_RL_REMS;
    set(VBL_REN, true);
    run();
    REQUIRE(level(VBL_ATN));
    set(VBL_REN, false);
    set(VBL_IFC, true);
    uint64_t edge = ns;
    drive_lag = lag;
    run();
    CHECK(!level(VBL_ATN) && dut.line.ctrl.main == GPIB_C_CIDS);
    CHECK(dut.line.ln.state == GPIB_L_LIDS && dut.rl.state == GPIB_RL_LOCS);
    CHECK((ns - edge < 100000) == (lag < 100000)); /* t4 */
    set(VBL_IFC, false);
    stop();
}

/* T10, T7, T9. One expensive drive per transition and a fast next
 * sample. State changes alone must not count as bus settling time. */
static void takeover(uint64_t base) {
    start(false, base);
    dut.line.ctrl.main = GPIB_C_CSBS;
    dut.line.ln.state = GPIB_L_LACS;
    dut.line.addr.lads = true;
    dut.line.ah.state = GPIB_AH_ANRS;
    REQUIRE(gpib_take_control_sync(&dut, &txn, &block) == GPIB_OK);
    REQUIRE(gpib_executor_try_publish(&dut));
    REQUIRE(gpib_executor_step(&dut));
    static const gpib_c_state_t states[] = {
        GPIB_C_CSHS, GPIB_C_CSWS, GPIB_C_CAWS, GPIB_C_CACS
    };
    static const unsigned ticks[] = {3, 2, 3};
    static const unsigned minimum_ns[] = {1500, 500, 1500};
    for (unsigned i = 0; i < 3; ++i) {
        drive_lag = 9000 + (i == 0 ? 999 : 0);
        REQUIRE(gpib_executor_step(&dut));
        uint64_t start_ns = ns;
        CHECK(dut.line.ctrl.main == states[i]);
        CHECK(level(VBL_ATN) == (i != 0));
        CHECK(!level(VBL_DAV) && !bus.bus.dio_active[0]);
        CHECK(dut.line.ctrl.main_start_us == clock_us(NULL));
        CHECK(dut.line.ctrl.main_deadline == clock_us(NULL) + ticks[i]);
        ns += (ticks[i] - 1u) * 1000;
        REQUIRE(gpib_executor_step(&dut));
        CHECK(dut.line.ctrl.main == states[i] && level(VBL_ATN) == (i != 0));
        ++ns;
        CHECK(ns - start_ns >= minimum_ns[i]);
        if (i != 2) ns += 999; /* restore phase for next slow callback */
    }
    REQUIRE(gpib_executor_step(&dut));
    CHECK(dut.line.ctrl.main == states[3]);
    complete(GPIB_TERM_COMPLETED);
    stop();
}

/* A missing EOI invalidates the observed T6 interval even at expiry.
 * Exercise the retry and its bound without looping 100000 times. */
static void poll_gap(bool fault) {
    ready(0);
    REQUIRE(gpib_parallel_poll(&dut, &txn, &block) == GPIB_OK);
    REQUIRE(gpib_executor_try_publish(&dut));
    REQUIRE(gpib_executor_step(&dut));
    REQUIRE(gpib_executor_step(&dut));
    REQUIRE(level(VBL_EOI));
    vbus_release(&bus.bus, 0, VBL_EOI);
    ns += (uint64_t)GPIB_CFG_T6_SETTLE_US * 1000;
    if (fault) {
        dut.line.idy_rounds = 100000;
        CHECK(!gpib_executor_step(&dut));
        CHECK(level(VBL_ATN) && !level(VBL_EOI));
        complete(GPIB_TERM_FAULT);
    } else {
        drive_lag = 7000;
        REQUIRE(gpib_executor_step(&dut));
        CHECK(dut.line.ctrl.main == GPIB_C_CPWS && level(VBL_EOI));
        ns += (uint64_t)(GPIB_CFG_T6_SETTLE_US - 1u) * 1000;
        REQUIRE(gpib_executor_step(&dut));
        CHECK(dut.line.ctrl.main == GPIB_C_CPWS);
        ns += 1000;
        CHECK(!gpib_executor_step(&dut));
        complete(GPIB_TERM_COMPLETED);
    }
    stop();
}

void suite_timing(void) {
    responses(199);
    responses(200);
    responses(201);
    clear_response(99999);
    clear_response(100000);
    clear_response(100001);
    poll_gap(false);
    poll_gap(true);
    takeover(0);
    takeover(UINT64_MAX - 10u);
    takeover(UINT64_MAX - 22u);
    takeover(UINT64_MAX - 33u);
    for (unsigned wrap = 0; wrap < 2; ++wrap) {
        uint64_t base = wrap ? UINT64_MAX - 1u : 0;
        source(base, 0);
        source(base, 999);
        ifc(base - 150u);
        ren(base - GPIB_CFG_T8_STRICT_US - 207u);
        poll_edges(base - 30u, false);
        poll_edges(base - 30u, true);
    }
    accept();
}
