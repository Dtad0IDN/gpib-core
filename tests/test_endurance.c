/* Reproducible fault injection. Public owner calls, a virtual line port
 * and white-box counter presets where a full 32-bit run is impractical. */
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "gpib/gpib_protocols.h"
#include "../src/gpib_internal.h"
#include "mock_bus.h"
#include "test_util.h"

GPIB_CONTEXT_STORAGE_DEFINE(dut);
static shared_bus_t bus;
static bus_port_t port;
static gpib_port_event_t fifo[GPIB_CFG_DEVICE_EVENTS+16];
static unsigned head, tail;
static uint32_t seed, rng;

static uint32_t random_word(void) {
    rng ^= rng << 13;
    rng ^= rng >> 17;
    rng ^= rng << 5;
    return rng;
}

static bool poll(void *user, gpib_port_event_t *ev) {
    (void)user;
    if (head == tail) return false;
    *ev = fifo[head++];
    if (head == tail) head = tail = 0;
    return true;
}

static void push(uint8_t kind, uint16_t tag, uint8_t data) {
    if (tail == sizeof(fifo)/sizeof(*fifo)) REQUIRE(false);
    fifo[tail++] = (gpib_port_event_t){.type=kind, .tag=tag, .data=data};
}

static void step(gpib_context_t *ctx) {
    if (gpib_process(ctx) != GPIB_OK) REQUIRE(false);
}

static void pump(unsigned n) {
    while (n--) step(&dut);
}

static void start(void) {
    shared_bus_init(&bus);
    bus_port_init(&port,&bus,0);
    vbus_attach_as(&bus.bus,1);
    port.base.poll_event = poll;
    head = tail = 0;
    gpib_init_params_t p = {.port=&port.base,.own_address.primary=5};
    REQUIRE(gpib_init(&dut,&p) == GPIB_OK);
    REQUIRE(gpib_start(&dut) == GPIB_OK);
}

static void stop(gpib_context_t *ctx) {
    gpib_status_info_t s;
    REQUIRE(gpib_query_status(ctx,&s) == GPIB_OK);
    CHECK(!s.open_transactions && !s.accepted_blocks && !s.unacked_results);
    CHECK(!bus.bus.conflicts);
    REQUIRE(gpib_request_shutdown(ctx) == GPIB_OK);
    step(ctx);
    REQUIRE(gpib_deinit(ctx) == GPIB_OK);
}

typedef struct pair { gpib_handle_t t,b; } pair_t;
static const gpib_request_t tx = {.kind=GPIB_REQ_DEV_TX,.tx_data="A",.tx_len=1};

static pair_t submit(uint64_t deadline) {
    gpib_request_t q = tx;
    pair_t h;
    q.deadline_us = deadline;
    REQUIRE(gpib_submit(&dut,&q,&h.t,&h.b) == GPIB_OK);
    return h;
}

static void take(gpib_handle_t h, gpib_term_reason_t reason) {
    gpib_result_t r;
    REQUIRE(gpib_result_peek(&dut,h,&r) == GPIB_OK);
    CHECK(r.reason == reason && !r.bytes_confirmed && !r.last_byte_uncertain);
    REQUIRE(gpib_result_ack(&dut,h) == GPIB_OK);
}

static void retirement(void) {
    start();
    dut.block[0].generation = UINT32_MAX;
    dut.txn[0].generation = UINT32_MAX;
    pair_t h = submit(0);
    REQUIRE(h.b.generation == UINT32_MAX && h.t.generation == UINT32_MAX);
    REQUIRE(gpib_request_cancel(&dut,h.t) == GPIB_OK);
    take(h.t,GPIB_TERM_CANCELED);
    take(h.b,GPIB_TERM_NOT_STARTED);
    gpib_fault_snapshot_t snap;
    REQUIRE(gpib_get_fault_snapshot(&dut,&snap) == GPIB_OK);
    CHECK(!snap.accepted_blocks && !snap.unacked_blocks && !snap.quarantined_blocks);
    h.b.generation = 0;
    CHECK(gpib_result_ack(&dut,h.b) == GPIB_INVALID_HANDLE);
    pair_t next = submit(0);
    CHECK(next.b.slot != h.b.slot && next.t.slot != h.t.slot);
    REQUIRE(gpib_request_cancel(&dut,next.t) == GPIB_OK);
    take(next.b,GPIB_TERM_NOT_STARTED);
    take(next.t,GPIB_TERM_CANCELED);
    stop(&dut);
}

static void capacity(void) {
    start();
    gpib_handle_t bad = {0};
    gpib_status_t rc = gpib_submit(&dut,&tx,&bad,&bad);
    CHECK(rc == GPIB_INVALID_ARGUMENT);
    if (rc == GPIB_OK) { /* recover the overwritten handle to drain the fixture */
        gpib_handle_t t = gpib_make_handle(&dut,GPIB_HANDLE_TXN,0,dut.txn[0].generation);
        REQUIRE(gpib_request_cancel(&dut,t) == GPIB_OK);
        take(bad,GPIB_TERM_NOT_STARTED);
        take(t,GPIB_TERM_CANCELED);
    }
    pair_t all[GPIB_CFG_MAX_BLOCKS];
    for (unsigned i=0; i<GPIB_CFG_MAX_BLOCKS; ++i) {
        all[i] = submit(0);
        REQUIRE(gpib_request_cancel(&dut,all[i].t) == GPIB_OK);
        take(all[i].t,GPIB_TERM_CANCELED);
    }
    gpib_handle_t t = {0}, b = {0};
    CHECK(gpib_submit(&dut,&tx,&t,&b) == GPIB_BUSY_RESOURCES);
    CHECK(!t.kind && !b.kind);
    for (unsigned i=GPIB_CFG_MAX_BLOCKS; i; --i) take(all[i-1].b,GPIB_TERM_NOT_STARTED);
    pair_t held[GPIB_CFG_MAX_OPERATIONS];
    for (unsigned i=0; i<GPIB_CFG_MAX_OPERATIONS; ++i) {
        held[i] = submit(0);
        REQUIRE(gpib_request_cancel(&dut,held[i].t) == GPIB_OK);
        take(held[i].b,GPIB_TERM_NOT_STARTED);
    }
    CHECK(gpib_submit(&dut,&tx,&t,&b) == GPIB_BUSY_RESOURCES);
    for (unsigned i=0; i<GPIB_CFG_MAX_OPERATIONS; ++i) take(held[i].t,GPIB_TERM_CANCELED);
    stop(&dut);
}

static void irq_burst(void) {
    start();
    pair_t h = submit(0);
    pump(1);
    uint16_t tag = dut.action.generation;
    push(GPIB_PEVT_DEADLINE,tag,0);
    push(GPIB_PEVT_DEADLINE,tag,0);
    push(GPIB_PEVT_SRQ,tag,0);
    push(GPIB_PEVT_DEVICE_CMD,tag,0x14);
    pump(4);
    take(h.b,GPIB_TERM_TIMEOUT);
    take(h.t,GPIB_TERM_TIMEOUT);
    CHECK(gpib_take_srq(&dut) == GPIB_NO_RESULT);
    uint8_t byte;
    CHECK(gpib_poll_device_event(&dut,&byte) == GPIB_NO_RESULT);
    gpib_fault_snapshot_t snap;
    REQUIRE(gpib_get_fault_snapshot(&dut,&snap) == GPIB_OK);
    CHECK(snap.dropped_stale_events == 3 && !snap.srq_events);
    push(GPIB_PEVT_SRQ,0,0);
    push(GPIB_PEVT_SRQ,0,0);
    for (unsigned i=0; i<GPIB_CFG_DEVICE_EVENTS+9; ++i)
        push(GPIB_PEVT_DEVICE_CMD,0,(uint8_t)i);
    pump(GPIB_CFG_DEVICE_EVENTS+16);
    CHECK(gpib_take_srq(&dut) == GPIB_OK && gpib_take_srq(&dut) == GPIB_NO_RESULT);
    REQUIRE(gpib_get_fault_snapshot(&dut,&snap) == GPIB_OK);
    CHECK(snap.srq_events == 2 && snap.device_events_dropped == 9);
    for (unsigned i=0; i<GPIB_CFG_DEVICE_EVENTS; ++i) {
        REQUIRE(gpib_poll_device_event(&dut,&byte) == GPIB_OK);
        CHECK(byte == (uint8_t)(i + 9u));
    }
    CHECK(gpib_poll_device_event(&dut,&byte) == GPIB_NO_RESULT);
    stop(&dut);
}

static void address(uint8_t byte) {
    vbus_assert(&bus.bus,1,VBL_ATN);
    pump(4);
    REQUIRE(!vbus_level(&bus.bus,VBL_NRFD) && vbus_level(&bus.bus,VBL_NDAC));
    vbus_drive_dio(&bus.bus,1,byte);
    vbus_assert(&bus.bus,1,VBL_DAV);
    pump(2);
    REQUIRE(!vbus_level(&bus.bus,VBL_NDAC));
    vbus_release(&bus.bus,1,VBL_DAV);
    vbus_release_dio(&bus.bus,1);
    pump(2);
    vbus_release(&bus.bus,1,VBL_ATN);
    pump(2);
}

static void stalled(vbus_line_t line) {
    start();
    uint8_t data[3] = {0,0,0xa5};
    gpib_request_t req = {.kind=GPIB_REQ_DEV_RX,.rx_data=data,.rx_cap=2};
    bool rx = line == VBL_DAV;
    if (!rx) req = tx;
    req.deadline_us = bus.now_us+1000;
    pair_t h;
    REQUIRE(gpib_submit(&dut,&req,&h.t,&h.b) == GPIB_OK);
    address(rx ? 0x25 : 0x45);
    if (rx) vbus_drive_dio(&bus.bus,1,0x52);
    else vbus_assert(&bus.bus,1,VBL_NDAC);
    vbus_assert(&bus.bus,1,line);
    pump(10);
    REQUIRE(vbus_level(&bus.bus,VBL_DAV) == (line != VBL_NRFD));
    gpib_result_t r;
    REQUIRE(gpib_result_peek(&dut,h.t,&r) == GPIB_NO_RESULT);
    for (unsigned i=0; i<200 && gpib_result_peek(&dut,h.t,&r)==GPIB_NO_RESULT; ++i)
        step(&dut);
    REQUIRE(gpib_result_peek(&dut,h.t,&r) == GPIB_OK);
    CHECK(r.reason == GPIB_TERM_TIMEOUT && bus.now_us >= req.deadline_us);
    CHECK(r.bytes_confirmed == (rx ? 1u : 0u));
    CHECK(r.last_byte_uncertain == (line == VBL_NDAC));
    CHECK(!bus.bus.dio_active[0] && !(bus.bus.assert_mask[0] & (1u<<VBL_DAV)));
    CHECK(data[0] == (rx ? 0x52 : 0) && !data[1] && data[2]==0xa5);
    REQUIRE(gpib_result_ack(&dut,h.b) == GPIB_OK);
    REQUIRE(gpib_result_ack(&dut,h.t) == GPIB_OK);
    vbus_release(&bus.bus,1,line);
    vbus_release(&bus.bus,1,VBL_NDAC);
    vbus_release_dio(&bus.bus,1);
    pump(4);
    address(0x3f);
    h = submit(0);
    address(0x45);
    vbus_assert(&bus.bus,1,VBL_NDAC);
    pump(2);
    REQUIRE(vbus_level(&bus.bus,VBL_DAV));
    uint8_t byte;
    CHECK(vbus_dio_level(&bus.bus,&byte)==0 && byte=='A');
    vbus_release(&bus.bus,1,VBL_NDAC);
    pump(4);
    REQUIRE(gpib_result_peek(&dut,h.t,&r)==GPIB_OK);
    CHECK(r.reason==GPIB_TERM_COMPLETED && r.bytes_confirmed==1 && !r.last_byte_uncertain);
    REQUIRE(gpib_result_ack(&dut,h.t) == GPIB_OK);
    REQUIRE(gpib_result_ack(&dut,h.b) == GPIB_OK);
    stop(&dut);
}

static void clock_edge(uint64_t before) {
    start();
    bus.now_us = before;
    uint64_t deadline = before + 120;
    pair_t a = submit(deadline), b = submit(deadline);
    pump(1);
    gpib_result_t r;
    REQUIRE(gpib_result_peek(&dut,a.t,&r) == GPIB_NO_RESULT);
    CHECK(gpib_result_peek(&dut,b.t,&r) == GPIB_NO_RESULT);
    bus.now_us = deadline;
    pump(2);
    take(a.b,GPIB_TERM_TIMEOUT);
    take(a.t,GPIB_TERM_TIMEOUT);
    take(b.b,GPIB_TERM_NOT_STARTED);
    take(b.t,GPIB_TERM_TIMEOUT);
    stop(&dut);
}

/* One live context, no restart, no skipped publications. An event from
 * the preceding generation is always stale, even across 65535 -> 1. */
static void soak(void) {
    start();
    bus.now_us = UINT32_MAX - 100;
    uint16_t prev = 0;
    unsigned wraps = 0;
    gpib_handle_t first = {0};
    for (unsigned i=0; i<70000; ++i) {
        pair_t h;
        uint64_t deadline = bus.now_us + 200;
        gpib_request_t q = tx;
        q.deadline_us = deadline;
        if (gpib_submit(&dut,&q,&h.t,&h.b) != GPIB_OK) REQUIRE(false);
        if (!i) first = h.b;
        if (prev) push(GPIB_PEVT_IFC,prev,0);
        pump(1);
        uint16_t tag = dut.action.generation;
        if (prev == UINT16_MAX && tag == 1) ++wraps;
        unsigned mode = random_word()%4;
        if (mode == 0 || mode == 1) {
            if (mode == 1) bus.now_us = deadline;
            if (gpib_request_cancel(&dut,h.t) != GPIB_OK) REQUIRE(false);
        } else if (mode == 2) bus.now_us = deadline;
        else push(GPIB_PEVT_DEADLINE,tag,0);
        pump(2);
        gpib_result_t t,b;
        gpib_term_reason_t want = mode < 2 ? GPIB_TERM_CANCELED : GPIB_TERM_TIMEOUT;
        if (!tag || tag == prev || gpib_result_peek(&dut,h.t,&t) != GPIB_OK ||
            gpib_result_peek(&dut,h.b,&b) != GPIB_OK || t.reason != want || b.reason != want ||
            t.bytes_confirmed || b.bytes_confirmed || t.last_byte_uncertain || b.last_byte_uncertain ||
            gpib_result_ack(&dut,h.b) != GPIB_OK || gpib_result_ack(&dut,h.t) != GPIB_OK) {
            fprintf(stderr,"seed=%u iteration=%u mode=%u\n",(unsigned)seed,i,mode);
            REQUIRE(false);
        }
        prev = tag;
    }
    CHECK(wraps == 1 && bus.now_us > UINT32_MAX);
    CHECK(dut.dropped_stale_events == 69999);
    CHECK(gpib_result_ack(&dut,first) == GPIB_INVALID_HANDLE);
    stop(&dut);
}

#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
GPIB_CONTEXT_STORAGE_DEFINE(a);
GPIB_CONTEXT_STORAGE_DEFINE(b);
GPIB_CONTEXT_STORAGE_DEFINE(c);
GPIB_CONTEXT_STORAGE_DEFINE(d);
static gpib_context_t *const nodes[] = {&a,&b,&c,&d};
static bus_port_t ports[4];
static gpib_4882_t modules[2];

static void tick(void) {
    unsigned first = random_word()%4;
    for (unsigned i=0; i<4; ++i) step(nodes[(first+i)%4]);
}

static void exchange(unsigned owner, gpib_request_t req, unsigned index) {
    gpib_context_t *ctx = nodes[owner];
    req.deadline_us = bus.now_us+10000;
    gpib_handle_t t,h;
    REQUIRE(gpib_submit(ctx,&req,&t,&h) == GPIB_OK);
    gpib_result_t r;
    for (unsigned i=0; i<3000 && gpib_result_peek(ctx,t,&r)==GPIB_NO_RESULT; ++i) tick();
    REQUIRE(gpib_result_peek(ctx,t,&r) == GPIB_OK);
    if (r.reason != GPIB_TERM_COMPLETED)
        fprintf(stderr,"seed=%u step=%u CIC=%u kind=%u reason=%u\n",
                (unsigned)seed,index,owner,(unsigned)req.kind,(unsigned)r.reason);
    REQUIRE(r.reason == GPIB_TERM_COMPLETED);
    REQUIRE(gpib_result_ack(ctx,h) == GPIB_OK);
    REQUIRE(gpib_result_ack(ctx,t) == GPIB_OK);
    for (unsigned i=0; i<12; ++i) tick();
    CHECK(!bus.bus.conflicts);
}

static void network(void) {
    shared_bus_init(&bus);
    for (unsigned i=0; i<4; ++i) {
        bus_port_init(&ports[i],&bus,(int)i);
        gpib_init_params_t p = {.port=&ports[i].base,.own_address.primary=(uint8_t)(i+1),
                                .system_controller=i==0};
        REQUIRE(gpib_init(nodes[i],&p) == GPIB_OK);
        if (i>=2) {
            gpib_4882_init(&modules[i-2],"A,B,0,V");
            REQUIRE(gpib_4882_bind_device(nodes[i],&modules[i-2]) == GPIB_OK);
        }
        REQUIRE(gpib_start(nodes[i]) == GPIB_OK);
    }
    for (unsigned i=0; i<150; ++i) tick();
    unsigned owner = 0;
    uint8_t expected[2] = {0,0};
    const gpib_address_t listeners[] = {{3,0,false},{4,0,false}};
    for (unsigned i=0; i<512; ++i) {
        unsigned mask = random_word()%3+1;
        uint8_t value = (uint8_t)random_word();
        char cmd[16];
        int n = snprintf(cmd,sizeof(cmd),"*ESE %u",(unsigned)value);
        REQUIRE(n>0 && (size_t)n<sizeof(cmd));
        gpib_request_t q = {.kind=GPIB_REQ_SEND,.tx_data=cmd,.tx_len=(size_t)n,
            .listeners=&listeners[mask==2],.listener_count=mask==3 ? 2 : 1};
        exchange(owner,q,i);
        for (unsigned k=0; k<2; ++k) {
            if (mask & (1u<<k)) expected[k] = value;
            REQUIRE(modules[k].ese == expected[k] && modules[k].esr == 128);
        }
        if (i%4 == 3) {
            gpib_request_t pass = {.kind=GPIB_REQ_TCT,.address.primary=(uint8_t)(2-owner)};
            exchange(owner,pass,i);
            owner ^= 1;
            REQUIRE(nodes[owner]->line.ctrl.main == GPIB_C_CACS);
            CHECK(nodes[owner^1]->line.ctrl.main == GPIB_C_CIDS);
            for (unsigned j=0; j<4; ++j) {
                CHECK(!!(bus.bus.assert_mask[j] & (1u<<VBL_ATN)) == (j == owner));
                uint8_t byte;
                while (gpib_poll_device_event(nodes[j],&byte) == GPIB_OK) CHECK(byte==9);
            }
        }
    }
    /* Absolute protocol deadlines use the same domain as the executor. */
    gpib_protocol_t job;
    gpib_protocol_plan_t plan = {.kind=GPIB_PASSCTL,.addresses=listeners,
                                 .count=1,.deadline_us=120};
    bus.now_us = UINT64_MAX-30;
    REQUIRE(gpib_protocol_start(nodes[owner],&job,&plan) == GPIB_OK);
    REQUIRE(gpib_protocol_step(&job) == GPIB_NO_RESULT && job.pending);
    gpib_protocol_cancel(&job);
    REQUIRE(gpib_protocol_step(&job) == GPIB_PORT_ERROR);
    CHECK(job.reason == GPIB_TERM_CANCELED && !job.pending);
    bus.now_us = 10;
    plan.deadline_us = UINT64_MAX-1;
    REQUIRE(gpib_protocol_start(nodes[owner],&job,&plan) == GPIB_OK);
    REQUIRE(gpib_protocol_step(&job) == GPIB_PORT_ERROR);
    CHECK(job.reason == GPIB_TERM_TIMEOUT && !job.pending);
    for (unsigned i=0; i<4; ++i) stop(nodes[i]);
}
#endif

void suite_endurance(void) {
    const char *opt = getenv("GPIB_SOAK_SEED");
    seed = opt ? (uint32_t)strtoul(opt,NULL,0) : 0x40724u;
    REQUIRE(seed != 0);
    rng = seed;
    retirement();
    capacity();
    irq_burst();
    stalled(VBL_NRFD);
    stalled(VBL_NDAC);
    stalled(VBL_DAV);
    soak();
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    network();
#endif
    clock_edge(UINT32_MAX-40u);
    clock_edge(UINT64_MAX-40u);
}
