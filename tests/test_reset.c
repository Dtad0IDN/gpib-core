/* IEEE 488.2-1992 Annex D. Distinguish the effects of commands issued
 * inside one PM from a new PM interrupting the previous response. */
#include <string.h>
#include "gpib/gpib_protocols.h"
#include "../src/gpib_internal.h"
#include "mock_bus.h"
#include "test_util.h"

void reset_wire(void); /* independent controller, test_device_profile.c */
static gpib_4882_t m;
static unsigned resets;
static uint32_t token;
static const char id[] = "AC,M,123,V";

static void reset_hook(void *user) {
    (void)user;
    ++resets;
}

static bool delayed(void *user, uint32_t serial, int32_t *value) {
    (void)user;
    (void)value;
    token = serial;
    return false;
}

static const gpib_4882_ops_t ops = {
    .reset=reset_hook, .self_test=delayed, .pp_capable=true
};

static void send(const char *s) {
    REQUIRE(gpib_4882_feed(&m,s,strlen(s)));
}

static void expect(const char *s) {
    size_t n;
    const char *p = gpib_4882_wire(&m,&n);
    REQUIRE(p && n == strlen(s));
    CHECK(!memcmp(p,s,n));
    REQUIRE(gpib_4882_confirm(&m,n));
    CHECK(!(m.stb & 16));
}

enum action { RST, CLS, DCAS, POWER };

static void layers(enum action action) {
    uint16_t items[2];
    gpib_4882_source_t src[] = {
        {.summary=1, .reg={.rising=3, .programmable=true}},
        {.summary=2, .queue=true, .fifo={.items=items, .capacity=2}}
    };
    uint32_t tickets[2];
    gpib_4882_sync_t jobs = {.tickets=tickets, .capacity=2};
    resets = 0;
    gpib_4882_init_ex(&m,id,&ops);
    REQUIRE(gpib_4882_bind_sources(&m,src,2));
    REQUIRE(gpib_4882_bind_sync(&m,&jobs));
    send("*CLS;*ESE 64;*SRE 35;*PRE 33\n");
    REQUIRE(gpib_4882_enable(&m,1,3));
    REQUIRE(gpib_4882_condition(&m,1,2));
    REQUIRE(gpib_4882_enqueue(&m,2,1234));
    gpib_4882_user_request(&m);
    uint32_t a = gpib_4882_begin(&m,true), b = gpib_4882_begin(&m,false);
    REQUIRE(a && b && a != b);
    send("*OPC\n");
    REQUIRE(m.opc_armed && m.esr == 64 && m.stb == 35 && m.mss && gpib_4882_ist(&m));
    switch (action) {
    case RST:
        send("*ESE?;*RST;*SRE?\n");
        expect("64;35\n");
        break;
    case CLS:
        send("*ESE?;*CLS;*ESR?\n");
        expect("64;0\n");
        break;
    case DCAS:
        send("*IDN?\n");
        REQUIRE(gpib_4882_confirm(&m,2));
        CHECK(m.resp_sent == 2 && m.stb == 51);
        gpib_4882_device_clear(&m);
        break;
    case POWER:
        send("*IDN?\n");
        gpib_4882_init_ex(&m,id,&ops);
        REQUIRE(gpib_4882_bind_sources(&m,src,2));
        REQUIRE(gpib_4882_bind_sync(&m,&jobs));
        break;
    }
    bool clear = action == CLS || action == POWER;
    bool keep = action == CLS || action == DCAS;
    CHECK(resets == (unsigned)(action == RST));
    CHECK(!m.opc_armed && !m.waiting && !m.resp_len && !m.resp_sent);
    CHECK(m.esr == (action == POWER ? 128 : clear ? 0 : 64));
    CHECK(m.stb == (clear ? 0 : 35) && m.mss == !clear);
    CHECK(gpib_4882_ist(&m) == !clear);
    CHECK(src[0].reg.events == (clear ? 0 : 2));
    CHECK(src[0].reg.condition == (action == POWER ? 0 : 2));
    CHECK(src[0].reg.enable == (action == POWER ? 0 : 3));
    CHECK(src[1].fifo.count == (clear ? 0 : 1));
    if (!clear) CHECK(items[src[1].fifo.head] == 1234);
    if (action == POWER) CHECK(!m.ese && !m.sre && !m.pre);
    else CHECK(m.ese == 64 && m.sre == 35 && m.pre == 33);
    CHECK(gpib_4882_nop(&m) == !keep);
    CHECK(gpib_4882_finish(&m,a,GPIB_4882_COMPLETE) == keep);
    CHECK(gpib_4882_finish(&m,b,GPIB_4882_ABORT) == keep);
    CHECK(!(m.esr & 1) && !m.resp_len);
    send("*IDN?\n");
    expect("AC,M,123,V\n");
}

static void interrupted_queries(void) {
    gpib_4882_init_ex(&m,id,&ops);
    send("*CLS;*ESE 7;*ESE?;*TST?;*ESE 9\n");
    REQUIRE(m.waiting && m.resp_len && !(m.stb & 16));
    uint32_t old = token;
    gpib_4882_device_clear(&m);
    CHECK(!m.waiting && !m.resp_len && m.ese == 7 && !m.esr);
    send("*TST?\n");
    REQUIRE(m.waiting && token != old);
    CHECK(!gpib_4882_test_done(&m,old,99));
    CHECK(gpib_4882_test_done(&m,token,0));
    expect("0\n");
    CHECK(m.ese == 7);
    gpib_4882_set_pending(&m,true);
    send("*OPC;*OPC?;*ESE 1\n");
    REQUIRE(m.waiting && m.opc_armed);
    send("*RST;*ESR?\n"); /* new message interrupts the pending query */
    expect("4\n");
    CHECK(!m.pending && !m.waiting && !m.opc_armed && m.ese == 7);
    send("*IDN?\n");
    send("*CLS;*ESR?\n");
    expect("0\n");
    send("*IDN?\n");
    send("*RST;*ESR?\n");
    expect("4\n");
}

#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
GPIB_CONTEXT_STORAGE_DEFINE(sc);
GPIB_CONTEXT_STORAGE_DEFINE(target);
GPIB_CONTEXT_STORAGE_DEFINE(other);

static void pcb_reset(void) {
    gpib_4882_t local;
    gpib_4882_init(&local,id);
    REQUIRE(gpib_4882_feed(&local,"*PCB 6,30;*CLS\n",sizeof("*PCB 6,30;*CLS\n")-1));
    CHECK(local.pcb_valid && local.pcb.primary == 6 && local.pcb.secondary == 30);
    gpib_4882_device_clear(&local);
    CHECK(local.pcb_valid);
    REQUIRE(gpib_4882_feed(&local,"*RST\n",sizeof("*RST\n")-1));
    CHECK(!local.pcb_valid && local.controller_capable);
    gpib_handle_t t,b;
    REQUIRE(gpib_return_control(&sc,&local,&t,&b) == GPIB_INVALID_STATE);
    REQUIRE(gpib_4882_feed(&local,"*PCB 0\n",sizeof("*PCB 0\n")-1));
    CHECK(local.pcb_valid && !local.pcb.primary && !local.pcb.secondary_present);
}

static shared_bus_t bus;
static bus_port_t ports[3];
static gpib_4882_t n;

static void start(gpib_context_t *ctx, int port, gpib_4882_t *module) {
    bus_port_init(&ports[port],&bus,port);
    gpib_init_params_t p = {.port=&ports[port].base,.system_controller=port == 0,
        .own_address.primary=(uint8_t)port,.pp_capable=true};
    REQUIRE(gpib_init(ctx,&p) == GPIB_OK);
    if (module) {
        gpib_4882_init_ex(module,id,&ops);
        REQUIRE(gpib_4882_bind_device(ctx,module) == GPIB_OK);
    }
    REQUIRE(gpib_start(ctx) == GPIB_OK);
}

static void stop(gpib_context_t *ctx) {
    REQUIRE(gpib_request_shutdown(ctx) == GPIB_OK);
    REQUIRE(gpib_process(ctx) == GPIB_OK);
    REQUIRE(gpib_deinit(ctx) == GPIB_OK);
}

static void round_bus(void) {
    if (gpib_process(&sc) != GPIB_OK || gpib_process(&target) != GPIB_OK ||
        gpib_process(&other) != GPIB_OK) REQUIRE(false);
}

static void run_reset(bool cancel) {
    const gpib_address_t listener = {1,0,false};
    gpib_request_t req = {.kind=GPIB_REQ_RESET, .listeners=&listener, .listener_count=1,
                          .deadline_us=bus.now_us+20000};
    gpib_handle_t t,b;
    gpib_result_t r;
    REQUIRE(gpib_submit(&sc,&req,&t,&b) == GPIB_OK);
    bool pulse = false;
    for (unsigned i=0; i<10000 && gpib_result_peek(&sc,t,&r)==GPIB_NO_RESULT; ++i) {
        round_bus();
        if (!pulse && vbus_level(&bus.bus,VBL_IFC)) {
            pulse = true;
            CHECK(vbus_level(&bus.bus,VBL_REN));
            if (cancel) REQUIRE(gpib_request_cancel(&sc,t) == GPIB_OK);
        }
    }
    REQUIRE(pulse && gpib_result_peek(&sc,t,&r) == GPIB_OK);
    CHECK(r.reason == (cancel ? GPIB_TERM_CANCELED : GPIB_TERM_COMPLETED));
    CHECK(r.bytes_confirmed == (cancel ? 0u : 5u));
    REQUIRE(gpib_result_ack(&sc,b) == GPIB_OK);
    REQUIRE(gpib_result_ack(&sc,t) == GPIB_OK);
    for (unsigned i=0; i<150; ++i) round_bus();
    CHECK(!vbus_level(&bus.bus,VBL_IFC) && vbus_level(&bus.bus,VBL_REN));
}

static void system_reset(void) {
    resets = 0;
    shared_bus_init(&bus);
    start(&sc,0,NULL);
    start(&target,1,&m);
    start(&other,2,&n);
    for (unsigned i=0; i<160; ++i) round_bus();
    pcb_reset();
    send("*CLS;*ESE 8;*SRE 32\n");
    gpib_4882_device_error(&m);
    gpib_4882_set_pending(&m,true);
    send("*OPC;*WAI;*ESE 1\n");
    gpib_4882_set_pending(&n,true);
    REQUIRE(gpib_4882_feed(&n,"*IDN?\n",6));
    REQUIRE(m.waiting && n.resp_len);
    run_reset(true);
    CHECK(!resets && m.pending && m.waiting && n.resp_len);
    run_reset(false);
    CHECK(resets == 1 && !m.pending && !m.waiting && !m.opc_armed);
    CHECK(m.esr == 8 && m.stb == 32 && m.ese == 8 && m.sre == 32);
    CHECK(!n.resp_len && n.pending && n.esr == 128);
    CHECK(target.line.addr.lads && !other.line.addr.lads);
    CHECK(!bus.bus.conflicts);
    stop(&other);
    stop(&target);
    stop(&sc);
}
#endif

void suite_reset(void) {
    for (unsigned a = RST; a<=POWER; ++a) layers((enum action)a);
    interrupted_queries();
    reset_wire();
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    system_reset();
#endif
}
