/* IEEE 488.2-1992 sections 4-5. Independent bus peer, public process loop. */
#include <string.h>
#include "gpib/gpib_protocols.h"
#include "../src/gpib_internal.h"
#include "mock_bus.h"
#include "test_util.h"

static shared_bus_t bus;
static bus_port_t port;
GPIB_CONTEXT_STORAGE_DEFINE(dev);
static gpib_4882_t m;
static unsigned starts, resets;
static const gpib_address_t standard = {5,0,false};

static gpib_4882_trigger_result_t trigger(void *user) {
    (void)user;
    ++starts;
    return GPIB_4882_TRIGGER_DONE;
}

static void reset(void *user) {
    (void)user;
    ++resets;
}

static void start(gpib_address_t addr) {
    static const gpib_4882_ops_t ops = {
        .reset=reset, .trigger=trigger, .pp_capable=true
    };
    shared_bus_init(&bus);
    vbus_attach_as(&bus.bus, 0);
    bus_port_init(&port, &bus, 1);
    gpib_init_params_t p = {.port=&port.base, .own_address=addr, .pp_capable=true};
    REQUIRE(gpib_init(&dev,&p) == GPIB_OK);
    gpib_4882_init_ex(&m,"A,B,0,1",&ops);
    REQUIRE(gpib_4882_bind_device(&dev,&m) == GPIB_OK);
    CHECK(gpib_4882_bind_autoaddr(&dev,&m) == GPIB_INVALID_STATE);
    REQUIRE(gpib_start(&dev) == GPIB_OK);
    CHECK(m.esr == 128 && !m.ese && !m.sre && !m.pre && !m.stb);
    CHECK(!m.pending && !m.waiting && !m.line_len && !m.resp_len);
    starts = resets = 0;
}

static void stop(void) {
    CHECK(bus.bus.conflicts == 0);
    REQUIRE(gpib_request_shutdown(&dev) == GPIB_OK);
    REQUIRE(gpib_process(&dev) == GPIB_OK);
    REQUIRE(gpib_deinit(&dev) == GPIB_OK);
}

static gpib_status_info_t status(void) {
    gpib_status_info_t s;
    REQUIRE(gpib_query_status(&dev,&s) == GPIB_OK);
    return s;
}

static void edge(vbus_line_t line, bool active) {
    if (active) vbus_assert(&bus.bus,0,line);
    else vbus_release(&bus.bus,0,line);
}

static bool asserted(vbus_line_t line) {
    return vbus_level(&bus.bus,line);
}

static void pump(unsigned n) {
    while (n--) REQUIRE(gpib_process(&dev) == GPIB_OK);
}

static void send_byte(bool atn, uint8_t b, bool end) {
    edge(VBL_ATN,atn);
    pump(4);
    REQUIRE(!asserted(VBL_NRFD) && asserted(VBL_NDAC));
    edge(VBL_EOI,end);
    vbus_drive_dio(&bus.bus,0,b);
    edge(VBL_DAV,true);
    pump(2);
    REQUIRE(!asserted(VBL_NDAC));
    edge(VBL_DAV,false);
    edge(VBL_EOI,false);
    vbus_release_dio(&bus.bus,0);
    pump(1);
}

static void cmd(uint8_t b) { send_byte(true,b,false); }
static void message(const char *s) {
    while (*s) {
        send_byte(false,(uint8_t)*s,!s[1]);
        ++s;
    }
}

static void addressing(void) {
    start(standard);
    for (unsigned p=0; p<=30; ++p) {
        gpib_address_t a = {(uint8_t)p,0,false};
        REQUIRE(gpib_set_address(&dev,a) == GPIB_OK);
        gpib_address_t got = status().own_address;
        CHECK(got.primary == p && !got.secondary_present);
        for (unsigned q=0; q<=30; ++q) {
            a.secondary_present = true;
            a.secondary = (uint8_t)q;
            REQUIRE(gpib_set_address(&dev,a) == GPIB_OK);
            got = status().own_address;
            CHECK(got.primary == p && got.secondary_present && got.secondary == q);
        }
    }
    CHECK(gpib_set_address(&dev,(gpib_address_t){31,0,false}) == GPIB_UNSUPPORTED_ADDRESSING);
    CHECK(gpib_set_address(&dev,(gpib_address_t){0,31,true}) == GPIB_UNSUPPORTED_ADDRESSING);
    gpib_address_t saved = status().own_address;
    CHECK(saved.primary == 30 && saved.secondary == 30 && saved.secondary_present);
    stop();
    start(saved);
    cmd(0x5e);
    CHECK(gpib_set_address(&dev,standard) == GPIB_BUSY_RESOURCES);
    cmd(0x3e);
    CHECK(gpib_set_address(&dev,standard) == GPIB_BUSY_RESOURCES);
    cmd(0x7e);
    message("*ESE 1;*SRE 2;*PRE 4;*IDN?\n");
    CHECK(m.ese == 1 && m.sre == 2 && m.pre == 4 && m.resp_len);
    CHECK(gpib_set_address(&dev,standard) == GPIB_BUSY_RESOURCES);
    cmd(0x3f);
    REQUIRE(gpib_set_address(&dev,standard) == GPIB_OK);
    stop();
    start(standard);
    cmd(0x26);
    uint64_t fall = bus.now_us;
    edge(VBL_ATN,false);
    pump(1);
    CHECK(dev.line.ah.state == GPIB_AH_AIDS);
    CHECK(!asserted(VBL_NRFD) && !asserted(VBL_NDAC) && bus.now_us-fall < 1000);
    edge(VBL_ATN,true);
    pump(4);
    vbus_drive_dio(&bus.bus,0,0x3f);
    edge(VBL_DAV,true);
    pump(1);
    REQUIRE(dev.line.ah.state == GPIB_AH_ACDS);
    CHECK(gpib_set_address(&dev,saved) == GPIB_BUSY_RESOURCES);
    pump(1);
    CHECK(gpib_set_address(&dev,saved) == GPIB_BUSY_RESOURCES);
    edge(VBL_DAV,false);
    vbus_release_dio(&bus.bus,0);
    pump(1);
    cmd(0x18);
    CHECK(gpib_set_address(&dev,saved) == GPIB_BUSY_RESOURCES);
    cmd(0x45);
    edge(VBL_ATN,false);
    pump(3);
    CHECK(dev.line.ah.state == GPIB_AH_AIDS && dev.spas_tx_active);
    CHECK(gpib_set_address(&dev,saved) == GPIB_BUSY_RESOURCES);
    CHECK(status().own_address.primary == 5);
    stop();
}

typedef struct { gpib_handle_t txn, block; } pair_t;
static pair_t queue(void) {
    static const char data[] = "X";
    gpib_request_t req = {.kind=GPIB_REQ_DEV_TX,.tx_data=data,.tx_len=1};
    pair_t h;
    REQUIRE(gpib_submit(&dev,&req,&h.txn,&h.block) == GPIB_OK);
    return h;
}

static void result(gpib_handle_t h, gpib_term_reason_t reason) {
    gpib_result_t r;
    REQUIRE(gpib_result_peek(&dev,h,&r) == GPIB_OK);
    CHECK(r.reason == reason);
    REQUIRE(gpib_result_ack(&dev,h) == GPIB_OK);
}

static void clear_output(uint8_t clear) {
    start(standard);
    cmd(0x25);
    message("*CLS;*ESE 64;*SRE 48;*PRE 257\n");
    gpib_4882_user_request(&m);
    message("*IDN?\n");
    REQUIRE(m.stb == 48 && m.resp_len);
    REQUIRE(gpib_4882_publish(&dev,&m) == GPIB_OK);
    pair_t first = queue(), second = queue();
    cmd(0x3f);
    cmd(0x04); /* SDC, not a listener */
    gpib_result_t r;
    CHECK(m.stb == 48 && m.resp_len);
    CHECK(gpib_result_peek(&dev,first.txn,&r) == GPIB_NO_RESULT);
    if (clear == 4) cmd(0x25);
    cmd(clear);
    pump(3);
    CHECK(!m.resp_len && !m.line_len && m.stb == 32);
    CHECK(m.ese == 64 && m.sre == 48 && m.pre == 257 && m.esr == 64);
    REQUIRE(gpib_4882_publish(&dev,&m) == GPIB_OK);
    result(first.block,GPIB_TERM_CANCELED);
    result(first.txn,GPIB_TERM_CANCELED);
    result(second.block,GPIB_TERM_NOT_STARTED);
    result(second.txn,GPIB_TERM_CANCELED);
    gpib_df_event_t ev;
    REQUIRE(gpib_poll_df_event(&dev,&ev) == GPIB_OK);
    CHECK(ev.kind == GPIB_DF_CLEAR && ev.origin == clear);
    CHECK(gpib_poll_df_event(&dev,&ev) == GPIB_NO_RESULT);
    cmd(0x45);
    edge(VBL_ATN,false);
    edge(VBL_NDAC,true);
    pump(20);
    CHECK(!asserted(VBL_DAV) && !resets && !starts);
    edge(VBL_NDAC,false);
    stop();
}

static void interrupted(void) {
    start(standard);
    cmd(0x25);
    message("*CLS;*IDN?\n");
    pair_t tx = queue();
    message("*ESE 1\n");
    CHECK(!m.resp_len && m.ese == 1 && m.esr == 4);
    result(tx.block,GPIB_TERM_CANCELED);
    result(tx.txn,GPIB_TERM_CANCELED);
    message("*CLS;*IDN?\n");
    tx = queue();
    cmd(8);
    gpib_df_event_t ev;
    REQUIRE(gpib_poll_df_event(&dev,&ev) == GPIB_OK && ev.kind == GPIB_DF_TRIGGER);
    CHECK(gpib_4882_get(&m) && starts == 1 && m.esr == 4 && !m.resp_len);
    result(tx.block,GPIB_TERM_CANCELED);
    result(tx.txn,GPIB_TERM_CANCELED);
    stop();
}

static void clear_input(void) {
    start(standard);
    edge(VBL_IFC,true);
    pump(2);
    edge(VBL_IFC,false);
    cmd(0x25);
    message("*CLS;*DLF\n");
    CHECK(m.esr == 32 && !gpib_aad_active(&dev));
    cmd(0x14);
    message("*CLS;*AAD\n");
    CHECK(m.esr == 32 && !gpib_aad_active(&dev));
    gpib_4882_set_pending(&m,true);
    message("*CLS;*ESE 16;*OPC;*WAI;*ESE 3\n");
    REQUIRE(m.opc_armed && gpib_4882_holdoff(&m));
    cmd(4);
    CHECK(!m.opc_armed && !gpib_4882_holdoff(&m) && m.pending && !resets);
    gpib_4882_set_pending(&m,false);
    CHECK(!m.esr && m.ese == 16 && !m.resp_len);
    gpib_4882_set_pending(&m,true);
    message("*OPC?\n");
    REQUIRE(m.waiting && !m.resp_len);
    cmd(0x14);
    CHECK(m.pending && !m.waiting && !m.resp_len);
    gpib_4882_set_pending(&m,false);
    CHECK(!m.resp_len);
    const char *part = "X #15ab";
    while (*part) send_byte(false,(uint8_t)*part++,false);
    REQUIRE(m.line_len && m.block_left);
    cmd(0x14);
    CHECK(!m.line_len && !m.block_left && !m.framing && !m.esr);
    gpib_4882_set_pending(&m,true);
    message("*RST\n");
    CHECK(resets == 1 && !m.pending && m.ese == 16 && status().own_address.primary == 5);
    stop();
}

static void panel(bool remote, bool lockout) {
    gpib_status_info_t s = status();
    CHECK(s.remote == remote && s.lockout == lockout);
    CHECK(m.resp_len != 0);
}

static void local_remote(void) {
    start(standard);
    cmd(0x25);
    message("*TRG\n");
    CHECK(starts == 1);
    cmd(8);
    gpib_df_event_t ev;
    REQUIRE(gpib_poll_df_event(&dev,&ev) == GPIB_OK && ev.kind == GPIB_DF_TRIGGER);
    CHECK(gpib_4882_get(&m) && starts == 2);
    message("*IDN?\n");
    panel(false,false);
    edge(VBL_REN,true);
    cmd(0x25);
    panel(true,false);
    cmd(0x11);
    panel(true,true);
    REQUIRE(gpib_device_local(&dev) == GPIB_OK);
    pump(2);
    panel(true,true);
    cmd(1);
    panel(false,true);
    edge(VBL_REN,false);
    pump(2);
    panel(false,false);
    stop();
}

static void no_listener(void) {
    start(standard);
    pair_t tx = queue();
    cmd(0x45);
    edge(VBL_ATN,false);
    uint64_t t = bus.now_us;
    for (unsigned i=0; i<128; ++i) {
        pump(1);
        CHECK(!asserted(VBL_DAV) && !asserted(VBL_IFC) && !asserted(VBL_REN));
    }
    gpib_result_t r;
    CHECK(bus.now_us-t > 50 && dev.line.ah.state == GPIB_AH_AIDS);
    CHECK(gpib_result_peek(&dev,tx.txn,&r) == GPIB_NO_RESULT);
    edge(VBL_NDAC,true);
    pump(4);
    REQUIRE(asserted(VBL_DAV));
    edge(VBL_NDAC,false);
    pump(4);
    result(tx.block,GPIB_TERM_COMPLETED);
    result(tx.txn,GPIB_TERM_COMPLETED);
    stop();
}

#if GPIB_CFG_DIAG_LEVEL > 0
static bool record(void *user, const char *line, size_t n) {
    char *text = user;
    if (n > GPIB_DIAG_LINE_MAX) return false;
    memcpy(text, line, n);
    text[n] = 0;
    return true;
}

/* Keep the producer, group mask and G1 formatter connected. */
static void queue_diag(void) {
    uint16_t items[2];
    gpib_4882_source_t source = {.summary=1, .queue=true,
        .fifo={.items=items, .capacity=2}};
    gpib_4882_report_t r;
    char text[GPIB_DIAG_LINE_MAX + 1];
    gpib_diag_stream_t s = {0};
    start(standard);
    REQUIRE(gpib_4882_bind_sources(&m, &source, 1));
    REQUIRE(gpib_diag_exclude(&dev, ~(uint32_t)GPIB_DIAG_STATUS) == GPIB_OK);
    REQUIRE(gpib_4882_enqueue(&m, 1, 21));
    REQUIRE(gpib_4882_enqueue(&m, 1, 22));
    while (gpib_diag_poll(&dev, &s, 0, 0, record, text) == GPIB_OK) {}
    REQUIRE(!gpib_4882_enqueue(&m, 1, 23));
    REQUIRE(gpib_diag_poll(&dev, &s, 0, 0, record, text) == GPIB_OK);
    CHECK(strstr(text, " ev=MSG_FIFO summary=1 op=FULL depth=2") != NULL);
    CHECK(items[0] == 21 && items[1] == 22);
    REQUIRE(gpib_diag_exclude(&dev, ~(uint32_t)GPIB_DIAG_SCPI) == GPIB_OK);
    CHECK(!gpib_4882_enqueue(&m, 1, 24));
    CHECK(gpib_diag_poll(&dev, &s, 0, 0, record, text) == GPIB_NO_RESULT);
    for (size_t i = 0; i <= GPIB_CFG_ERROR_DEPTH; ++i)
        REQUIRE(gpib_4882_report_error(&m, -222) == GPIB_OK);
    gpib_status_t rc;
    do {
        rc = gpib_diag_poll(&dev, &s, 0, 0, record, text);
    } while (rc == GPIB_OK);
    CHECK(rc == GPIB_NO_RESULT);
    CHECK(strstr(text, " ev=SCPI_OVERFLOW ") && strstr(text, " dropped=2\r\n"));
    REQUIRE(gpib_4882_diag(&m, &r) == GPIB_OK);
    CHECK(r.counts.fifo_rejects == 2 && r.counts.lost_errors == 2);
    stop();
}

/* Feed through DAV/NRFD/NDAC. Isolate SCPI even with a one-entry ring. */
static void wire_diag(void) {
    start(standard);
    REQUIRE(gpib_diag_exclude(&dev, ~(uint32_t)GPIB_DIAG_SCPI) == GPIB_OK);
    cmd(0x25);
    message("*CLS;*ESE 999\n");
    gpib_4882_report_t r;
    REQUIRE(gpib_4882_diag(&m, &r) == GPIB_OK);
    CHECK(r.last_error.code == -222 && r.esr == 16 && r.errors == 1);
    gpib_diag_stream_t stream = {0};
    char text[GPIB_DIAG_LINE_MAX + 1] = {0};
    gpib_status_t status_code;
    do {
        status_code = gpib_diag_poll(&dev, &stream, bus.now_us, 0, record, text);
    } while (status_code == GPIB_OK);
    CHECK(status_code == GPIB_NO_RESULT);
    CHECK(strstr(text, "ev=SCPI_ERROR msg=1 code=-222 offset=5") != NULL);
    REQUIRE(gpib_diag_exclude(&dev, GPIB_DIAG_SCPI) == GPIB_OK);
    message("*CLS;*BAD\n");
    CHECK(gpib_4882_diag(&m, &r) == GPIB_OK && r.counts.errors == 2 && r.errors == 1);
    CHECK(r.last_error.code == -113);
    stop();
    CHECK(!m.diag.owner && !m.diag.emit);
}
#endif

void suite_device_profile(void) {
#if GPIB_CFG_DIAG_LEVEL > 0
    wire_diag();
    queue_diag();
#endif
    addressing();
    clear_output(0x14);
    clear_output(4);
    interrupted();
    clear_input();
    local_remote();
    no_listener();
}

/* Annex D: exercise recovery with a peer holding NDAC. The first
 * transfer owns separate bytes, the second is a complete new reply. */
static void recover_tx(gpib_term_reason_t cause, bool dav, bool prefix) {
    start(standard);
    cmd(0x25);
    message("*CLS;*ESE 64;*SRE 32;*PRE 32\n");
    gpib_4882_user_request(&m);
    gpib_4882_set_pending(&m,true);
    message("*OPC;*IDN?\n");
    REQUIRE(gpib_4882_publish(&dev,&m) == GPIB_OK);
    cmd(0x45);
    gpib_request_t req = {.kind=GPIB_REQ_DEV_TX,.tx_data="A,",.tx_len=2,
                           .deadline_us=bus.now_us+500};
    pair_t h;
    REQUIRE(gpib_submit(&dev,&req,&h.txn,&h.block) == GPIB_OK);
    edge(VBL_ATN,false);
    if (prefix) {
        edge(VBL_NDAC,true);
        pump(2);
        REQUIRE(asserted(VBL_DAV));
        edge(VBL_NRFD,true);
        edge(VBL_NDAC,false);
        pump(2);
        REQUIRE(!asserted(VBL_DAV));
        edge(VBL_NRFD,false);
    }
    edge(VBL_NDAC,dav);
    pump(4);
    REQUIRE(asserted(VBL_DAV) == dav && asserted(VBL_SRQ));
    if (cause == GPIB_TERM_CANCELED)
        REQUIRE(gpib_request_cancel(&dev,h.txn) == GPIB_OK);
    if (cause == GPIB_TERM_TIMEOUT) bus.now_us = req.deadline_us;
    if (cause == GPIB_TERM_IFC) edge(VBL_IFC,true);
    pump(3);
    CHECK(!asserted(VBL_DAV) && !asserted(VBL_EOI) && asserted(VBL_SRQ));
    edge(VBL_NDAC,false);
    edge(VBL_IFC,false);
    gpib_result_t txn, block;
    REQUIRE(gpib_result_peek(&dev,h.txn,&txn) == GPIB_OK);
    REQUIRE(gpib_result_peek(&dev,h.block,&block) == GPIB_OK);
    CHECK(txn.reason == cause && block.reason == cause);
    CHECK(txn.bytes_confirmed == (size_t)prefix && block.bytes_confirmed == (size_t)prefix);
    CHECK(txn.last_byte_uncertain == dav && block.last_byte_uncertain == dav);
    CHECK(m.resp_len == 7 && !m.resp_sent && m.pending && m.opc_armed && !resets);
    CHECK(m.stb == 48 && m.esr == 64 && gpib_4882_ist(&m));
    if (cause == GPIB_TERM_IFC) CHECK(!dev.line.addr.tads && !dev.line.addr.lads);
    CHECK(gpib_recover(&dev) == GPIB_OK);
    if (prefix) REQUIRE(gpib_4882_confirm(&m,1));
    REQUIRE(gpib_result_ack(&dev,h.txn) == GPIB_OK);
    /* Keep the old block until a new exchange has used the txn slot. */
    cmd(0x25);
    cmd(4);
    CHECK(!m.resp_len && !m.opc_armed && m.pending && m.stb == 32);
    gpib_4882_set_pending(&m,false);
    message("*ESE?\n");
    size_t count;
    const char *p = gpib_4882_wire(&m,&count);
    REQUIRE(p && count == 3 && !memcmp(p,"64\n",3));
    req.tx_data = p;
    req.tx_len = count;
    req.deadline_us = bus.now_us+2000;
    pair_t fresh;
    REQUIRE(gpib_submit(&dev,&req,&fresh.txn,&fresh.block) == GPIB_OK);
    cmd(0x45);
    edge(VBL_ATN,false);
    for (size_t i=0; i<count; ++i) {
        edge(VBL_NDAC,true);
        pump(2);
        REQUIRE(asserted(VBL_DAV));
        uint8_t byte = 0;
        CHECK(vbus_dio_level(&bus.bus,&byte) == 0 && byte == (uint8_t)p[i]);
        CHECK(asserted(VBL_EOI) == (i+1 == count));
        edge(VBL_NRFD,true);
        edge(VBL_NDAC,false);
        pump(2);
        CHECK(!asserted(VBL_DAV));
        edge(VBL_NRFD,false);
    }
    REQUIRE(gpib_result_peek(&dev,fresh.block,&block) == GPIB_OK);
    CHECK(block.bytes_confirmed == count && !block.last_byte_uncertain);
    result(fresh.block,GPIB_TERM_COMPLETED);
    result(fresh.txn,GPIB_TERM_COMPLETED);
    REQUIRE(gpib_4882_confirm(&m,count));
    result(h.block,cause);
    gpib_status_info_t s = status();
    CHECK(!s.open_transactions && !s.accepted_blocks && !s.unacked_results);
    CHECK(!m.resp_len && m.stb == 32 && !resets);
    stop();
}

static void ifc_partial(void) {
    start(standard);
    edge(VBL_REN,true);
    cmd(0x25);
    cmd(0x11);
    message("*CLS;*ESE 5\n");
    const char *p = "*ESE ";
    while (*p) send_byte(false,(uint8_t)*p++,false);
    REQUIRE(m.line_len == 5);
    edge(VBL_IFC,true);
    pump(3);
    edge(VBL_IFC,false);
    pump(2);
    gpib_status_info_t s = status();
    CHECK(!dev.line.addr.lads && !dev.line.addr.tads && s.own_address.primary == 5);
    CHECK(s.remote && s.lockout && m.line_len == 5 && m.ese == 5);
    cmd(0x25);
    message("6\n");
    CHECK(m.ese == 6 && !m.esr && !m.line_len);
    message("*RST\n");
    s = status();
    CHECK(s.remote && s.lockout && dev.line.addr.lads && m.ese == 6 && resets == 1);
    stop();
}

/* A port which actually withdraws its outputs, plus an observer of
 * every drive request, including transient requests within one step. */
static void (*wire_drive)(void *,const gpib_line_drive_t *);
static void (*wire_data)(void *,const uint8_t *);
static bool inhibited, reasserted, inject_loss;
static unsigned reads_after_loss;
static bool (*wire_read)(void *,gpib_line_snap_t *);

static void inhibit(void *arg) {
    gpib_line_drive_t passive = {0};
    inhibited = true;
    wire_drive(arg,&passive);
    wire_data(arg,NULL);
}

static void checked_drive(void *arg, const gpib_line_drive_t *req) {
    wire_drive(arg,req);
    if (inhibited && !vbus_participant_clean(&bus.bus,1)) reasserted = true;
}

static void checked_data(void *arg, const uint8_t *p) {
    wire_data(arg,p);
    if (inhibited && p) reasserted = true;
}

static bool checked_read(void *arg, gpib_line_snap_t *snap) {
    ++reads_after_loss;
    return wire_read(arg,snap);
}

static bool lose_history(void *arg, gpib_port_event_t *ev) {
    (void)arg;
    if (!inject_loss) return false;
    inject_loss = false;
    *ev = (gpib_port_event_t){.type=GPIB_PEVT_HISTORY_LOST};
    return true;
}

static void counts(size_t accepted, size_t unacked, size_t quarantine) {
    gpib_fault_snapshot_t snap;
    REQUIRE(gpib_get_fault_snapshot(&dev,&snap) == GPIB_OK);
    CHECK(snap.accepted_blocks == accepted && status().accepted_blocks == accepted);
    CHECK(snap.unacked_blocks == unacked);
    CHECK(snap.quarantined_blocks == quarantine);
}

static void fail_stop(void) {
    start(standard);
    inhibited = reasserted = inject_loss = false;
    wire_drive = port.base.drive;
    wire_data = port.base.drive_data;
    port.base.emergency_inhibit = inhibit;
    port.base.drive = checked_drive;
    port.base.drive_data = checked_data;
    cmd(0x25);
    message("*CLS;*SRE 16;*IDN?\n");
    REQUIRE(gpib_4882_publish(&dev,&m) == GPIB_OK);
    pair_t h = queue();
    cmd(0x45);
    edge(VBL_ATN,false);
    edge(VBL_NDAC,true);
    pump(2);
    REQUIRE(asserted(VBL_DAV) && asserted(VBL_SRQ));
    counts(1,0,0);
    CHECK(gpib_recover(&dev) == GPIB_RECOVERY_NOT_ALLOWED);
    REQUIRE(gpib_emergency_stop(&dev) == GPIB_OK);
    CHECK(inhibited && vbus_participant_clean(&bus.bus,1));
    CHECK(gpib_emergency_stop(&dev) == GPIB_ALREADY_STOPPING);
    pump(1);
    CHECK(!reasserted && vbus_participant_clean(&bus.bus,1));
    CHECK(!asserted(VBL_IFC) && !resets && m.resp_len);
    CHECK(gpib_recover(&dev) == GPIB_RECOVERY_NOT_ALLOWED);
    counts(1,1,0);
    CHECK(status().unacked_results == 2);
    CHECK(gpib_deinit(&dev) == GPIB_BUSY_RESOURCES);
    result(h.block,GPIB_TERM_FAULT);
    counts(0,0,0);
    CHECK(status().unacked_results == 1);
    result(h.txn,GPIB_TERM_FAULT);
    REQUIRE(gpib_deinit(&dev) == GPIB_OK);
    start(standard);
    CHECK(status().instance_epoch != h.txn.epoch);
    CHECK(gpib_result_ack(&dev,h.txn) != GPIB_OK);
    CHECK(gpib_recover(&dev) == GPIB_OK);
    cmd(0x25);
    message("*ESR?\n");
    REQUIRE(m.resp_len == 3 && !memcmp(m.resp,"128",3));
    stop();
}

/* Quarantined storage must outlive the harness. */
static void lost_history(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(damaged);
    static shared_bus_t isolated;
    static bus_port_t pin;
    shared_bus_init(&isolated);
    bus_port_init(&pin,&isolated,1);
    wire_read = pin.base.read_lines;
    pin.base.poll_event = lose_history;
    pin.base.read_lines = checked_read;
    gpib_init_params_t init = {.port=&pin.base,.own_address=standard};
    REQUIRE(gpib_init(&damaged,&init) == GPIB_OK);
    REQUIRE(gpib_start(&damaged) == GPIB_OK);
    REQUIRE(gpib_device_service_request(&damaged,true) == GPIB_OK);
    gpib_request_t req = {.kind=GPIB_REQ_DEV_TX,.tx_data="A",.tx_len=1};
    pair_t h;
    REQUIRE(gpib_submit(&damaged,&req,&h.txn,&h.block) == GPIB_OK);
    REQUIRE(gpib_process(&damaged) == GPIB_OK);
    REQUIRE(vbus_level(&isolated.bus,VBL_SRQ));
    reads_after_loss = 0;
    inject_loss = true;
    REQUIRE(gpib_process(&damaged) == GPIB_OK);
    CHECK(!reads_after_loss);
    CHECK(vbus_participant_clean(&isolated.bus,1));
    gpib_fault_snapshot_t snap;
    REQUIRE(gpib_get_fault_snapshot(&damaged,&snap) == GPIB_OK);
    CHECK(snap.accepted_blocks == 1 && !snap.unacked_blocks && snap.quarantined_blocks == 1);
    CHECK(snap.fault_code == GPIB_FAULT_HISTORY_LOST);
    CHECK(gpib_recover(&damaged) == GPIB_RECOVERY_NOT_ALLOWED);
    CHECK(gpib_result_ack(&damaged,h.block) != GPIB_OK);
    REQUIRE(gpib_process(&damaged) == GPIB_OK);
    CHECK(gpib_deinit(&damaged) == GPIB_BUSY_RESOURCES);
    CHECK(vbus_participant_clean(&isolated.bus,1));
}

void reset_wire(void) {
    fail_stop();
    ifc_partial();
    for (unsigned i=0; i<4; ++i) {
        bool dav = (i & 1u) != 0, prefix = (i & 2u) != 0;
        recover_tx(GPIB_TERM_IFC,dav,prefix);
        recover_tx(GPIB_TERM_TIMEOUT,dav,prefix);
        recover_tx(GPIB_TERM_CANCELED,dav,prefix);
    }
    lost_history();
}
