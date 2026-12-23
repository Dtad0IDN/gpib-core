/* IEEE 488.2-1992 section 13. Drive raw edges independently of SETADD,
 * then exercise complete controller and device instances together. */
#include <string.h>
#include "gpib/gpib_protocols.h"
#include "../src/gpib_internal.h"
#include "mock_bus.h"
#include "test_util.h"

static shared_bus_t bus;
static bus_port_t ports[3];
static gpib_4882_t m, other;
GPIB_CONTEXT_STORAGE_DEFINE(dev);
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
GPIB_CONTEXT_STORAGE_DEFINE(cic);
GPIB_CONTEXT_STORAGE_DEFINE(peer);
#endif

static void start(gpib_context_t *ctx, int port, gpib_address_t addr,
                  gpib_4882_t *module, const char *id) {
    bus_port_init(&ports[port], &bus, port);
    gpib_init_params_t p = {.port=&ports[port].base, .own_address=addr,
                            .system_controller=port == 0};
    REQUIRE(gpib_init(ctx, &p) == GPIB_OK);
    if (module) {
        gpib_4882_init(module, "invalid");
        CHECK(gpib_4882_bind_autoaddr(ctx, module) == GPIB_INVALID_ARGUMENT);
        gpib_4882_init(module, id);
        REQUIRE(gpib_4882_bind_autoaddr(ctx, module) == GPIB_OK);
        CHECK(gpib_4882_bind_autoaddr(ctx, module) == GPIB_INVALID_STATE);
    }
    REQUIRE(gpib_start(ctx) == GPIB_OK);
}

static void stop(gpib_context_t *ctx) {
    CHECK(bus.bus.conflicts == 0);
    REQUIRE(gpib_request_shutdown(ctx) == GPIB_OK);
    REQUIRE(gpib_process(ctx) == GPIB_OK);
    REQUIRE(gpib_deinit(ctx) == GPIB_OK);
}

static void setup(bool ext) {
    shared_bus_init(&bus);
    vbus_attach_as(&bus.bus, 0);
    start(&dev, 1, (gpib_address_t){0,ext ? 30 : 0,ext}, &m, "A,B,0,fw");
}

static void edge(vbus_line_t line, bool active) {
    if (active) vbus_assert(&bus.bus, 0, line);
    else vbus_release(&bus.bus, 0, line);
}

static bool byte(bool atn, uint8_t b, bool end) {
    edge(VBL_ATN, atn);
    edge(VBL_EOI, false);
    for (unsigned i=0; i<5; ++i) gpib_lineexec_poll_idle(&dev);
    REQUIRE(!vbus_level(&bus.bus,VBL_NRFD) && vbus_level(&bus.bus,VBL_NDAC));
    edge(VBL_EOI, end);
    vbus_drive_dio(&bus.bus, 0, b);
    edge(VBL_DAV, true);
    gpib_lineexec_poll_idle(&dev);
    REQUIRE(dev.line.ah.state == GPIB_AH_ACDS);
    gpib_lineexec_poll_idle(&dev);
    REQUIRE(dev.line.ah.state == GPIB_AH_AWNS && !vbus_level(&bus.bus,VBL_NDAC));
    uint64_t accepted = bus.now_us;
    bool srq = vbus_level(&bus.bus,VBL_SRQ);
    edge(VBL_DAV, false);
    edge(VBL_EOI, false);
    vbus_release_dio(&bus.bus, 0);
    gpib_lineexec_poll_idle(&dev);
    CHECK(srq == vbus_level(&bus.bus,VBL_SRQ) && bus.now_us - accepted < 1000);
    return srq;
}

static void cmd(uint8_t b) { (void)byte(true,b,false); }
static bool dab(uint8_t b) { return byte(false,b,false); }
static void message(const char *s) {
    while (*s) {
        (void)byte(false,(uint8_t)*s,s[1] == 0);
        ++s;
    }
}

static void abort_ifc(void) {
    edge(VBL_IFC,true);
    gpib_lineexec_poll_idle(&dev);
    edge(VBL_IFC,false);
    CHECK(!gpib_aad_active(&dev) && dev.line.ln.state == GPIB_L_LIDS);
    CHECK(!vbus_level(&bus.bus,VBL_SRQ));
}

static void syntax(void) {
    setup(false);
    gpib_request_t rx = {.kind=GPIB_REQ_DEV_RX, .rx_data=&other, .rx_cap=1};
    gpib_handle_t t, b;
    CHECK(gpib_submit(&dev,&rx,&t,&b) == GPIB_UNSUPPORTED);
    cmd(32);
    message("*AAD\n");
    CHECK((m.esr & 0x30) == 0x10 && !gpib_aad_active(&dev));
    const char *bad[] = {"*DLF;*OPC\n", "*CLS;*AAD\n", "*OPC\n*DLF", "*AAD;*OPC",
                         "*AAD 2", "*DLF?", "*DLF 0"};
    for (unsigned i=0; i<sizeof(bad)/sizeof(*bad); ++i) {
        message("*CLS\n");
        cmd(4);
        message(bad[i]);
        CHECK((m.esr & 0x30) == (i < 4 ? 0x10 : 0x20));
        CHECK(!gpib_aad_active(&dev) && dev.line.ln.state == GPIB_L_LACS);
    }
    message("*CLS\n");
    cmd(4);
    message(" *dLf  ");
    CHECK(!m.esr && dev.line.ln.state == GPIB_L_LIDS);
    cmd(63); cmd(32); cmd(4);
    CHECK(dev.line.ln.state == GPIB_L_LIDS);
    edge(VBL_ATN,false);
    gpib_lineexec_poll_idle(&dev);
    CHECK(!vbus_level(&bus.bus,VBL_NDAC));
    cmd(20);
    CHECK(dev.line.ln.state == GPIB_L_LADS);
    message("*DLF\n");
    CHECK(!dev.line.addr.lads);
    abort_ifc();
    cmd(32);
    message("*IDN?\n");
    CHECK(m.resp_len == 8 && !memcmp(m.resp,"A,B,0,fw",8));
    cmd(20);
    message(" *aAd ");
    CHECK(!m.esr && gpib_aad_active(&dev));
    CHECK(gpib_4882_publish(&dev,&m) == GPIB_BUSY_RESOURCES);
    CHECK(!gpib_4882_get(&m) && !gpib_4882_talk_request(&m));
    CHECK(gpib_set_address(&dev,(gpib_address_t){3,0,false}) == GPIB_BUSY_RESOURCES);
    message("*IDN?\n");
    CHECK(!m.resp_len && !m.line_len);
    cmd(63); cmd(4);
    CHECK(gpib_aad_active(&dev));
    cmd(32); cmd(4);
    CHECK(!gpib_aad_active(&dev));
    stop(&dev);
}

/* No controller search code involved. A DEL in the comparison phase
 * is itself a legal comparison, including for SAD 30. */
static void match(uint8_t c) {
    CHECK(dab(127));
    CHECK(!dab(c-1));
    CHECK(!dab(c));
    CHECK(dab(c+1));
    CHECK(!dab(c | 128u));
}

static void identify(bool ext) {
    CHECK(!dab(2));
    match('A'); CHECK(!dab(127));
    match('B'); CHECK(!dab(127));
    match('0'); CHECK(!dab(127));
    match(32);
    if (ext) match(126);
    CHECK(!dab(127));
    CHECK(!dab(127));
}

static void service(void) {
    setup(false);
    cmd(32);
    REQUIRE(gpib_device_service_request(&dev,true) == GPIB_OK);
    cmd(4);
    CHECK(vbus_level(&bus.bus,VBL_SRQ));
    message("*aAd\n");
    CHECK(!vbus_level(&bus.bus,VBL_SRQ));
    CHECK(!dab(2) && dab(127) && !dab(65));
    cmd(20);
    CHECK(vbus_level(&bus.bus,VBL_SRQ));
    REQUIRE(gpib_device_service_request(&dev,false) == GPIB_OK);
    message("*AAD\n");
    CHECK(!dab(2) && dab(127));
    abort_ifc();
    CHECK(dev.own_address.primary == 0);
    stop(&dev);
}

static void assign_cases(bool ext) {
    setup(ext);
    cmd(32);
    if (ext) cmd(126);
    cmd(4);
    message("*AAD\n");
    CHECK(!dab(2) && dab(127));
    CHECK(!dab(128u|'@') && !dab(127)); /* lost this pass */
    identify(ext);
    CHECK(!dab(63)); /* UNL is not an address */
    CHECK(dev.own_address.primary == 0);
    if (ext) {
        identify(true);
        CHECK(!dab(62) && !dab(127)); /* invalid SAD */
        CHECK(dev.own_address.primary == 0 && dev.own_address.secondary == 30);
        identify(true);
        CHECK(!dab(62) && dev.own_address.primary == 0);
        abort_ifc();
        CHECK(dev.own_address.primary == 0 && dev.own_address.secondary == 30);
        cmd(32); cmd(126); cmd(20);
        message("*AAD\n");
    }
    identify(ext);
    CHECK(!dab(62));
    if (ext) CHECK(!dab(96));
    CHECK(dev.own_address.primary == 30 && dev.own_address.secondary == 0);
    CHECK(dev.line.tk.own_primary == 30 && dev.line.ln.own_primary == 30);
    CHECK(dev.line.ln.state == GPIB_L_LACS && dev.line.addr.lads);
    CHECK(!dab(2) && !dab(127));
    message("*IDN?\n");
    CHECK(!m.resp_len && !m.line_len);
    cmd(4);
    CHECK(!gpib_aad_active(&dev));
    cmd(63); cmd(32);
    if (ext) cmd(126);
    CHECK(!dev.line.addr.lads);
    cmd(62);
    if (ext) cmd(96);
    message("*IDN?\n");
    CHECK(m.resp_len == 8 && !memcmp(m.resp,"A,B,0,fw",8));
    cmd(94);
    if (ext) cmd(96);
    CHECK(dev.line.addr.tads && !dev.line.addr.lads);
    stop(&dev);
}

#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
static void pump(void) {
    if (gpib_process(&dev) != GPIB_OK || gpib_process(&peer) != GPIB_OK)
        REQUIRE(false);
}

static void run_job(gpib_protocol_plan_t *p) {
    gpib_protocol_t j;
    REQUIRE(gpib_protocol_start(&cic,&j,p) == GPIB_OK);
    gpib_status_t status = GPIB_NO_RESULT;
    for (unsigned k=0; k<500000 && status == GPIB_NO_RESULT; ++k) {
        status = gpib_protocol_step(&j);
        pump();
    }
    REQUIRE(status == GPIB_OK && !j.cleanup);
    CHECK(!gpib_aad_active(&dev) && !gpib_aad_active(&peer));
}

static void transfer(gpib_request_t req) {
    gpib_handle_t t,b;
    gpib_result_t result;
    REQUIRE(gpib_submit(&cic,&req,&t,&b) == GPIB_OK);
    for (unsigned i=0; i<100000 && gpib_result_peek(&cic,t,&result) == GPIB_NO_RESULT; ++i) {
        if (gpib_process(&cic) != GPIB_OK) REQUIRE(false);
        pump();
    }
    REQUIRE(gpib_result_peek(&cic,t,&result) == GPIB_OK);
    REQUIRE(result.reason == GPIB_TERM_COMPLETED);
    REQUIRE(gpib_result_ack(&cic,b) == GPIB_OK);
    REQUIRE(gpib_result_ack(&cic,t) == GPIB_OK);
}

static void fixed_receive(const char *text) {
    char buf[16];
    gpib_handle_t t,b;
    gpib_result_t result;
    gpib_request_t req = {.kind=GPIB_REQ_DEV_RX,.rx_data=buf,.rx_cap=sizeof(buf)};
    REQUIRE(gpib_submit(&peer,&req,&t,&b) == GPIB_OK);
    transfer((gpib_request_t){.kind=GPIB_REQ_SEND_DATA_BYTES,.tx_data=text,.tx_len=4});
    for (int i=0; i<10; ++i) pump();
    REQUIRE(gpib_result_peek(&peer,t,&result) == GPIB_OK);
    REQUIRE(result.bytes_confirmed == 5 && !memcmp(buf,text,4) && buf[4] == 10);
    REQUIRE(gpib_result_ack(&peer,b) == GPIB_OK);
    REQUIRE(gpib_result_ack(&peer,t) == GPIB_OK);
    CHECK(gpib_4882_feed(&other,buf,5));
}

/* Section 13.3.1, limited address space. The second instrument is
 * fixed-address and uses the original explicit DEV_RX interface. */
static void mixed_bus(void) {
    shared_bus_init(&bus);
    start(&cic,0,(gpib_address_t){1,0,false},NULL,NULL);
    start(&dev,1,(gpib_address_t){5,30,true},&m,"A,M,0,v1");
    start(&peer,2,(gpib_address_t){6,0,false},NULL,NULL);
    gpib_4882_init(&other,"B,M,1,v1");
    uint8_t setup_cmds[] = {0x41,0x3f,0x25,0x7e,0x26,0x14};
    transfer((gpib_request_t){.kind=GPIB_REQ_CMDS,.cmd_list=setup_cmds,.cmd_len=6});
    fixed_receive("*DLF");
    bus.now_us += 100000;
    CHECK(!dev.line.addr.lads && (other.esr & 32u));
    fixed_receive("*CLS");
    CHECK(!other.esr);
    uint8_t list[] = {5,6};
    uint32_t mask[2] = {1,1};
    transfer((gpib_request_t){.kind=GPIB_REQ_FINDLSTN_EXT,.tx_data=list,.tx_len=2,
                              .rx_data=mask,.rx_cap=sizeof(mask)});
    CHECK(!mask[0] && mask[1] == UINT32_C(0x80000000));
    CHECK(!peer.line.addr.lads && !dev.line.addr.lads);
    uint8_t dcl = 0x14;
    transfer((gpib_request_t){.kind=GPIB_REQ_CMDS,.cmd_list=&dcl,.cmd_len=1});
    bus.now_us += 100000;
    CHECK(dev.line.addr.lads && !peer.line.addr.lads);
    gpib_config_entry_t row = {0};
    gpib_protocol_plan_t plan = {.kind=GPIB_SETADD_CURRENT,.table=&row,.capacity=1};
    run_job(&plan);
    CHECK(row.matched && row.added && row.address.primary == 5);
    CHECK(row.address.secondary_present && row.address.secondary == 30);
    CHECK(!strcmp(row.id[0],"A") && !strcmp(row.id[1],"M") && !strcmp(row.id[2],"0"));
    CHECK(!peer.line.addr.lads);
    stop(&cic); stop(&dev); stop(&peer);
}

/* Equal IDN prefixes and PAD. The longer binary address wins first.
 * Use the longest single field possible in a valid 72-byte IDN. */
static void address_prefix(void) {
    char id[73];
    memset(id,'~',66);
    memcpy(id+66,",X,0,F",7);
    shared_bus_init(&bus);
    start(&cic,0,(gpib_address_t){1,0,false},NULL,NULL);
    start(&dev,1,(gpib_address_t){0,0,false},&m,id);
    start(&peer,2,(gpib_address_t){0,30,true},&other,id);
    uint8_t both[] = {0x41,0x3f,0x20,0x7e};
    transfer((gpib_request_t){.kind=GPIB_REQ_CMDS,.cmd_list=both,.cmd_len=4});
    gpib_config_entry_t rows[2] = {0};
    gpib_protocol_plan_t plan = {.kind=GPIB_SETADD_CURRENT,.table=rows,.capacity=2};
    run_job(&plan);
    CHECK(rows[0].matched && rows[1].matched);
    CHECK(strlen(rows[0].id[0]) == 66 && !memcmp(rows[1].id[0],id,66));
    CHECK(rows[0].address.secondary_present && rows[0].address.secondary == 30);
    CHECK(!rows[0].address.primary && !rows[1].address.primary);
    CHECK(!rows[1].address.secondary_present);
    stop(&cic); stop(&dev); stop(&peer);
}

static void collision(void) {
    shared_bus_init(&bus);
    gpib_address_t addr = {5,0,false};
    start(&cic,0,(gpib_address_t){1,0,false},NULL,NULL);
    start(&dev,1,addr,&m,"A,M,0,v1");
    start(&peer,2,addr,&other,"AB,M,0,v2");
    gpib_config_entry_t rows[2] = {0};
    gpib_protocol_plan_t plan = {.kind=GPIB_SETADD,.count=1,.addresses=&addr,
                                 .table=rows,.capacity=2};
    run_job(&plan);
    CHECK(rows[0].matched && rows[1].matched);
    CHECK(!strcmp(rows[0].id[0],"AB") && !strcmp(rows[1].id[0],"A"));
    CHECK(dev.own_address.primary == 5 && peer.own_address.primary == 5);
    rows[0].address.primary = 8;
    rows[1].address.primary = 9;
    run_job(&plan);
    CHECK(dev.own_address.primary == 9 && peer.own_address.primary == 8);
    stop(&cic); stop(&dev); stop(&peer);
}
#endif

void suite_autoaddr(void) {
    syntax();
    service();
    assign_cases(false);
    assign_cases(true);
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    collision();
    mixed_bus();
    address_prefix();
#endif
}
