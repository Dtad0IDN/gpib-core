#include <string.h>
#include "gpib/gpib_protocols.h"
#include "gpib/gpib_storage.h"
#include "mock_bus.h"
#include "mock_lines.h"
#include "oracle_peer.h"
#include "test_util.h"

GPIB_CONTEXT_STORAGE_DEFINE(dut);
static oracle_peer_t peer;
static vbus_t bus;
static const gpib_address_t targets[] = {{6,0,false},{7,0,false}};
static gpib_handle_t t,b;

static void start(gpib_context_t *ctx, gpib_port_t *port, gpib_address_t own,
                  bool sc) {
    gpib_init_params_t p = { .port = port, .system_controller = sc,
                             .own_address = own };
    REQUIRE(gpib_init(ctx,&p) == GPIB_OK);
    REQUIRE(gpib_start(ctx) == GPIB_OK);
}

static void stop(gpib_context_t *ctx) {
    REQUIRE(gpib_request_shutdown(ctx) == GPIB_OK);
    REQUIRE(gpib_process(ctx) == GPIB_OK);
    REQUIRE(gpib_deinit(ctx) == GPIB_OK);
}

static void fixture(bool sad) {
    vbus_init(&bus);
    vbus_attach_as(&bus,0);
    oracle_init(&peer,&bus,0,6);
    start(&dut,&peer.base,(gpib_address_t){5,0,sad},true);
    for (unsigned i=0; i<140; ++i) REQUIRE(gpib_process(&dut) == GPIB_OK);
}

static gpib_result_t complete(void) {
    gpib_result_t r, block;
    for (unsigned i=0;i<10000 && gpib_result_peek(&dut,t,&r)==GPIB_NO_RESULT;++i)
        REQUIRE(gpib_process(&dut) == GPIB_OK);
    REQUIRE(gpib_result_peek(&dut,t,&r) == GPIB_OK);
    REQUIRE(gpib_result_peek(&dut,b,&block) == GPIB_OK);
    CHECK(block.status == r.status && block.reason == r.reason);
    CHECK(block.bytes_confirmed == r.bytes_confirmed);
    REQUIRE(gpib_result_ack(&dut,b) == GPIB_OK);
    REQUIRE(gpib_result_ack(&dut,t) == GPIB_OK);
    return r;
}

static void commands(const uint8_t *raw, size_t n) {
    REQUIRE(peer.n_cmds == n);
    for (size_t i=0;i<n;++i) CHECK(peer.cmds[i].raw == raw[i]);
    CHECK(!peer.violations && !peer.dr_overflow && !peer.trace_overflow);
}

static void reset_group(void) {
    fixture(true);
    const gpib_address_t list[] = {{6,0,false},{7,0,true},{30,30,true}};
    gpib_request_t q = { .kind=GPIB_REQ_RESET, .listeners=list, .listener_count=3 };
    size_t from=peer.trace_len;
    REQUIRE(gpib_submit(&dut,&q,&t,&b) == GPIB_OK);
    gpib_result_t r=complete();
    CHECK(r.reason == GPIB_TERM_COMPLETED && r.bytes_confirmed == 5);
    commands((uint8_t[]){0x14,0x45,0x60,0x3f,0x26,0x27,0x60,0x3e,0x7e},9);
    unsigned pulses=0, bytes=0;
    for (size_t i=from;i<peer.trace_len;++i) {
        oracle_trace_t d=peer.trace[i];
        if (d.ifc) {
            CHECK(d.ren && !d.dav && !d.eoi);
            if (!peer.trace[i-1].ifc) ++pulses;
        }
        if (d.atn) CHECK(!d.eoi);
        if (!d.dav || peer.trace[i-1].dav) continue;
        CHECK(d.ren && pulses == 1 && !d.ifc);
        if (!d.atn) {
            REQUIRE(bytes<5);
            CHECK(d.dio == (uint8_t)"*RST\n"[bytes] && d.eoi == (bytes==4));
            ++bytes;
        }
    }
    CHECK(bytes==5 && peer.rx_len==5 && !memcmp(peer.rx,"*RST\n",5));
    stop(&dut);

    fixture(false);
    uint8_t many[25];
    for (unsigned i=0;i<25;++i) many[i]=(uint8_t)(6+i);
    REQUIRE(gpib_system_reset(&dut,many,25,&t,&b)==GPIB_OK);
    CHECK(complete().reason==GPIB_TERM_COMPLETED);
    REQUIRE(peer.n_cmds==28 && peer.rx_len==5);
    for (unsigned i=0;i<25;++i) CHECK(peer.cmds[i+3].raw==0x26+i);
    stop(&dut);
}

static void polls(void) {
    for (unsigned k=0;k<4;++k) {
        mock_line_port_t p;
        mock_lines_init(&p);
        mock_lines_add_second(&p,7);
        start(&dut,&p.base,(gpib_address_t){5,0,false},true);
        mock_lines_set_stb(&p,0x81,k==1 || k==2);
        mock_lines_set_stb_second(&p,0x24,k==2);
        uint8_t list[]={6,7}, data[]={0xaa,0xbb,0xcc};
        size_t found=23;
        gpib_status_t status=k<2 ? gpib_allspoll(&dut,list,2,data,&t,&b) :
                              gpib_findrqs(&dut,list,2,data,&found,&t,&b);
        REQUIRE(status==GPIB_OK);
        gpib_handle_t extra;
        CHECK(gpib_submit_block(&dut,t,list,2,&extra)==GPIB_INVALID_STATE);
        gpib_result_t r=complete();
        REQUIRE(r.reason==GPIB_TERM_COMPLETED);
        CHECK(r.bytes_confirmed==(k==2 ? 1u : 2u));
        CHECK(r.status==(k==3 ? GPIB_NOT_FOUND : GPIB_OK));
        CHECK(data[0]==(k==1 || k==2 ? 0xc1 : 0x81));
        CHECK(data[1]==(k==2 ? 0xbb : 0x24) && data[2]==0xcc);
        if (k>=2) CHECK(found==(k==2 ? 0 : SIZE_MAX));
        size_t n=p.ins.n_cmdlog;
        REQUIRE(n==(k==2 ? 6u : 7u));
        CHECK(p.ins.cmdlog[2].cls==GPIB_CMD_SPE);
        CHECK(p.ins.cmdlog[n-2].cls==GPIB_CMD_SPD &&
              p.ins.cmdlog[n-1].cls==GPIB_CMD_UNT);
        stop(&dut);
    }
    fixture(true);
    gpib_address_t addr={6,30,true};
    uint8_t result=0;
    gpib_request_t q={.kind=GPIB_REQ_ALLSPOLL,.listeners=&addr,.listener_count=1,
                      .rx_data=&result,.rx_cap=1};
    addr.secondary=31;
    CHECK(gpib_submit(&dut,&q,&t,&b)==GPIB_UNSUPPORTED_ADDRESSING);
    addr.secondary=30;
    oracle_set_stb(&peer,0xa5,false);
    REQUIRE(gpib_submit(&dut,&q,&t,&b)==GPIB_OK);
    CHECK(complete().bytes_confirmed==1 && result==0xa5);
    commands((uint8_t[]){0x3f,0x25,0x60,0x18,0x46,0x7e,0x19,0x5f},8);
    stop(&dut);

    fixture(false);
    uint8_t list[]={6,7}, data[]={0xde,0xad};
    oracle_set_stb(&peer,0x0b,false);
    q=(gpib_request_t){.kind=GPIB_REQ_ALLSPOLL,.tx_data=list,.tx_len=2,
        .rx_data=data,.rx_cap=2,.deadline_us=peer.now_us+500};
    REQUIRE(gpib_submit(&dut,&q,&t,&b)==GPIB_OK);
    gpib_result_t r=complete();
    CHECK(r.reason==GPIB_TERM_TIMEOUT && r.bytes_confirmed==1);
    CHECK(data[0]==0x0b && data[1]==0xad);
    stop(&dut);
}

static gpib_status_t drive(gpib_protocol_t *j) {
    gpib_status_t s=GPIB_NO_RESULT;
    for (unsigned i=0;i<5000 && s==GPIB_NO_RESULT;++i) s=gpib_protocol_step(j);
    REQUIRE(s!=GPIB_NO_RESULT);
    CHECK(!dut.line.protocol_busy);
    return s;
}

static void passctl(void) {
    for (unsigned i=0;i<3;++i) {
        fixture(i!=0);
        gpib_protocol_plan_t p={.kind=i ? GPIB_REQUESTCTL : GPIB_PASSCTL,
            .addresses=targets,.count=1,.deadline_us=peer.now_us+2000};
        gpib_protocol_t j;
        if (i) oracle_arm_reply(&peer,(const uint8_t *)(i==1 ? "32\n" : "34\n"),3,true);
        REQUIRE(gpib_protocol_start(&dut,&j,&p)==GPIB_OK);
        CHECK(gpib_serial_poll(&dut,6,&t,&b)==GPIB_BUSY_RESOURCES);
        gpib_status_t st=drive(&j);
        if (i==1) {
            CHECK(st==GPIB_NOT_FOUND && j.error==GPIB_PROTO_NO_RQC && j.esr==32);
            CHECK(dut.line.ctrl.main!=GPIB_C_CIDS && peer.rx_len==6);
            commands((uint8_t[]){0x45,0x60,0x3f,0x26,0x3f,0x25,0x60,0x46},8);
        } else {
            CHECK(st==GPIB_OK && j.passed_to.primary==6);
            CHECK(dut.line.ctrl.main==GPIB_C_CIDS);
            if (!i) {
                commands((uint8_t[]){0x45,0x3f,0x26,0x46,9},5);
                CHECK(peer.rx_len==7 && !memcmp(peer.rx,"*PCB 5\n",7));
            } else {
                CHECK(j.esr==34 && peer.rx_len==15 &&
                      !memcmp(peer.rx,"*ESR?\n*PCB 5,0\n",15));
                commands((uint8_t[]){0x45,0x60,0x3f,0x26,0x3f,0x25,0x60,0x46,
                                     0x45,0x60,0x3f,0x26,0x46,9},14);
            }
        }
        stop(&dut);
    }
}

static void testsys(void) {
    mock_line_port_t p;
    mock_lines_init(&p);
    mock_lines_add_second(&p,7);
    start(&dut,&p.base,(gpib_address_t){5,0,false},true);
    mock_lines_arm_reply(&p,(const uint8_t *)"+0\n",3);
    p.ins2.reply=(const uint8_t *)"-32767\n";
    p.ins2.reply_len=7;
    p.ins2.reply_armed=true;
    gpib_selftest_failure_t failures[2]={0};
    gpib_protocol_plan_t plan={.kind=GPIB_TESTSYS,.addresses=targets,.count=2,
                               .failures=failures,.capacity=1,.deadline_us=5000};
    gpib_protocol_t j;
    CHECK(gpib_protocol_start(&dut,&j,&plan)==GPIB_INVALID_ARGUMENT);
    plan.capacity=2;
    REQUIRE(gpib_protocol_start(&dut,&j,&plan)==GPIB_OK);
    REQUIRE(drive(&j)==GPIB_OK);
    CHECK(j.failed==1 && failures[0].address.primary==7 && failures[0].response==-32767);
    CHECK(p.ins.rxlen==6 && !memcmp(p.ins.rx,"*TST?\n",6));
    CHECK(p.ins2.rxlen==6 && !memcmp(p.ins2.rx,"*TST?\n",6));
    REQUIRE(p.ins.n_cmdlog==11);
    CHECK(p.ins.cmdlog[4].cls==GPIB_CMD_UNL && p.ins.cmdlog[5].cls==GPIB_CMD_UNL);
    stop(&dut);

    const char *replies[]={"0\n","-1\n","32768\n","ERR\n","\n","0\n2\n","\xab\xb0\x8a"};
    for (unsigned i=0;i<sizeof(replies)/sizeof(replies[0]);++i) {
        fixture(false);
        plan.count=1;
        oracle_arm_reply(&peer,(const uint8_t *)replies[i],strlen(replies[i]),true);
        REQUIRE(gpib_protocol_start(&dut,&j,&plan)==GPIB_OK);
        gpib_status_t st=drive(&j);
        if (i<2 || i==6) CHECK(st==GPIB_OK && j.failed==(i==1));
        else CHECK(st==GPIB_PORT_ERROR && j.error==GPIB_PROTO_RESPONSE);
        commands((uint8_t[]){0x45,0x3f,0x26,0x3f,0x3f,0x25,0x46},7);
        stop(&dut);
    }
}

/* A secondary-only instrument emulator, driven by observed command
 * bytes, independent of the controller's address decoder. */
static bool primary_seen;
static bool extended_read(void *user, gpib_line_snap_t *snap) {
    size_t before=peer.n_cmds;
    peer.now_us+=73;
    if (!oracle_port_read_lines(user,snap)) return false;
    if (peer.n_cmds!=before) {
        uint8_t c=peer.cmds[before].raw;
        if (c==0x3f) primary_seen=false;
        if (c==0x26) { primary_seen=true; peer.listen=false; }
        if (primary_seen && (c==0x60 || c==0x7e)) peer.listen=true;
    }
    return true;
}

static void findlstn(void) {
    fixture(false);
    uint8_t list[]={6,7};
    uint32_t masks[3]={1,1,77};
    gpib_request_t q={.kind=GPIB_REQ_FINDLSTN_EXT,.tx_data=list,.tx_len=2,
                     .rx_data=masks,.rx_cap=7};
    CHECK(gpib_submit(&dut,&q,&t,&b)==GPIB_INVALID_ARGUMENT);
    q.rx_cap=8;
    REQUIRE(gpib_submit(&dut,&q,&t,&b)==GPIB_OK);
    CHECK(complete().reason==GPIB_TERM_COMPLETED);
    CHECK(masks[0]==UINT32_C(0x80000000) && masks[1]==0 && masks[2]==77);
    REQUIRE(peer.n_cmds==36);
    for (unsigned i=0;i<31;++i) CHECK(peer.cmds[4+i].raw==0x60+i);
    CHECK(peer.cmds[35].raw==0x3f && !peer.rx_len);
    size_t waits=0,n=0;
    for (size_t i=0;i<peer.trace_len;++i) {
        if (!peer.trace[i].atn) ++n;
        else if (n) {
            if (n>=1500) ++waits;
            n=0;
        }
    }
    CHECK(waits==3);
    stop(&dut);

    fixture(false);
    peer.base.read_lines=extended_read;
    q.tx_len=1;
    REQUIRE(gpib_submit(&dut,&q,&t,&b)==GPIB_OK);
    CHECK(complete().reason==GPIB_TERM_COMPLETED);
    CHECK(masks[0]==UINT32_C(0x40000001));
    REQUIRE(peer.n_cmds==71);
    CHECK(peer.cmds[33].raw==0x3f && peer.cmds[34].raw==0x26);
    CHECK(peer.cmds[35].raw==0x60 && peer.cmds[36].raw==0x3f);
    CHECK(peer.cmds[67].raw==0x7e && peer.cmds[70].raw==0x3f);
    CHECK(!peer.rx_len && !peer.violations);
    stop(&dut);
}

/* One independently scripted *AAD responder. Compare the observed probe
 * with the next byte as specified for the device side in 13.4.2. */
static void setadd_case(unsigned scenario) {
    fixture(false);
    gpib_config_entry_t rows[3]={
        {.id={"Ac","",""},.has_address=true,.address={8,0,false}},
        {.id={" ac ","m1",""},.has_address=true,.address={9,0,true}},
        {.matched=false}
    };
    gpib_protocol_plan_t p={.kind=GPIB_SETADD,.addresses=targets,.count=1,
        .table=rows,.capacity=3,.deadline_us=2000000};
    gpib_protocol_t j;
    if (scenario==1) p.capacity=0;
    if (scenario==2) rows[1].address.secondary_present=false;
    if (scenario==3) memset(rows,0,sizeof(rows));
    REQUIRE(gpib_protocol_start(&dut,&j,&p)==GPIB_OK);
    const char *fields[]={"AC","M1","0","&~",""};
    size_t cursor=0, f=0, pos=0, assignment=0;
    bool started=false, searching=false, done=false;
    uint64_t aad=0;
    gpib_status_t status=GPIB_NO_RESULT;
    for (unsigned round=0;round<5000 && status==GPIB_NO_RESULT;++round) {
        peer.now_us+=500;
        status=gpib_protocol_step(&j);
        while (cursor<peer.rx_len) {
            uint8_t c=peer.rx[cursor++];
            if (cursor<=5) { aad=peer.now_us; continue; }
            if (c==2) {
                CHECK(peer.now_us-aad>=100000);
                started=true;
                continue;
            }
            REQUIRE(started);
            if (done) {
                if (assignment<2) {
                    CHECK(c==(scenario==3 ? (assignment ? 0x7e : 0x26) :
                                             (assignment ? 0x60 : 0x29)));
                    ++assignment;
                } else CHECK(c==127);
                peer.rsv=false;
                continue;
            }
            REQUIRE(f<5);
            uint8_t current=(uint8_t)fields[f][pos];
            if (!searching) {
                CHECK(c==127);
                peer.rsv=current!=0 && scenario!=4;
                if (peer.rsv) searching=true;
                else if (f==4 || scenario==4) done=true;
                else { ++f; pos=0; }
            } else if (c & 128u) {
                REQUIRE((c&127u)==current);
                ++pos;
                searching=false;
                peer.rsv=false;
            } else {
                peer.rsv=scenario==5 || c>current;
            }
        }
    }
    REQUIRE(status!=GPIB_NO_RESULT);
    commands((uint8_t[]){0x45,0x3f,0x26,4,4},5);
    REQUIRE(peer.rx_len>=7);
    CHECK(!memcmp(peer.rx,"*AAD\n",5) && started);
    if (scenario==0 || scenario==3) {
        REQUIRE(status==GPIB_OK && assignment==2);
        gpib_config_entry_t *e=&rows[scenario==3 ? 0 : 1];
        CHECK(e->matched && e->added==(scenario==3));
        CHECK(!strcmp(e->id[0],"AC") && !strcmp(e->id[1],"M1") && !strcmp(e->id[2],"0"));
        CHECK(e->address.primary==(scenario==3 ? 6 : 9));
        CHECK(e->address.secondary_present && e->address.secondary==(scenario==3 ? 30 : 0));
        CHECK(!rows[2].matched);
    } else if (scenario==4) {
        CHECK(status==GPIB_OK && !rows[0].matched && !rows[1].matched);
    } else {
        CHECK(status==GPIB_PORT_ERROR && !assignment);
        CHECK(j.error==(scenario==1 ? GPIB_PROTO_TABLE_FULL :
                       scenario==2 ? GPIB_PROTO_ADDRESS_WIDTH : GPIB_PROTO_ID));
        CHECK(!rows[0].matched && !rows[1].matched);
    }
    stop(&dut);
}

static void requester(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(other);
    shared_bus_t link;
    bus_port_t pa,pb;
    shared_bus_init(&link);
    bus_port_init(&pa,&link,0);
    bus_port_init(&pb,&link,1);
    start(&dut,&pa.base,(gpib_address_t){12,0,true},true);
    start(&other,&pb.base,(gpib_address_t){6,0,false},false);
    for (unsigned i=0;i<150;++i) {
        REQUIRE(gpib_process(&dut)==GPIB_OK);
        REQUIRE(gpib_process(&other)==GPIB_OK);
    }
    gpib_4882_t m;
    gpib_4882_init(&m,"AC,M,0,V");
    REQUIRE(gpib_4882_feed(&m,"*CLS\n",5));
    REQUIRE(gpib_request_rqc(&other,&m)==GPIB_OK);
    CHECK(m.esr==2 && !m.rsv);
    const char enable[]="*ESE 2;*SRE 32\n";
    REQUIRE(gpib_4882_feed(&m,enable,sizeof(enable)-1));
    REQUIRE(gpib_request_rqc(&other,&m)==GPIB_OK);
    CHECK(m.rsv && m.stb==0x20);
    CHECK(gpib_return_control(&other,&m,&t,&b)==GPIB_INVALID_STATE);
    uint8_t buf[32]={0};
    gpib_request_t rx={.kind=GPIB_REQ_DEV_RX,.rx_data=buf,.rx_cap=sizeof(buf)};
    REQUIRE(gpib_submit(&other,&rx,&t,&b)==GPIB_OK);
    gpib_protocol_t j;
    gpib_protocol_plan_t p={.kind=GPIB_REQUESTCTL,.addresses=targets,.count=1,
                            .deadline_us=30000};
    REQUIRE(gpib_protocol_start(&dut,&j,&p)==GPIB_OK);
    unsigned phase=0, edges=0;
    bool dav=false;
    gpib_status_t st=GPIB_NO_RESULT;
    for (unsigned i=0;i<5000;++i) {
        if (st==GPIB_NO_RESULT) st=gpib_protocol_step(&j);
        else REQUIRE(gpib_process(&dut)==GPIB_OK);
        REQUIRE(gpib_process(&other)==GPIB_OK);
        if (phase==1) {
            bool active=vbus_level(&link.bus,VBL_DAV) && !vbus_level(&link.bus,VBL_ATN);
            if (active && !dav) {
                uint8_t byte=0;
                REQUIRE(vbus_dio_level(&link.bus,&byte)==0);
                CHECK(byte==(edges ? '\n' : '2'));
                CHECK(vbus_level(&link.bus,VBL_EOI)==(edges==1));
                ++edges;
            }
            dav=active;
        }
        gpib_result_t r;
        if (phase<3 && gpib_result_peek(&other,t,&r)==GPIB_OK) {
            REQUIRE(r.reason==GPIB_TERM_COMPLETED);
            REQUIRE(gpib_result_ack(&other,b)==GPIB_OK);
            REQUIRE(gpib_result_ack(&other,t)==GPIB_OK);
            if (phase==0 || phase==2) {
                REQUIRE(gpib_4882_feed(&m,(const char *)buf,r.bytes_confirmed));
                if (!phase) {
                    size_t n;
                    const char *reply=gpib_4882_wire(&m,&n);
                    REQUIRE(n==2 && reply[0]=='2' && reply[1]=='\n' && !m.esr);
                    gpib_request_t tx={.kind=GPIB_REQ_DEV_TX,.tx_data=reply,.tx_len=n};
                    REQUIRE(gpib_submit(&other,&tx,&t,&b)==GPIB_OK);
                } else {
                    /* Re-arm before TCT. This sink must retire on CIC acquisition. */
                    REQUIRE(gpib_submit(&other,&rx,&t,&b)==GPIB_OK);
                    CHECK(m.pcb_valid && m.pcb.primary==12 &&
                          m.pcb.secondary_present && m.pcb.secondary==0);
                }
            } else {
                REQUIRE(edges==2 && r.bytes_confirmed==2);
                REQUIRE(gpib_4882_confirm(&m,r.bytes_confirmed));
                CHECK(!(m.stb & 16u));
                REQUIRE(gpib_submit(&other,&rx,&t,&b)==GPIB_OK);
            }
            REQUIRE(gpib_4882_publish(&other,&m)==GPIB_OK);
            ++phase;
        }
        if (st!=GPIB_NO_RESULT && other.line.ctrl.main==GPIB_C_CACS) break;
    }
    REQUIRE(phase==3 && st==GPIB_OK && other.line.ctrl.main==GPIB_C_CACS);
    CHECK(dut.line.ctrl.main==GPIB_C_CIDS && !link.bus.conflicts);
    gpib_result_t r;
    for (unsigned i=0;i<4;++i) REQUIRE(gpib_process(&other)==GPIB_OK);
    REQUIRE(gpib_result_peek(&other,t,&r)==GPIB_OK);
    CHECK(r.reason==GPIB_TERM_PHASE_INTERRUPTED && !r.bytes_confirmed);
    REQUIRE(gpib_result_ack(&other,b)==GPIB_OK);
    REQUIRE(gpib_result_ack(&other,t)==GPIB_OK);
    REQUIRE(gpib_return_control(&other,&m,&t,&b)==GPIB_OK);
    for (unsigned i=0;i<2000;++i) {
        REQUIRE(gpib_process(&dut)==GPIB_OK);
        REQUIRE(gpib_process(&other)==GPIB_OK);
        if (gpib_result_peek(&other,t,&r)==GPIB_OK &&
            dut.line.ctrl.main==GPIB_C_CACS) break;
    }
    REQUIRE(gpib_result_peek(&other,t,&r)==GPIB_OK && r.reason==GPIB_TERM_COMPLETED);
    CHECK(dut.line.ctrl.main==GPIB_C_CACS && other.line.ctrl.main==GPIB_C_CIDS);
    CHECK(!link.bus.conflicts);
    REQUIRE(gpib_result_ack(&other,b)==GPIB_OK);
    REQUIRE(gpib_result_ack(&other,t)==GPIB_OK);
    CHECK(gpib_4882_feed(&m,"*PCB 31\n",8) && !m.pcb_valid);
    CHECK(gpib_4882_feed(&m,"*pcb 0,30\n",10) && m.pcb_valid && m.pcb.secondary==30);
    CHECK(gpib_4882_feed(&m,"*PCB 5,31\n",10) && !m.pcb_valid);
    stop(&other);
    stop(&dut);
}

static void cancel_during_setadd(void) {
    fixture(false);
    gpib_protocol_plan_t p={.kind=GPIB_SETADD,.addresses=targets,.count=1};
    gpib_protocol_t j;
    REQUIRE(gpib_protocol_start(&dut,&j,&p)==GPIB_OK);
    for (unsigned i=0;i<200 && !j.delay;++i)
        REQUIRE(gpib_protocol_step(&j)==GPIB_NO_RESULT);
    REQUIRE(j.delay==100000 && j.cleanup);
    CHECK(gpib_remote_enable(&dut,true)==GPIB_BUSY_RESOURCES);
    CHECK(gpib_set_address(&dut,targets[0])==GPIB_BUSY_RESOURCES);
    gpib_protocol_cancel(&j);
    CHECK(drive(&j)==GPIB_PORT_ERROR && j.error==GPIB_PROTO_ABORTED);
    CHECK(!j.cleanup && peer.rx_len==5);
    commands((uint8_t[]){0x45,0x3f,0x26,4,4},5);
    stop(&dut);
}

static void reset_from_standby(void) {
    fixture(false);
    gpib_request_t q={.kind=GPIB_REQ_SEND,.listeners=targets,.listener_count=1,
                      .tx_data="X",.tx_len=1};
    REQUIRE(gpib_submit(&dut,&q,&t,&b)==GPIB_OK);
    REQUIRE(complete().reason==GPIB_TERM_COMPLETED);
    REQUIRE(dut.line.ctrl.main==GPIB_C_CSBS);
    size_t i=peer.trace_len;
    const uint8_t address=6;
    REQUIRE(gpib_system_reset(&dut,&address,1,&t,&b)==GPIB_OK);
    REQUIRE(complete().reason==GPIB_TERM_COMPLETED);
    bool pulse=false;
    for (;i<peer.trace_len;++i) {
        oracle_trace_t d=peer.trace[i];
        if (!pulse || d.ifc) CHECK(!d.atn && !d.dav && !d.eoi);
        if (d.ifc) pulse=true;
    }
    CHECK(pulse && peer.rx_len==7 && !memcmp(peer.rx,"X\n*RST\n",7));
    commands((uint8_t[]){0x45,0x3f,0x26,0x14,0x45,0x3f,0x26},7);
    stop(&dut);
}

static void aborted(void) {
    fixture(false);
    gpib_protocol_t j;
    gpib_protocol_plan_t p={.kind=GPIB_PASSCTL,.addresses=targets,.count=1};
    REQUIRE(gpib_protocol_start(&dut,&j,&p)==GPIB_OK);
    REQUIRE(gpib_protocol_step(&j)==GPIB_NO_RESULT);
    gpib_protocol_cancel(&j);
    CHECK(drive(&j)==GPIB_PORT_ERROR && j.error==GPIB_PROTO_ABORTED);
    CHECK(peer.n_cmds==0 && dut.line.ctrl.main==GPIB_C_CACS);
    p.kind=GPIB_REQUESTCTL;
    p.deadline_us=peer.now_us+500;
    REQUIRE(gpib_protocol_start(&dut,&j,&p)==GPIB_OK);
    CHECK(drive(&j)==GPIB_PORT_ERROR && j.reason==GPIB_TERM_TIMEOUT);
    CHECK(peer.rx_len==6 && dut.line.ctrl.main!=GPIB_C_CIDS);
    stop(&dut);
}

/* Neither stop is a deadline. Test before the first transaction and
 * in the quiet interval with an outstanding SETADD cleanup obligation. */
static void stop_between_actions(void) {
    for (unsigned mode=0;mode<4;++mode) {
        fixture(false);
        gpib_protocol_plan_t p={.kind=GPIB_SETADD,.addresses=targets,.count=1};
        gpib_protocol_t j;
        REQUIRE(gpib_protocol_start(&dut,&j,&p)==GPIB_OK);
        if (mode & 2u) {
            for (unsigned i=0;i<200 && !j.delay;++i)
                REQUIRE(gpib_protocol_step(&j)==GPIB_NO_RESULT);
            REQUIRE(j.delay && j.cleanup && !j.pending);
        }
        size_t commands_before=peer.n_cmds;
        bool fault=(mode & 1u)!=0;
        REQUIRE((fault ? gpib_emergency_stop(&dut) : gpib_request_shutdown(&dut))==GPIB_OK);
        REQUIRE(gpib_process(&dut)==GPIB_OK);
        REQUIRE(gpib_deinit(&dut)==GPIB_BUSY_RESOURCES);
        CHECK(dut.last_busy_reason==GPIB_BUSY_PROTOCOL_OWNER);
        CHECK(drive(&j)==GPIB_PORT_ERROR && j.error==GPIB_PROTO_ABORTED);
        CHECK(j.reason==(fault ? GPIB_TERM_FAULT : GPIB_TERM_SHUTDOWN));
        CHECK(peer.n_cmds==commands_before && j.cleanup==((mode & 2u)!=0));
        REQUIRE(gpib_deinit(&dut)==GPIB_OK);
    }
}

void suite_section17(void) {
    stop_between_actions();
    reset_group();
    polls();
    passctl();
    testsys();
    findlstn();
    aborted();
    cancel_during_setadd();
    reset_from_standby();
    for (unsigned i=0;i<6;++i) setadd_case(i);
    requester();
}
