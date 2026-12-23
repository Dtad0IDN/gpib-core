/* IEEE 488.2-1992 14-15. Exercise the public application boundary with
 * an independent wire peer. Only the exact timer boundary uses one-step
 * executor calls so a process budget cannot hide an early transition. */
#include <string.h>
#include "gpib/gpib_protocols.h"
#include "gpib/gpib_4882_codec.h"
#include "../src/gpib_internal.h"
#include "oracle_peer.h"
#include "gpib/gpib_diag.h"
#include "test_util.h"

GPIB_CONTEXT_STORAGE_DEFINE(dut);
static oracle_peer_t peer;
static vbus_t bus;
static gpib_handle_t txn, block;
static gpib_port_event_t irq;
static unsigned pulse;
static bool disconnected, slow, vanish, sample_error;
static const gpib_address_t listener = {6,0,false};

static bool event(void *user, gpib_port_event_t *out) {
    (void)user;
    if (!irq.type) return false;
    *out = irq;
    irq.type = 0;
    return true;
}

static bool sample(void *user, gpib_line_snap_t *s) {
    if (sample_error) return false;
    if (!oracle_port_read_lines(user,s)) return false;
    if (pulse && --pulse == 0) s->srq = true;
    if (disconnected || (vanish && !s->atn && !s->dav && peer.rx_len)) {
        s->nrfd = s->ndac = false;
    }
    if (slow && !s->atn) s->nrfd = s->ndac = true;
    return true;
}

static void pump(unsigned n) {
    while (n--) REQUIRE(gpib_process(&dut) == GPIB_OK);
}

static void start(void) {
    vbus_init(&bus);
    vbus_attach_as(&bus,0);
    oracle_init(&peer,&bus,0,6);
    peer.base.poll_event = event;
    peer.base.read_lines = sample;
    pulse = 0;
    irq = (gpib_port_event_t){0};
    disconnected = slow = vanish = false;
    gpib_init_params_t p = {.port=&peer.base,.system_controller=true,
                            .own_address.primary=5};
    REQUIRE(gpib_init(&dut,&p) == GPIB_OK);
    REQUIRE(gpib_start(&dut) == GPIB_OK);
    pump(140);
}

static void stop(void) {
    CHECK(!peer.violations && !peer.trace_overflow && !peer.dr_overflow);
    REQUIRE(gpib_request_shutdown(&dut) == GPIB_OK);
    pump(1);
    REQUIRE(gpib_deinit(&dut) == GPIB_OK);
}

static void submit(gpib_request_t req) {
    REQUIRE(gpib_submit(&dut,&req,&txn,&block) == GPIB_OK);
}

static gpib_result_t finish(gpib_term_reason_t why, size_t count) {
    gpib_result_t t,b;
    for (unsigned i=0; i<3000 && gpib_result_peek(&dut,txn,&t)==GPIB_NO_RESULT; ++i)
        pump(1);
    REQUIRE(gpib_result_peek(&dut,txn,&t) == GPIB_OK);
    REQUIRE(gpib_result_peek(&dut,block,&b) == GPIB_OK);
    CHECK(t.reason == why && b.reason == why);
    CHECK(t.bytes_confirmed == count && b.bytes_confirmed == count);
    if (why != GPIB_TERM_COMPLETED)
        CHECK(t.end_cause == GPIB_END_NONE && b.end_cause == GPIB_END_NONE);
    if (why == GPIB_TERM_NO_ACCEPTOR)
        CHECK(!t.last_byte_uncertain && !b.last_byte_uncertain);
    REQUIRE(gpib_result_ack(&dut,block) == GPIB_OK);
    REQUIRE(gpib_result_ack(&dut,txn) == GPIB_OK);
    return t;
}

static gpib_request_t send_req(const void *src, size_t len) {
    return (gpib_request_t){.kind=GPIB_REQ_SEND,.listeners=&listener,.listener_count=1,
                           .tx_data=src,.tx_len=len,.send_term=GPIB_SEND_END};
}

static void status(bool active, bool pending) {
    gpib_status_info_t s;
    REQUIRE(gpib_query_status(&dut,&s) == GPIB_OK);
    CHECK(s.srq_active == active && s.srq_pending == pending);
}

static void assertions(void) {
    CHECK(gpib_take_srq(NULL) == GPIB_INVALID_ARGUMENT);
    CHECK(gpib_take_srq(&dut) == GPIB_INVALID_HANDLE);
    start();
    status(false,false);
    CHECK(gpib_take_srq(&dut) == GPIB_NO_RESULT);
    oracle_set_stb(&peer,0xa5,true);
    pump(1);
    status(true,true);
    status(true,true);
    CHECK(gpib_take_srq(&dut) == GPIB_OK);
    pump(4);
    status(true,false);
    CHECK(gpib_take_srq(&dut) == GPIB_NO_RESULT);
    oracle_set_stb(&peer,0,false);
    pump(2);
    status(false,false);
    oracle_set_stb(&peer,0xa5,true);
    pump(1);
    submit((gpib_request_t){.kind=GPIB_REQ_SPOLL,.address=listener});
    gpib_result_t res = finish(GPIB_TERM_COMPLETED,1);
    CHECK((res.stb & 0x40) && (res.stb & 0xbf) == 0xa5);
    pump(2);
    status(false,true);
    CHECK(gpib_take_srq(&dut) == GPIB_OK);
    /* A one-sample pulse occurs inside a transaction, before the next
     * gpib_query_status. No IRQ, no change to the handshake. */
    pulse = 4;
    submit(send_req("Q",1));
    finish(GPIB_TERM_COMPLETED,1);
    status(false,true);
    CHECK(gpib_take_srq(&dut) == GPIB_OK);
    CHECK(!dut.srq_events);
    /* IRQ evidence can arrive when the pulse has already ended. */
    irq = (gpib_port_event_t){.type=GPIB_PEVT_SRQ,.tag=1234};
    pump(1);
    status(false,false);
    irq = (gpib_port_event_t){.type=GPIB_PEVT_SRQ};
    pump(1);
    status(false,true);
    irq.type = GPIB_PEVT_SRQ;
    submit(send_req("R",1));
    finish(GPIB_TERM_COMPLETED,1);
    CHECK(dut.srq_events == 2 && peer.rx_len == 2);
    CHECK(gpib_take_srq(&dut) == GPIB_OK);
    CHECK(gpib_take_srq(&dut) == GPIB_NO_RESULT);
    stop();
    start();
    status(false,false);
    stop();
}

#if GPIB_CFG_DIAG_LEVEL > 0
static bool match_line(void *user, const char *line, size_t n) {
    char copy[GPIB_DIAG_LINE_MAX + 1];
    memcpy(copy, line, n);
    copy[n] = 0;
    const char **target = user;
    if (*target && strstr(copy, *target)) *target = NULL;
    return true;
}

static bool saw(const char *target) {
    gpib_diag_stream_t reader = {0};
    while (gpib_diag_poll(&dut, &reader, 0, 0, match_line, &target) == GPIB_OK) {}
    return !target;
}

static void sample_failure(void) {
    start();
    sample_error = true;
    pump(1);
    CHECK(saw("ev=SAMPLE_FAILED"));
    gpib_trace_info_t a,b;
    REQUIRE(gpib_trace_query(&dut,&a)==GPIB_OK);
    pump(20);
    REQUIRE(gpib_trace_query(&dut,&b)==GPIB_OK);
    CHECK(a.count==b.count && a.dropped==b.dropped);
    sample_error = false;
    pump(1);
#if GPIB_CFG_DIAG_LEVEL >= 2 && GPIB_CFG_TRACE_EVENTS >= 4
    CHECK(saw("ev=SAMPLE_OK"));
#endif
    stop();
}
#endif

static void empty_data(void) {
    start();
    gpib_address_t absent = {7,0,false};
    gpib_request_t q = send_req("AB",2);
    q.listeners = &absent;
    submit(q); /* no application timeout */
    finish(GPIB_TERM_NO_ACCEPTOR,0);
#if GPIB_CFG_DIAG_LEVEL > 0 && GPIB_CFG_TRACE_EVENTS >= 8
    CHECK(saw("reason=NO_ACCEPTOR visa_hint=VI_ERROR_NLISTENERS code=0xBFFF005F"));
#endif
#if GPIB_CFG_DIAG_LEVEL >= 3 && GPIB_CFG_TRACE_EVENTS >= 32
    CHECK(saw("ev=FSM phase="));
#endif
#if GPIB_CFG_DIAG_LEVEL >= 4 && GPIB_CFG_TRACE_EVENTS >= 32
    CHECK(saw("ev=BUS phase="));
#endif
    CHECK(!peer.rx_len && !bus.dio_active[0]);
    for (size_t i=0; i<peer.dr_n; ++i)
        CHECK(!peer.dr_journal[i].dav || peer.dr_journal[i].atn);
    /* Recovery does not require IFC. A byte already accepted when the
     * listener disappears is counted exactly once. */
    vanish = true;
    submit(send_req("AB",2));
    finish(GPIB_TERM_NO_ACCEPTOR,1);
    CHECK(peer.rx_len == 1 && peer.rx[0] == 'A');
    vanish = false;
    submit(send_req("B",1));
    finish(GPIB_TERM_COMPLETED,1);
    CHECK(peer.rx_len == 2 && !memcmp(peer.rx,"AB",2));
    stop();
}

static void empty_command(void) {
    start();
    disconnected = true;
    const uint8_t dcl = 0x14;
    REQUIRE(gpib_send_commands(&dut,&dcl,1,&txn,&block) == GPIB_OK);
    REQUIRE(gpib_executor_try_publish(&dut));
    for (unsigned i=0; i<60 && !dut.line.empty_wait; ++i)
        (void)gpib_executor_step(&dut);
    REQUIRE(dut.line.empty_wait);
    peer.freeze_clock = true;
    for (unsigned i=0; i<80; ++i)
        REQUIRE(gpib_executor_step(&dut));
    /* One active sample resets the qualification. The new interval
     * starts close to wrap, so a now >= start+delay test cannot work. */
    disconnected = false;
    peer.now_us += GPIB_CFG_NO_ACCEPTOR_US + 5;
    vbus_attach_as(&bus,2);
    vbus_assert(&bus,2,VBL_NRFD);
    REQUIRE(gpib_executor_step(&dut));
    CHECK(!dut.line.empty_wait);
    vbus_release(&bus,2,VBL_NRFD);
    disconnected = true;
    peer.now_us = UINT64_MAX - 2;
    REQUIRE(gpib_executor_step(&dut));
    REQUIRE(gpib_executor_step(&dut)); /* still before wrap, no elapsed ticks */
    peer.now_us += GPIB_CFG_NO_ACCEPTOR_US - 1;
    REQUIRE(gpib_executor_step(&dut));
    ++peer.now_us;
    REQUIRE(!gpib_executor_step(&dut));
    finish(GPIB_TERM_NO_ACCEPTOR,0);
    CHECK(!peer.n_cmds && !bus.dio_active[0] && vbus_level(&bus,VBL_ATN));
    for (size_t i=0; i<peer.dr_n; ++i) CHECK(!peer.dr_journal[i].dav);
    stop();
}

static void deadlines(bool receive, bool enabled) {
    start();
    uint8_t dst[2] = {0,0};
    static const uint8_t reply[] = {42};
    gpib_request_t q = send_req("X",1);
    if (receive) {
        q = (gpib_request_t){.kind=GPIB_REQ_RECEIVE,.address=listener,
                            .rx_data=dst,.rx_cap=sizeof(dst)};
        oracle_arm_reply(&peer,reply,sizeof(reply),true);
        oracle_stall_talker(&peer,true);
    } else slow = true;
    if (enabled) q.deadline_us = peer.now_us + 300;
    submit(q);
    if (enabled) {
        finish(GPIB_TERM_TIMEOUT,0);
        CHECK(peer.now_us >= q.deadline_us);
        CHECK(!dst[0] && !peer.rx_len);
#if GPIB_CFG_DIAG_LEVEL > 0
        gpib_diag_report_t failure;
        REQUIRE(gpib_diag_snapshot(&dut,&failure)==GPIB_OK);
        CHECK(failure.reason==GPIB_TERM_TIMEOUT);
        CHECK(failure.wait==(receive ? GPIB_WAIT_DAV : GPIB_WAIT_NRFD));
        if (receive) CHECK(failure.fsm[GPIB_FSM_AH]==GPIB_AH_ACRS);
#endif
    } else {
        pump(80);
        gpib_result_t r;
        CHECK(gpib_result_peek(&dut,txn,&r) == GPIB_NO_RESULT);
        slow = false;
        oracle_stall_talker(&peer,false);
        finish(GPIB_TERM_COMPLETED,1);
        CHECK(receive ? dst[0] == 42 : peer.rx_len == 1);
    }
    stop();
}

/* All possible octets including embedded NL, NUL, high bit and 0xff.
 * END is carried on the last byte only. No Module E buffer in the path. */
static void octets(void) {
    uint8_t tx[256],rx[257] = {0};
    for (unsigned i=0; i<256; ++i) tx[i]=(uint8_t)i;
    start();
    submit(send_req(tx,sizeof(tx)));
    finish(GPIB_TERM_COMPLETED,sizeof(tx));
    REQUIRE(peer.rx_len == sizeof(tx));
    CHECK(!memcmp(peer.rx,tx,sizeof(tx)));
    size_t n = 0;
    for (size_t i=1; i<peer.trace_len; ++i) {
        oracle_trace_t t = peer.trace[i];
        if (!t.atn && t.dav && !peer.trace[i-1].dav) {
            CHECK(t.dio == n && t.eoi == (n == 255));
            ++n;
        }
    }
    CHECK(n == 256);
    oracle_arm_reply(&peer,tx,sizeof(tx),true);
    submit((gpib_request_t){.kind=GPIB_REQ_RECEIVE,.address=listener,
                            .rx_data=rx,.rx_cap=sizeof(rx)});
    gpib_result_t r = finish(GPIB_TERM_COMPLETED,sizeof(tx));
    CHECK(r.end_cause == GPIB_END_EOI && !memcmp(rx,tx,sizeof(tx)));
    stop();
}

/* Application-formatted elements, then codec blocks with embedded
 * terminators. A receiving controller must not parse a DAB as ATN. */
static void roundtrip(const uint8_t *wire, size_t count, bool block_data) {
    uint8_t rx[100];
    REQUIRE(count < sizeof(rx));
    start();
    submit(send_req(wire,count));
    finish(GPIB_TERM_COMPLETED,count);
    REQUIRE(peer.rx_len == count && !memcmp(peer.rx,wire,count));
    oracle_arm_reply(&peer,peer.rx,count,true);
    submit((gpib_request_t){.kind=GPIB_REQ_RECEIVE,.address=listener,
                            .rx_data=rx,.rx_cap=sizeof(rx)});
    gpib_result_t r = finish(GPIB_TERM_COMPLETED,count);
    REQUIRE(r.end_cause == GPIB_END_EOI && !memcmp(rx,wire,count));
    if (block_data) {
        const uint8_t *data;
        size_t len;
        REQUIRE(gpib_4882_parse_block(rx,count,&data,&len));
        CHECK(len == 6 && !memcmp(data,"\0\n,;\x80\xff",6));
    }
    stop();
}

static void elements(void) {
    static const uint8_t text[] =
        "MEAS:CONF AUTO,-10,+1.5E-3,#B101,#Q17,#HFF,\"A\"\"B\";*IDN?\n";
    static const uint8_t response[] = "ON,42,-1.23E+02,#HFF,\"A\"\"B\";LAB,M,0,V1\n";
    static const uint8_t payload[] = {0,10,44,59,128,255};
    roundtrip(text,sizeof(text)-1,false);
    roundtrip(response,sizeof(response)-1,false);
    for (unsigned i=0; i<2; ++i) {
        uint8_t buf[20];
        size_t n = gpib_4882_format_block(buf,sizeof(buf),payload,sizeof(payload),i!=0);
        REQUIRE(n && buf[n-1] == 10);
        roundtrip(buf,n,true);
    }
}

/* A composite request must retain the detailed transport reason. */
static void composite(void) {
    start();
    gpib_address_t absent = {7,0,false};
    gpib_protocol_plan_t p = {.kind=GPIB_SETADD,.count=1,.addresses=&absent};
    gpib_protocol_t job;
    REQUIRE(gpib_protocol_start(&dut,&job,&p) == GPIB_OK);
    gpib_status_t result = GPIB_NO_RESULT;
    for (unsigned k=0; k<1000 && result == GPIB_NO_RESULT; ++k)
        result = gpib_protocol_step(&job);
    REQUIRE(result == GPIB_PORT_ERROR);
    CHECK(job.error == GPIB_PROTO_TRANSFER && job.reason == GPIB_TERM_NO_ACCEPTOR);
    gpib_status_info_t s;
    REQUIRE(gpib_query_status(&dut,&s) == GPIB_OK);
    CHECK(!s.unacked_results && !s.open_transactions);
    stop();
}

void suite_compliance(void) {
#if GPIB_CFG_DIAG_LEVEL > 0
    sample_failure();
#endif
    assertions();
    empty_data();
    empty_command();
    deadlines(false,true);
    deadlines(true,true);
    deadlines(false,false);
    deadlines(true,false);
    octets();
    elements();
    composite();
}

/* Monitor tests share the independent wire peer, never force FSM states. */
#if GPIB_CFG_DIAG_LEVEL >= 2
static void stalled_sender(void) {
    start();
    slow = true;
    gpib_diag_report_t r;
    REQUIRE(gpib_diag_set_stall_us(&dut, 50) == GPIB_OK);
    submit(send_req("A",1));
    REQUIRE(gpib_executor_try_publish(&dut));
    for (unsigned i=0; i<200; ++i) {
        REQUIRE(gpib_executor_step(&dut));
        if (dut.line.seq == GPIB_LSEQ_DATA_TX && dut.line.sh.state == GPIB_SH_SDYS)
            break;
    }
    REQUIRE(dut.line.sh.state == GPIB_SH_SDYS && dut.line.seq == GPIB_LSEQ_DATA_TX);
    peer.freeze_clock = true;
    peer.now_us += 49;
    REQUIRE(gpib_executor_step(&dut));
    REQUIRE(gpib_diag_live(&dut,&r) == GPIB_OK);
    CHECK(r.quiet_us == 49 && !r.stalled && r.wait == GPIB_WAIT_NRFD);
    ++peer.now_us;
    REQUIRE(gpib_executor_step(&dut));
    REQUIRE(gpib_diag_live(&dut,&r) == GPIB_OK);
    CHECK(r.quiet_us == 50 && r.stalled && r.committed == 0);
    CHECK(r.has_txn && r.slot == txn.slot && r.generation == txn.generation);
    CHECK(r.block == block.slot && r.block_generation == block.generation);
    CHECK(gpib_diag_snapshot(&dut,&r) == GPIB_NO_RESULT);
    CHECK(saw("ev=STALL action="));
    CHECK(saw("wait=NRFD quiet_us=50"));
    gpib_trace_info_t a,b;
    REQUIRE(gpib_trace_query(&dut,&a)==GPIB_OK);
    for (unsigned i=0;i<20;++i) REQUIRE(gpib_executor_step(&dut));
    REQUIRE(gpib_trace_query(&dut,&b)==GPIB_OK);
    CHECK(a.count==b.count && a.dropped==b.dropped);
#if GPIB_CFG_DIAG_LEVEL >= 3
    gpib_diag_state_t sh;
    REQUIRE(gpib_diag_state(&dut,GPIB_FSM_SH,&sh)==GPIB_OK);
    CHECK(sh.previous==GPIB_SH_SGNS && sh.state==GPIB_SH_SDYS);
    CHECK(sh.elapsed_us==50 && sh.cause==GPIB_WHY_NEW_BYTE);
#endif
    slow = false;
    REQUIRE(gpib_executor_step(&dut));
    REQUIRE(gpib_diag_live(&dut,&r)==GPIB_OK);
    CHECK(!r.stalled && !r.quiet_us && r.wait==GPIB_WAIT_NDAC);
    CHECK(saw("ev=RESUME action="));
#if GPIB_CFG_DIAG_LEVEL >= 3
    REQUIRE(gpib_diag_state(&dut,GPIB_FSM_SH,&sh)==GPIB_OK);
    CHECK(sh.state==GPIB_SH_STRS && sh.cause==GPIB_WHY_T1_RFD);
#if GPIB_CFG_TRACE_EVENTS >= 4
    CHECK(saw("fsm=SH from=SDYS to=STRS cause=T1_RFD dwell_us=50"));
#endif
#endif
    peer.freeze_clock = false;
    finish(GPIB_TERM_COMPLETED,1);
    CHECK(peer.rx_len == 1 && peer.rx[0]=='A');
    CHECK(gpib_diag_snapshot(&dut,&r)==GPIB_NO_RESULT);
    stop();
}

static void wrap_and_sampling(void) {
    start();
    slow = true;
    submit(send_req("W",1));
    pump(16);
    REQUIRE(dut.line.sh.state == GPIB_SH_SDYS);
    peer.freeze_clock = true;
    peer.now_us = UINT64_MAX - 4;
    REQUIRE(gpib_diag_set_stall_us(&dut,10)==GPIB_OK);
    sample_error = true;
    peer.now_us += 9;
    pump(1);
    gpib_diag_report_t r;
    REQUIRE(gpib_diag_live(&dut,&r)==GPIB_OK);
    CHECK(!r.stalled && r.sample_failed && r.sampled && r.wait==GPIB_WAIT_PORT_SAMPLE);
    ++peer.now_us;
    pump(1);
    REQUIRE(gpib_diag_live(&dut,&r)==GPIB_OK);
    CHECK(r.stalled && r.quiet_us==10 && r.process_gap_us==1);
    peer.now_us += 100;
    pump(1);
    CHECK(saw("ev=PROCESS_GAP action="));
    CHECK(saw("gap_us=100"));
    REQUIRE(gpib_diag_set_stall_us(&dut,0)==GPIB_OK);
    peer.now_us += 100000;
    pump(1);
    REQUIRE(gpib_diag_live(&dut,&r)==GPIB_OK);
    CHECK(!r.stalled && r.process_gap_us==100000);
    sample_error = slow = peer.freeze_clock = false;
    finish(GPIB_TERM_COMPLETED,1);
    stop();
}
#endif

#if GPIB_CFG_DIAG_LEVEL > 0
static bool busy_sink(void *user, const char *line, size_t n) {
    (void)user; (void)line; (void)n;
    return false;
}

static void snapshots(void) {
    start();
    gpib_diag_report_t first, next;
    slow = true;
    gpib_request_t q = send_req("AB",2);
    q.deadline_us = peer.now_us + 300;
    submit(q);
    finish(GPIB_TERM_TIMEOUT,0);
    REQUIRE(gpib_diag_snapshot(&dut,&first)==GPIB_OK);
    CHECK(first.reason==GPIB_TERM_TIMEOUT && first.action_state==GPIB_ACTION_ACTIVE);
    CHECK(first.phase==GPIB_LSEQ_DATA_TX && first.wait==GPIB_WAIT_NRFD);
    CHECK(first.fsm[GPIB_FSM_SH]==GPIB_SH_SDYS && (first.lines & 6u)==6u);
    CHECK(first.sampled && !first.sample_failed && first.length==2 && !first.uncertain);
    CHECK(first.quiet_us>0 && first.slot==txn.slot && first.generation==txn.generation);
    slow = false;
    for (size_t i=0;i<=GPIB_CFG_TRACE_EVENTS;++i)
        REQUIRE(gpib_diag_visa(&dut,1,UINT32_MAX)==GPIB_OK);
    gpib_diag_stream_t reader = {0};
    REQUIRE(gpib_diag_poll(&dut,&reader,0,0,busy_sink,NULL)==GPIB_BUSY_RESOURCES);
    CHECK(!reader.snapshot_id && !reader.next);
    const char *needle = "ev=SNAPSHOT id=1 reason=TIMEOUT";
    REQUIRE(gpib_diag_poll(&dut,&reader,0,0,match_line,&needle)==GPIB_OK);
    CHECK(!needle && !reader.next && reader.snapshot_id==first.snapshot_id);
    CHECK(saw("phase=DATA_TX sh=SDYS"));
    CHECK(saw("wait=NRFD quiet_us="));
    needle = "ev=SNAPSHOT";
    REQUIRE(gpib_diag_poll(&dut,&reader,0,0,match_line,&needle)==GPIB_OK);
    CHECK(needle!=NULL);
    REQUIRE(gpib_recover(&dut)==GPIB_OK);
    disconnected = true;
    submit(send_req("B",1));
    finish(GPIB_TERM_NO_ACCEPTOR,0);
    REQUIRE(gpib_diag_snapshot(&dut,&next)==GPIB_OK);
    CHECK(next.snapshot_id==first.snapshot_id && next.time_us==first.time_us &&
          next.reason==first.reason && next.generation==first.generation);
    REQUIRE(gpib_diag_clear_snapshot(&dut)==GPIB_OK);
    CHECK(gpib_diag_snapshot(&dut,&next)==GPIB_NO_RESULT);
    submit(send_req("C",1));
    finish(GPIB_TERM_NO_ACCEPTOR,0);
    REQUIRE(gpib_diag_snapshot(&dut,&next)==GPIB_OK);
    CHECK(next.snapshot_id!=first.snapshot_id && next.reason==GPIB_TERM_NO_ACCEPTOR);
    CHECK(next.fsm[GPIB_FSM_SH]==GPIB_SH_SDYS && next.wait==GPIB_WAIT_NO_ACCEPTOR_CHECK);
    CHECK(!(next.drive & 1u));
    stop();
}

static void ifc_in_flight(void) {
    start();
    submit(send_req("Q",1));
    REQUIRE(gpib_executor_try_publish(&dut));
    for (unsigned i=0;i<200;++i) {
        REQUIRE(gpib_executor_step(&dut));
        if (dut.line.seq==GPIB_LSEQ_DATA_TX && dut.line.sh.state==GPIB_SH_STRS) break;
    }
    REQUIRE(dut.line.sh.state==GPIB_SH_STRS);
    irq.type=GPIB_PEVT_IFC;
    REQUIRE(!gpib_executor_step(&dut));
    gpib_diag_report_t r;
    REQUIRE(gpib_diag_snapshot(&dut,&r)==GPIB_OK);
    CHECK(r.reason==GPIB_TERM_IFC && r.wait==GPIB_WAIT_NDAC && r.uncertain);
    CHECK(r.fsm[GPIB_FSM_SH]==GPIB_SH_STRS && dut.line.sh.state==GPIB_SH_SIDS);
    CHECK((r.drive & 1u) && r.committed==0);
#if GPIB_CFG_DIAG_LEVEL >= 3
    gpib_diag_state_t st;
    REQUIRE(gpib_diag_state(&dut,GPIB_FSM_SH,&st)==GPIB_OK);
    CHECK(st.previous==GPIB_SH_STRS && st.cause==GPIB_WHY_IFC);
#endif
    finish(GPIB_TERM_IFC,0);
    stop();
}
#endif

#if GPIB_CFG_DIAG_LEVEL > 0
static void queued_expiry(void) {
    start();
    slow = true;
    submit(send_req("A",1));
    pump(12);
    REQUIRE(dut.line.seq==GPIB_LSEQ_DATA_TX);
    gpib_handle_t t,b;
    gpib_request_t req = send_req("B",1);
    req.deadline_us=peer.now_us+1;
    REQUIRE(gpib_submit(&dut,&req,&t,&b)==GPIB_OK);
    pump(2);
    gpib_diag_report_t r;
    REQUIRE(gpib_diag_snapshot(&dut,&r)==GPIB_OK);
    CHECK(r.reason==GPIB_TERM_TIMEOUT && r.wait==GPIB_WAIT_DISPATCH);
    CHECK(r.has_txn && r.slot==t.slot && r.generation==t.generation);
    CHECK(!r.has_action && !r.uncertain && !r.committed);
    REQUIRE(gpib_result_ack(&dut,b)==GPIB_OK);
    REQUIRE(gpib_result_ack(&dut,t)==GPIB_OK);
    slow=false;
    finish(GPIB_TERM_COMPLETED,1);
    stop();
}
#endif

void suite_monitor(void) {
    gpib_diag_report_t r;
    gpib_diag_state_t st;
    CHECK(gpib_diag_live(NULL,&r)==GPIB_INVALID_ARGUMENT);
    CHECK(gpib_diag_state(&dut,GPIB_FSM_COUNT,&st)==GPIB_INVALID_ARGUMENT);
    start();
#if GPIB_CFG_DIAG_LEVEL > 0
    CHECK(gpib_diag_snapshot(&dut,&r)==GPIB_NO_RESULT);
    REQUIRE(gpib_diag_live(&dut,&r)==GPIB_OK);
    CHECK(!r.stalled && !r.has_action && r.wait==GPIB_WAIT_IDLE);
#else
    CHECK(gpib_diag_snapshot(&dut,&r)==GPIB_UNSUPPORTED);
    CHECK(gpib_diag_clear_snapshot(&dut)==GPIB_UNSUPPORTED);
    CHECK(gpib_diag_live(&dut,&r)==GPIB_UNSUPPORTED);
#endif
#if GPIB_CFG_DIAG_LEVEL >= 3
    for (unsigned id=0;id<GPIB_FSM_COUNT;++id) {
        REQUIRE(gpib_diag_state(&dut,(gpib_diag_machine_t)id,&st)==GPIB_OK);
        CHECK(st.state==r.fsm[id] && st.entered_us+st.elapsed_us==peer.now_us);
    }
#else
    CHECK(gpib_diag_state(&dut,GPIB_FSM_SH,&st)==GPIB_UNSUPPORTED);
#endif
    stop();
#if GPIB_CFG_DIAG_LEVEL >= 2
    stalled_sender();
    wrap_and_sampling();
#endif
#if GPIB_CFG_DIAG_LEVEL > 0
    snapshots();
    ifc_in_flight();
    queued_expiry();
#endif
}
