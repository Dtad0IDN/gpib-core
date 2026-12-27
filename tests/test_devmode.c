#include <string.h>

#include "gpib/gpib.h"
#include "gpib/gpib_port.h"
#include "gpib/gpib_storage.h"
#include "mock_ctrl.h"
#include "test_util.h"
#include "vbus.h"

/* Device-role E2E: the core (device at address 5) exchanges with a
 * simulated external controller on the wired-OR vbus.
 *
 * Build placement: the full exchange tests are compiled into the
 * DEVICE-role binary (DEVLINE_DEVICE_BUILD); the controller-role suite
 * compiles only the negative surface (device APIs must be refused). */

#ifdef DEVLINE_DEVICE_BUILD

#include "gpib/gpib_4882.h"
#include "../src/gpib_internal.h"

#if GPIB_CFG_DIAG_LEVEL >= 3
static void check_transition(gpib_context_t *ctx, gpib_diag_machine_t machine,
    unsigned state, unsigned cause) {
    gpib_diag_state_t st;
    REQUIRE(gpib_diag_state(ctx, machine, &st)==GPIB_OK);
    CHECK(st.state==state && st.cause==cause);
}
#define EXPECT_EDGE(id, state, cause) check_transition(&ctx, GPIB_FSM_##id, state, cause)
#else
#define EXPECT_EDGE(id, state, cause) ((void)0)
#endif

static uint8_t s_pat[32];
static uint8_t s_sink[32];

static void start_dev(gpib_context_t *ctx, mock_ctrl_port_t *p) {
    gpib_init_params_t ip;
    mock_ctrl_init(p, 0); /* external controller at address 0 */
    memset(&ip, 0, sizeof(ip));
    ip.system_controller = false; /* a device is never the system ctrl */
    ip.own_address.primary = 5;
    ip.port = &p->base;
    CHECK(gpib_init(ctx, &ip) == GPIB_OK);
    CHECK(gpib_start(ctx) == GPIB_OK);
}

static void fill(void) {
    for (size_t i = 0; i < sizeof(s_pat); i++) {
        s_pat[i] = (uint8_t)(0xC0u + i);
    }
}

/* DV-01: controller reads from the device: supply + MTA addressing. */
static void dv_01_supply(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t port;
    gpib_handle_t t = { 0, 0, 0, 0, 0 };
    gpib_handle_t b = { 0, 0, 0, 0, 0 };
    gpib_result_t res;
    int guard = 0;
    fill();
    start_dev(&ctx, &port);
    CHECK(gpib_device_supply(&ctx, s_pat, sizeof(s_pat), &t, &b) == GPIB_OK);
    mock_ctrl_read(&port, 5, sizeof(s_pat));
    while ((!port.c.done || gpib_result_peek(&ctx, t, &res) != GPIB_OK) &&
           guard++ < 20000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(guard < 20000);
    CHECK(port.c.rx_len == sizeof(s_pat));
    CHECK(memcmp(port.c.rx, s_pat, sizeof(s_pat)) == 0);
    CHECK(gpib_result_peek(&ctx, t, &res) == GPIB_OK);
    CHECK(res.reason == GPIB_TERM_COMPLETED);
    CHECK(res.bytes_confirmed == sizeof(s_pat));
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

/* DV-02: controller writes to the device: sink + MLA addressing + EOI. */
static void dv_02_sink(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t port;
    gpib_handle_t t = { 0, 0, 0, 0, 0 };
    gpib_handle_t b = { 0, 0, 0, 0, 0 };
    gpib_result_t res;
    int guard = 0;
    fill();
    memset(s_sink, 0, sizeof(s_sink));
    start_dev(&ctx, &port);
    CHECK(gpib_device_sink(&ctx, s_sink, sizeof(s_sink), &t, &b) == GPIB_OK);
    mock_ctrl_write(&port, 5, s_pat, sizeof(s_pat));
    while ((!port.c.done || gpib_result_peek(&ctx, t, &res) != GPIB_OK) &&
           guard++ < 20000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(guard < 20000);
    CHECK(memcmp(s_sink, s_pat, sizeof(s_pat)) == 0);
    CHECK(gpib_result_peek(&ctx, t, &res) == GPIB_OK);
    CHECK(res.reason == GPIB_TERM_COMPLETED);
    CHECK(res.end_cause == GPIB_END_EOI); /* controller sent EOI */
    CHECK(res.bytes_confirmed == sizeof(s_pat));
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

/* DV-03: addressed device commands land in the service channel. */
static void dv_03_service_channel(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t port;
    uint8_t cmd = 0;
    int guard = 0;
    start_dev(&ctx, &port);
    /* Address the device as listener, then Group Execute Trigger. */
    {
        uint8_t seq[3] = { 0x3Fu, 0x25u, 0x08u }; /* UNL, MLA(5), GET */
        mock_ctrl_cmds(&port, seq, 3);
    }
    while (gpib_poll_device_event(&ctx, &cmd) != GPIB_OK && guard++ < 2000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(guard < 2000);
    CHECK(cmd == 0x08u); /* GET */
    /* And a universal command without addressing: DCL. */
    {
        uint8_t seq[1] = { 0x14u };
        mock_ctrl_cmds(&port, seq, 1);
    }
    guard = 0;
    while (gpib_poll_device_event(&ctx, &cmd) != GPIB_OK && guard++ < 2000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(guard < 2000);
    CHECK(cmd == 0x14u); /* DCL */
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

/* DV-04: module E vertical slice — the external controller programs the
 * device ("*ESE 1\n*OPC\n"), the 488.2 model raises SRQ, the poll reads
 * STB = ESB|RQS, and the request clears after being serviced. */
static void dv_04_module_e(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t port;
    gpib_handle_t t = { 0, 0, 0, 0, 0 };
    gpib_handle_t b = { 0, 0, 0, 0, 0 };
    gpib_result_t res;
    gpib_4882_t mod;
    static const char prog[] = "*ESE 1;*SRE 32;*OPC\n";
    int guard = 0;
    start_dev(&ctx, &port);
    gpib_4882_init(&mod, "KILO,GPIB-CORE,0,1.0");
    gpib_4882_set_pending(&mod, true);
    /* Write the program message into the device sink. */
    CHECK(gpib_device_sink(&ctx, s_sink, sizeof(s_sink), &t, &b) == GPIB_OK);
    mock_ctrl_write(&port, 5, (const uint8_t *)prog, sizeof(prog) - 1u);
    while ((gpib_result_peek(&ctx, t, &res) != GPIB_OK ||
            res.bytes_confirmed == 0) && guard++ < 20000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(guard < 20000);
    CHECK(memcmp(s_sink, prog, sizeof(prog) - 1u) == 0);
    /* Feed the received message into module E and push STB/rsv to core. */
    CHECK(gpib_4882_feed(&mod, (const char *)s_sink, res.bytes_confirmed));
    CHECK(mod.esr == 0x80 && !mod.rsv);
    REQUIRE(gpib_4882_publish(&ctx, &mod) == GPIB_OK);
    for (unsigned i = 0; i < 10; ++i) REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(!vbus_level(&port.c.bus, VBL_SRQ));
    gpib_4882_set_pending(&mod, false);
    CHECK(mod.esr == 0x81u); /* PON (init) + OPC bit (ESE 1 enables it) */
    CHECK(mod.ese == 0x01u);
    CHECK(mod.sre == 0x20u); /* ESB enabled for service requests */
    CHECK(mod.stb == 0x20u);
    CHECK(mod.rsv); /* MSS: ESB AND SRE.5 — the SRE gate now honored */
    REQUIRE(gpib_4882_publish(&ctx, &mod) == GPIB_OK);
    /* SRQ appears on the bus. */
    guard = 0;
    while (!vbus_level(&port.c.bus, VBL_SRQ) && guard++ < 200) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(vbus_level(&port.c.bus, VBL_SRQ));
    /* Serial poll: SPE arms the talker pair (wait for the handshake to
     * complete before the read replaces the wires); then read the STB. */
    {
        uint8_t spe = 0x18u;
        mock_ctrl_cmds(&port, &spe, 1);
    }
    guard = 0;
    while (!port.c.done && guard++ < 2000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(guard < 2000);
    CHECK(ctx.line.tk.sp == GPIB_T_SPMS);
    mock_ctrl_read(&port, 5, 1);
    guard = 0;
    while (!port.c.done && guard++ < 20000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(guard < 20000);
    CHECK(port.c.rx_len == 1);
    CHECK(port.c.rx[0] == (uint8_t)(0x20u | 0x40u)); /* ESB | RQS */
    /* Serviced: rsv self-cleared, SRQ released. */
    CHECK(!ctx.device_rsv);
    guard = 0;
    while (vbus_level(&port.c.bus, VBL_SRQ) && guard++ < 200) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(!vbus_level(&port.c.bus, VBL_SRQ));
    {
        uint8_t spd = 0x19u;
        mock_ctrl_cmds(&port, &spd, 1);
    }
    for (int i = 0; i < 50; i++) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(ctx.line.tk.sp == GPIB_T_SPIS); /* SPD closed the poll */
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

/* DV-05: DF-event overflow is a mandatory-delivery VIOLATION: the fault
 * latches (GPIB_FAULT_DF_EVENT_LOST), the counter keeps the evidence,
 * and the application can still observe it via the snapshot. */
static void dv_05_df_overflow_fault(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t port;
    gpib_fault_snapshot_t snap;
    uint8_t cmd = 0;
    int guard = 0;
    start_dev(&ctx, &port);
    /* Address the device, then flood GET past the DF ring capacity. */
    {
        uint8_t seq[3] = { 0x3Fu, 0x25u, 0x08u };
        mock_ctrl_cmds(&port, seq, 3);
    }
    guard = 0;
    while (gpib_poll_device_event(&ctx, &cmd) != GPIB_OK && guard++ < 2000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(guard < 2000);
    CHECK(!ctx.fault_latched); /* first trigger delivered cleanly */
    for (int round = 0; round < 3 * GPIB_CFG_DF_EVENTS; round++) {
        uint8_t get[1] = { 0x08u };
        mock_ctrl_cmds(&port, get, 1);
        guard = 0;
        while (port.c.st != 4 && guard++ < 1000) {
            CHECK(gpib_process(&ctx) == GPIB_OK);
        }
        CHECK(guard < 1000);
    }
    CHECK(ctx.df_evt_dropped >= 1);
    CHECK(ctx.fault_latched);
    CHECK(ctx.fault_code == GPIB_FAULT_DF_EVENT_LOST);
    CHECK(gpib_get_fault_snapshot(&ctx, &snap) == GPIB_OK);
    CHECK(snap.fault_latched);
    CHECK(snap.fault_code == GPIB_FAULT_DF_EVENT_LOST);
    CHECK(snap.df_events_dropped == ctx.df_evt_dropped);
#if GPIB_CFG_DIAG_LEVEL > 0
    gpib_diag_report_t first;
    REQUIRE(gpib_diag_snapshot(&ctx, &first)==GPIB_OK);
    CHECK(first.fault==GPIB_FAULT_DF_EVENT_LOST && first.fsm[GPIB_FSM_DT]==GPIB_DT_DTAS);
#endif
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

/* DV-D01 (final audit, probe-H scenario): a controller that ABORTS the
 * serial poll mid-STB (asserts ATN without accepting the byte -- the
 * routine timeout path with a hung instrument) and then reads data must
 * receive the DATA FIRST. The old code kept the spas_tx_active latch
 * alive: the stale STB was later injected as the FIRST data byte
 * (0x62 'D' 'A' 'T' 'A' '!' instead of "DATA!"), and without a repeat
 * poll the supply could never even start. */
static void dv_d01_spas_abort(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t port;
    gpib_handle_t t = { 0, 0, 0, 0, 0 };
    gpib_handle_t b = { 0, 0, 0, 0, 0 };
    gpib_result_t res;
    int guard = 0;
    fill();
    start_dev(&ctx, &port);
    CHECK(gpib_device_set_stb(&ctx, 0x22u) == GPIB_OK);
    CHECK(gpib_device_service_request(&ctx, true) == GPIB_OK);
    /* Arm the poll: SPE, then address us as talker. */
    {
        uint8_t spe = 0x18u;
        mock_ctrl_cmds(&port, &spe, 1);
    }
    guard = 0;
    while (ctx.line.tk.sp != GPIB_T_SPMS && guard++ < 2000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    REQUIRE(guard < 2000);
    mock_ctrl_read(&port, 5, 1);
    /* Run until the core raises DAV with the STB (the latch arms when
     * SPAS is reached with ATN released -- the mock's own addressing
     * also raises DAV, so wait on the latch itself). */
    guard = 0;
    while (!ctx.spas_tx_active && guard++ < 20000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    REQUIRE(guard < 20000);
    REQUIRE(ctx.spas_tx_active); /* mid-STB: the latch is set */
    /* ABORT the poll: a THIRD participant steals ATN without the byte
     * being accepted (the mock's own model stays coherent). */
    vbus_attach_as(&port.c.bus, 2);
    vbus_assert(&port.c.bus, 2, VBL_ATN);
    guard = 0;
    while (ctx.spas_tx_active && guard++ < 20000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    REQUIRE(guard < 20000); /* D01: the latch DIED with the abort */
    vbus_release(&port.c.bus, 2, VBL_ATN);
    /* Close the poll properly: SPD (the mock drives ATN itself). */
    {
        uint8_t spd = 0x19u;
        mock_ctrl_cmds(&port, &spd, 1);
    }
    guard = 0;
    while (ctx.line.tk.sp != GPIB_T_SPIS && guard++ < 20000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    REQUIRE(guard < 20000);
    /* The controller reads data: the supply must deliver 'D' first. */
    CHECK(gpib_device_supply(&ctx, (const uint8_t *)"DATA!", 5, &t, &b) ==
          GPIB_OK);
    mock_ctrl_read(&port, 5, 5);
    guard = 0;
    while ((!port.c.done || gpib_result_peek(&ctx, t, &res) != GPIB_OK) &&
           guard++ < 20000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    REQUIRE(guard < 20000);
    REQUIRE(port.c.rx_len == 5u); /* exactly DATA!, no phantom STB */
    CHECK(port.c.rx[0] == (uint8_t)'D');
    CHECK(port.c.rx[1] == (uint8_t)'A');
    CHECK(port.c.rx[2] == (uint8_t)'T');
    CHECK(port.c.rx[3] == (uint8_t)'A');
    CHECK(port.c.rx[4] == (uint8_t)'!');
    CHECK(res.reason == GPIB_TERM_COMPLETED);
    CHECK(res.bytes_confirmed == 5);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

/* DV-06 (audit NV: helper response lifetime): the response pointer
 * from gpib_4882_response() must stay valid and unchanged while the
 * device supply action holds zero-copy ownership of the buffer -- the
 * integration must not modify it before ACK. */
static void dv_06_response_lifetime(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t port;
    gpib_handle_t t = { 0, 0, 0, 0, 0 };
    gpib_handle_t b = { 0, 0, 0, 0, 0 };
    gpib_result_t res;
    gpib_4882_t mod;
    static const char prog[] = "*IDN?\n";
    int guard = 0;
    const char *resp1;
    size_t len1 = 0;
    start_dev(&ctx, &port);
    gpib_4882_init(&mod, "KILO,GPIB-CORE,0,1.0");
    /* Program the query and let module E produce the response. */
    CHECK(gpib_device_sink(&ctx, s_sink, sizeof(s_sink), &t, &b) ==
          GPIB_OK);
    mock_ctrl_write(&port, 5, (const uint8_t *)prog, sizeof(prog) - 1u);
    while ((gpib_result_peek(&ctx, t, &res) != GPIB_OK ||
            res.bytes_confirmed == 0) && guard++ < 20000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(guard < 20000);
    CHECK(gpib_4882_feed(&mod, (const char *)s_sink,
                         res.bytes_confirmed));
    resp1 = gpib_4882_response(&mod, &len1);
    REQUIRE(resp1 != NULL);
    REQUIRE(len1 == 20u); /* the identity string */
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    /* Supply the helper's response buffer DIRECTLY (true zero-copy: the
     * audit correctly noted that copying to supply_buf tested stability,
     * not ownership -- the core holds a borrowed pointer to the helper's
     * internal buffer through the entire bus exchange). */
    CHECK(gpib_device_supply(&ctx, (const uint8_t *)resp1, len1,
                             &t, &b) == GPIB_OK);
    /* While the supply is in flight, the helper's response buffer must
     * stay untouched (zero-copy: the supply action reads it). */
    {
        const char *resp2;
        size_t len2 = 0;
        for (int i = 0; i < 100; i++) {
            CHECK(gpib_process(&ctx) == GPIB_OK);
        }
        resp2 = gpib_4882_response(&mod, &len2);
        CHECK(resp2 == resp1); /* same pointer, no reallocation */
        CHECK(len2 == len1);   /* same length, no truncation */
        /* The helper's buffer bytes are what the mock receives. */
        for (size_t i = 0; i < len2; i++) {
            CHECK((uint8_t)resp2[i] == (uint8_t)resp1[i]);
        }
    }
    /* Complete the supply. */
    mock_ctrl_read(&port, 5, len1);
    guard = 0;
    while ((!port.c.done || gpib_result_peek(&ctx, t, &res) != GPIB_OK) &&
           guard++ < 20000) {
        CHECK(gpib_process(&ctx) == GPIB_OK);
    }
    CHECK(guard < 20000);
    CHECK(res.reason == GPIB_TERM_COMPLETED);
    CHECK(res.bytes_confirmed == len1);
    /* The helper buffer is STILL valid after the supply completes
     * (zero-copy: the same pointer, same bytes). */
    {
        const char *resp3 = gpib_4882_response(&mod, &len1);
        CHECK(resp3 == resp1);
        CHECK(memcmp(resp3, resp1, len1) == 0);
    }
    gpib_4882_response_consumed(&mod);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

/* DV-07 (is_rx for multi-block DEV_RX): the second sink block must get
 * is_rx=true like the first, so gpib_result_view would expose its data
 * before ACK. The submit_block path used to set is_rx=false (only
 * READ was checked). Direct flag check: the full multi-block DEV_RX
 * bus exchange is a separate integration concern. */
static void dv_07_multiblock_dev_rx_is_rx(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t port;
    gpib_handle_t t = { 0, 0, 0, 0, 0 };
    gpib_handle_t b1 = { 0, 0, 0, 0, 0 };
    gpib_handle_t b2 = { 0, 0, 0, 0, 0 };
    static uint8_t sink1[4];
    static uint8_t sink2[4];
    start_dev(&ctx, &port);
    CHECK(gpib_device_sink(&ctx, sink1, 4, &t, &b1) == GPIB_OK);
    CHECK(gpib_submit_block(&ctx, t, sink2, 4, &b2) == GPIB_OK);
    /* Both blocks carry is_rx=true (the mutation flips it to false). */
    CHECK(ctx.block[b1.slot].is_rx == true);
    CHECK(ctx.block[b2.slot].is_rx == true);
    /* Clean up: cancel the txn and drain. */
    CHECK(gpib_request_cancel(&ctx, t) == GPIB_OK);
    {
        gpib_result_t res;
        int guard = 0;
        while (gpib_result_peek(&ctx, t, &res) != GPIB_OK &&
               guard++ < 20000) {
            CHECK(gpib_process(&ctx) == GPIB_OK);
        }
        REQUIRE(guard < 20000);
    }
    CHECK(gpib_result_ack(&ctx, b2) == GPIB_OK || b2.generation == 0u);
    CHECK(gpib_result_ack(&ctx, b1) == GPIB_OK || b1.generation == 0u);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    {
        int guard = 0;
        while (ctx.lifecycle != (uint8_t)GPIB_LC_DRAINING &&
               guard++ < 20000) {
            CHECK(gpib_process(&ctx) == GPIB_OK);
        }
        REQUIRE(guard < 20000);
    }
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

/* Run to ATN release and allow a fresh data-mode sample. */
static void dv_commands(gpib_context_t *ctx, mock_ctrl_port_t *port,
    const uint8_t *cmds, size_t count) {
    REQUIRE(count <= sizeof(port->c.cmds));
    mock_ctrl_cmds(port, cmds, count);
    unsigned guard = 0;
    while (!port->c.done && guard++ < 500)
        REQUIRE(gpib_process(ctx) == GPIB_OK);
    REQUIRE(guard < 500);
    REQUIRE(gpib_process(ctx) == GPIB_OK);
}

static void dv_addressing(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t port;
    start_dev(&ctx, &port);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x45, 0x26 }, 2);
    CHECK(ctx.line.tk.state == GPIB_T_TACS && !ctx.line.addr.lads);
    EXPECT_EDGE(T, GPIB_T_TACS, GPIB_WHY_ATN_OFF);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x5f }, 1);
    CHECK(ctx.line.tk.state == GPIB_T_TIDS && !ctx.line.addr.tads);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x45, 0x25, 0x27 }, 3);
    CHECK(ctx.line.ln.state == GPIB_L_LACS && !ctx.line.addr.tads);
    CHECK(vbus_level(&port.c.bus, VBL_NRFD) && vbus_level(&port.c.bus, VBL_NDAC));
    dv_commands(&ctx, &port, (uint8_t[]){ 0x3f }, 1);
    CHECK(ctx.line.ln.state == GPIB_L_LIDS && !ctx.line.addr.lads);
    EXPECT_EDGE(L, GPIB_L_LIDS, GPIB_WHY_COMMAND + GPIB_CMD_UNL);
    CHECK(!vbus_level(&port.c.bus, VBL_NRFD) && !vbus_level(&port.c.bus, VBL_NDAC));

    REQUIRE(gpib_set_address(&ctx, (gpib_address_t){ 8, 3, true }) == GPIB_OK);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x25, 0x45, 0x63 }, 3);
    CHECK(!ctx.line.addr.tads && !ctx.line.addr.lads);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x48 }, 1);
    CHECK(!ctx.line.addr.tads && ctx.line.tk.sec == GPIB_T_TPAS);
    EXPECT_EDGE(TE, GPIB_T_TPAS, GPIB_WHY_COMMAND + GPIB_CMD_MTA);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x63, 0x62 }, 2);
    CHECK(!ctx.line.addr.tads && ctx.line.tk.sec == GPIB_T_TPAS);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x63 }, 1);
    CHECK(ctx.line.addr.tads && ctx.line.tk.state == GPIB_T_TACS);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x28, 0x64 }, 2);
    CHECK(ctx.line.addr.tads && !ctx.line.addr.lads);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x63 }, 1);
    CHECK(!ctx.line.addr.tads && ctx.line.addr.lads);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x48, 0x64 }, 2);
    CHECK(!ctx.line.addr.tads && ctx.line.addr.lads);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x63 }, 1);
    CHECK(ctx.line.addr.tads && !ctx.line.addr.lads);
    vbus_assert(&port.c.bus, 1, VBL_IFC);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(!ctx.line.addr.tads && ctx.line.tk.sec == GPIB_T_TPAS);
    vbus_release(&port.c.bus, 1, VBL_IFC);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x28 }, 1);
    CHECK(!ctx.line.addr.lads && ctx.line.ln.sec == GPIB_L_LPAS);
    EXPECT_EDGE(LE, GPIB_L_LPAS, GPIB_WHY_COMMAND + GPIB_CMD_MLA);
    CHECK(!vbus_level(&port.c.bus, VBL_NRFD) && !vbus_level(&port.c.bus, VBL_NDAC));
    dv_commands(&ctx, &port, (uint8_t[]){ 0x14, 0x63 }, 2);
    CHECK(!ctx.line.addr.lads && ctx.line.ln.sec == GPIB_L_LPIS);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

static void dv_extended_data(bool tx) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t port;
    gpib_handle_t t = { 0 }, b = { 0 };
    gpib_result_t res;
    start_dev(&ctx, &port);
    fill();
    REQUIRE(gpib_set_address(&ctx, (gpib_address_t){ 5, 3, true }) == GPIB_OK);
    if (tx) {
        REQUIRE(gpib_device_supply(&ctx, s_pat, 4, &t, &b) == GPIB_OK);
        mock_ctrl_read(&port, 5, 4);
        port.c.cmds[port.c.n_cmds++] = 0x63;
    } else {
        memset(s_sink, 0, sizeof(s_sink));
        REQUIRE(gpib_device_sink(&ctx, s_sink, 4, &t, &b) == GPIB_OK);
        mock_ctrl_write(&port, 5, s_pat, 4);
        port.c.cmds[3] = port.c.cmds[2]; /* insert SAD before MTA(ctrl) */
        port.c.cmds[2] = 0x63;
        port.c.n_cmds = 4;
    }
    unsigned guard = 0;
    while ((!port.c.done || gpib_result_peek(&ctx, t, &res) != GPIB_OK) &&
           guard++ < 1000)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(guard < 1000);
    CHECK(res.reason == GPIB_TERM_COMPLETED && res.bytes_confirmed == 4);
    CHECK(!memcmp(tx ? port.c.rx : s_sink, s_pat, 4));
    CHECK(tx ? port.c.rx_len == 4 : res.end_cause == GPIB_END_EOI);
    CHECK(port.c.bus.conflicts == 0);
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

static void dv_extended_poll(bool rsv) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t port;
    start_dev(&ctx, &port);
    REQUIRE(gpib_set_address(&ctx, (gpib_address_t){ 5, 3, true }) == GPIB_OK);
    REQUIRE(gpib_device_set_stb(&ctx, 0x55) == GPIB_OK);
    REQUIRE(gpib_device_service_request(&ctx, rsv) == GPIB_OK);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x18, 0x45, 0x64 }, 3);
    CHECK(ctx.line.tk.state == GPIB_T_TIDS && ctx.line.tk.sp == GPIB_T_SPMS);
    EXPECT_EDGE(SP, GPIB_T_SPMS, GPIB_WHY_COMMAND + GPIB_CMD_SPE);
    CHECK(!vbus_level(&port.c.bus, VBL_DAV) && !port.c.bus.dio_active[0]);
    /* Hold ATN released for two STBs. RQS is constant throughout SPAS. */
    mock_ctrl_read(&port, 5, 2);
    port.c.cmds[port.c.n_cmds++] = 0x63;
    unsigned guard = 0;
    while (!port.c.done && guard++ < 500)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(guard < 500 && port.c.rx_len == 2);
    CHECK(port.c.rx[0] == (rsv ? 0x55 : 0x15));
    CHECK(port.c.rx[1] == port.c.rx[0]);
    CHECK(ctx.line.tk.state == GPIB_T_SPAS);
    dv_commands(&ctx, &port, (uint8_t[]){ 0x5f, 0x19 }, 2);
    CHECK(ctx.line.tk.state == GPIB_T_TIDS && ctx.line.tk.sp == GPIB_T_SPIS);
    CHECK(!port.c.bus.dio_active[0] && port.c.bus.conflicts == 0);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

static void expect_df(gpib_context_t *ctx, gpib_df_event_kind_t kind,
    uint8_t origin, gpib_rl_state_t state) {
    gpib_df_event_t ev = { 0 };
    gpib_status_t status = gpib_poll_df_event(ctx, &ev);
    CHECK(status == GPIB_OK);
    if (status == GPIB_OK) {
        CHECK(ev.kind == kind);
        if (kind == GPIB_DF_CLEAR) CHECK(ev.origin == origin);
        if (kind == GPIB_DF_REMOTE_STATE) CHECK(ev.rl_state == state);
    }
}

static void empty_df(gpib_context_t *ctx) {
    gpib_df_event_t ev;
    CHECK(gpib_poll_df_event(ctx, &ev) == GPIB_NO_RESULT);
}

static void end_df(gpib_context_t *ctx) {
    CHECK(gpib_request_shutdown(ctx) == GPIB_OK);
    CHECK(gpib_process(ctx) == GPIB_OK);
    CHECK(gpib_deinit(ctx) == GPIB_OK);
}

static void dv_remote(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t p;
    start_dev(&ctx, &p);
    vbus_assert(&p.c.bus, 1, VBL_REN);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x25, 0x01, 0x26 }, 3);
    /* GTL did not unlisten us. Foreign MLA must not re-enter REMS. */
    CHECK(ctx.line.addr.lads && ctx.rl.state == GPIB_RL_LOCS);
    EXPECT_EDGE(RL, GPIB_RL_LOCS, GPIB_WHY_COMMAND + GPIB_CMD_GTL);
    if (GPIB_CFG_DF_EVENTS >= 2) expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_REMS);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_LOCS);
    empty_df(&ctx);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x25 }, 1);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_REMS);
    REQUIRE(gpib_device_local(&ctx) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_LOCS);
    CHECK(!ctx.rtl_pulse);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x3f, 0x11, 0x25, 0x3f, 0x01 }, 5);
    if (GPIB_CFG_DF_EVENTS >= 2) expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_LWLS);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_RWLS);
    REQUIRE(gpib_device_local(&ctx) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(!ctx.rtl_pulse && ctx.rl.state == GPIB_RL_RWLS);
    empty_df(&ctx);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x25, 0x01, 0x26 }, 3);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_LWLS);
    CHECK(ctx.rl.state == GPIB_RL_LWLS);
    empty_df(&ctx);
    vbus_release(&p.c.bus, 1, VBL_REN);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_LOCS);
    empty_df(&ctx);
    end_df(&ctx);
}

static void dv_remote_le(bool locked) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t p;
    start_dev(&ctx, &p);
    REQUIRE(gpib_set_address(&ctx, (gpib_address_t){ 5, 3, true }) == GPIB_OK);
    vbus_assert(&p.c.bus, 1, VBL_REN);
    gpib_rl_state_t local = locked ? GPIB_RL_LWLS : GPIB_RL_LOCS;
    gpib_rl_state_t remote = locked ? GPIB_RL_RWLS : GPIB_RL_REMS;
    if (locked) {
        dv_commands(&ctx, &p, (uint8_t[]){ 0x11 }, 1);
        expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, local);
    }
    dv_commands(&ctx, &p, (uint8_t[]){ 0x63, 0x25 }, 2);
    CHECK(ctx.rl.state == local && !ctx.line.addr.lads);
    empty_df(&ctx);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x64, 0x08, 0x04, 0x63 }, 4);
    CHECK(ctx.rl.state == local && !ctx.line.addr.lads);
    empty_df(&ctx);
    /* DIO8 set on both address bytes. DCL, SDC and GET preserve RL. */
    dv_commands(&ctx, &p, (uint8_t[]){ 0xa5, 0xe3, 0x94, 0x84, 0x88 }, 5);
    CHECK(ctx.rl.state == remote && ctx.line.addr.lads);
    if (GPIB_CFG_DF_EVENTS >= 4) expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, remote);
    if (GPIB_CFG_DF_EVENTS >= 3) expect_df(&ctx, GPIB_DF_CLEAR, 0x14, 0);
    if (GPIB_CFG_DF_EVENTS >= 2) expect_df(&ctx, GPIB_DF_CLEAR, 0x04, 0);
    expect_df(&ctx, GPIB_DF_TRIGGER, 0, 0);
    empty_df(&ctx);
    /* Even with LADS still true, an unrelated SAD cannot select RL. */
    dv_commands(&ctx, &p, (uint8_t[]){ 0x01, 0x26, 0x63, 0x25, 0x64 }, 5);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, local);
    CHECK(ctx.rl.state == local && ctx.line.addr.lads);
    empty_df(&ctx);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x63 }, 1);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, remote);
    vbus_assert(&p.c.bus, 1, VBL_IFC);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(!ctx.line.addr.lads && ctx.rl.state == remote);
    vbus_release(&p.c.bus, 1, VBL_IFC);
    vbus_release(&p.c.bus, 1, VBL_REN);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_LOCS);
    empty_df(&ctx);
    end_df(&ctx);
}

static gpib_4882_trigger_result_t count_trigger(void *arg) {
    ++*(unsigned *)arg;
    return GPIB_4882_TRIGGER_DONE;
}

static void dv_common_trigger(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t p;
    start_dev(&ctx, &p);
    unsigned starts = 0;
    gpib_4882_ops_t ops = { .user = &starts, .trigger = count_trigger };
    gpib_4882_t m;
    gpib_4882_init_ex(&m, "AC,M,0,V", &ops);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x08, 0x25, 0x08, 0x3f, 0x08 }, 5);
    gpib_df_event_t ev;
    REQUIRE(gpib_poll_df_event(&ctx, &ev) == GPIB_OK && ev.kind == GPIB_DF_TRIGGER);
    REQUIRE(gpib_4882_get(&m));
    CHECK(starts == 1);
    empty_df(&ctx);
    REQUIRE(gpib_4882_feed(&m, "*TRG\n", 5));
    CHECK(starts == 2 && m.esr == 128);
    ops.pp_capable = true;
    CHECK(gpib_4882_publish(&ctx, &m) == GPIB_UNSUPPORTED);
    end_df(&ctx);
}

static void dv_commands_df(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t p;
    start_dev(&ctx, &p);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x04, 0x08, 0x14, 0x14 }, 4);
    if (GPIB_CFG_DF_EVENTS >= 2) expect_df(&ctx, GPIB_DF_CLEAR, 0x14, 0);
    expect_df(&ctx, GPIB_DF_CLEAR, 0x14, 0);
    empty_df(&ctx);
    /* Keep both trigger deliveries observable even with a one-slot DF queue. */
#if GPIB_CFG_DF_EVENTS < 5
    dv_commands(&ctx, &p, (uint8_t[]){ 0x25, 0x04 }, 2);
    expect_df(&ctx, GPIB_DF_CLEAR, 0x04, 0);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x04 }, 1);
#else
    dv_commands(&ctx, &p, (uint8_t[]){ 0x25, 0x04, 0x04, 0x08, 0x08, 0x14 }, 6);
    expect_df(&ctx, GPIB_DF_CLEAR, 0x04, 0);
#endif
    expect_df(&ctx, GPIB_DF_CLEAR, 0x04, 0);
    /* Example DF consumer: events remain visible, but an in-progress
     * measurement neither stops nor starts a second time (2.11.5). */
    unsigned starts = 0;
    bool busy = false;
    for (unsigned i = 0; i < 2; ++i) {
#if GPIB_CFG_DF_EVENTS < 5
        dv_commands(&ctx, &p, (uint8_t[]){ 0x08 }, 1);
#endif
        gpib_df_event_t ev;
        REQUIRE(gpib_poll_df_event(&ctx, &ev) == GPIB_OK);
        CHECK(ev.kind == GPIB_DF_TRIGGER);
        if (ev.kind == GPIB_DF_TRIGGER && !busy) {
            ++starts;
            busy = true;
        }
    }
#if GPIB_CFG_DF_EVENTS < 5
    dv_commands(&ctx, &p, (uint8_t[]){ 0x14 }, 1);
#endif
    CHECK(starts == 1 && busy && ctx.dt.state == GPIB_DT_DTIS);
    expect_df(&ctx, GPIB_DF_CLEAR, 0x14, 0);
    CHECK(ctx.line.addr.lads);
    empty_df(&ctx);
    busy = false; /* application finished */
    dv_commands(&ctx, &p, (uint8_t[]){ 0x08, 0x3f, 0x08, 0x04 }, 4);
    gpib_df_event_t next;
    REQUIRE(gpib_poll_df_event(&ctx, &next) == GPIB_OK);
    if (next.kind == GPIB_DF_TRIGGER && !busy) ++starts;
    CHECK(starts == 2);
    empty_df(&ctx);
    end_df(&ctx);
}

/* Delay T3 by keeping the clock fixed. The ACDS level and the single
 * event on entry are distinct. DAV stays asserted throughout. */
static void dv_hold_acds(bool clear) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t p;
    start_dev(&ctx, &p);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x25 }, 1);
    mock_ctrl_cmds(&p, (uint8_t[]){ clear ? 0x04 : 0x08 }, 1);
    unsigned guard = 0;
    while (ctx.line.ah.state != GPIB_AH_ACDS && guard++ < 100)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(guard < 100);
    expect_df(&ctx, clear ? GPIB_DF_CLEAR : GPIB_DF_TRIGGER, 0x04, 0);
    for (unsigned i = 0; i < 3; ++i) {
        --p.c.now_us; /* mock advances one tick per read */
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
        CHECK(ctx.line.ah.state == GPIB_AH_ACDS);
        CHECK(clear ? ctx.dc.state == GPIB_DC_DCAS : ctx.dt.state == GPIB_DT_DTAS);
        empty_df(&ctx);
    }
    while (!p.c.done && guard++ < 200)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(guard < 200);
    CHECK(ctx.dc.state == GPIB_DC_DCIS && ctx.dt.state == GPIB_DT_DTIS);
    empty_df(&ctx);
    end_df(&ctx);
}

static void dv_srq_edge(bool pending) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t p;
    start_dev(&ctx, &p);
    REQUIRE(gpib_device_set_stb(&ctx, 0x4a) == GPIB_OK);
    REQUIRE(gpib_device_service_request(&ctx, pending) == GPIB_OK);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x18 }, 1);
    CHECK(vbus_level(&p.c.bus, VBL_SRQ) == pending);
    mock_ctrl_read(&p, 5, 1);
    unsigned guard = 0;
    while (ctx.line.tk.state != GPIB_T_SPAS && guard++ < 100)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(guard < 100);
    CHECK(ctx.sr.state == (pending ? GPIB_SR_APRS : GPIB_SR_NPRS));
    CHECK(!vbus_level(&p.c.bus, VBL_SRQ));
    /* Changing rsv during SPAS cannot change the current RQS. */
    REQUIRE(gpib_device_service_request(&ctx, !pending) == GPIB_OK);
    while (!p.c.done && guard++ < 200) {
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
        CHECK(!vbus_level(&p.c.bus, VBL_SRQ));
    }
    REQUIRE(guard < 200 && p.c.rx_len == 1);
    CHECK(p.c.rx[0] == (pending ? 0x4a : 0x0a));
    dv_commands(&ctx, &p, (uint8_t[]){ 0x19, 0x5f }, 2);
    CHECK(vbus_level(&p.c.bus, VBL_SRQ) == !pending);
    REQUIRE(gpib_device_service_request(&ctx, true) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    vbus_assert(&p.c.bus, 1, VBL_IFC);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.sr.state == GPIB_SR_SRQS && vbus_level(&p.c.bus, VBL_SRQ));
    vbus_release(&p.c.bus, 1, VBL_IFC);
    REQUIRE(gpib_device_service_request(&ctx, false) == GPIB_OK);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.sr.state == GPIB_SR_NPRS && !vbus_level(&p.c.bus, VBL_SRQ));
    end_df(&ctx);
}

/* Drain every raw command while deliberately letting only DF overflow. */
static void dv_df_counter(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t p;
    gpib_fault_snapshot_t snap;
    start_dev(&ctx, &p);
    dv_commands(&ctx, &p, (uint8_t[]){0x25}, 1);
    uint8_t raw;
    REQUIRE(gpib_poll_device_event(&ctx, &raw) == GPIB_NO_RESULT);
#if GPIB_CFG_DIAG_LEVEL > 0
    REQUIRE(gpib_diag_exclude(&ctx, ~(uint32_t)GPIB_DIAG_RESOURCES) == GPIB_OK);
    uint64_t before = ctx.trace_dropped + ctx.trace_count;
#endif
    static const uint8_t commands[] = {0x14, 0x04, 0x08};
    for (size_t i = 0; i < GPIB_CFG_DF_EVENTS + 9u; ++i) {
        uint8_t cmd = commands[i % 3u];
        dv_commands(&ctx, &p, &cmd, 1);
        CHECK(gpib_poll_device_event(&ctx, &raw) == GPIB_OK && raw == cmd);
        if (i + 1 == GPIB_CFG_DF_EVENTS) CHECK(!ctx.fault_latched);
    }
    REQUIRE(gpib_get_fault_snapshot(&ctx, &snap) == GPIB_OK);
    CHECK(snap.fault_latched && snap.fault_code == GPIB_FAULT_DF_EVENT_LOST);
    CHECK(snap.device_events_dropped == 0 && snap.df_events_dropped == 9);
#if GPIB_CFG_DIAG_LEVEL > 0
    gpib_diag_report_t first;
    REQUIRE(gpib_diag_snapshot(&ctx, &first) == GPIB_OK);
    CHECK(first.fault == GPIB_FAULT_DF_EVENT_LOST && first.reason == GPIB_TERM_FAULT);
    CHECK(ctx.trace_dropped + ctx.trace_count == before + 4u);
    size_t last = (ctx.trace_head + GPIB_CFG_TRACE_EVENTS - 1u) % GPIB_CFG_TRACE_EVENTS;
    CHECK(ctx.trace.tag[last].kind == GPIB_TRC_EVENT_DROP && ctx.trace.tag[last].a == 1);
    CHECK(ctx.trace.c[last] == 8);
#endif
    for (size_t i = 0; i < GPIB_CFG_DF_EVENTS; ++i) {
        uint8_t cmd = commands[(i + 9u) % 3u];
        expect_df(&ctx, cmd == 0x08 ? GPIB_DF_TRIGGER : GPIB_DF_CLEAR, cmd, 0);
    }
    empty_df(&ctx);
    end_df(&ctx);
}

/* Gate a local request on the exact sample that accepts LLO. Use
 * single bus steps to avoid coupling the test to PROCESS_BUDGET. */
static void dv_local_race(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t p;
    start_dev(&ctx, &p);
    vbus_assert(&p.c.bus, 1, VBL_REN);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x25, 0x3f }, 2);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_REMS);
    /* Enter the sequencer's device wait path, as after a finished block. */
    ctx.line.seq = GPIB_LSEQ_DEV_WAIT;
    vbus_attach_as(&p.c.bus, 2);
    vbus_assert(&p.c.bus, 2, VBL_ATN);
    for (unsigned i = 0; i < 10 && ctx.line.ah.state != GPIB_AH_ACRS; ++i)
        gpib_lineexec_step(&ctx);
    REQUIRE(ctx.line.ah.state == GPIB_AH_ACRS);
    vbus_drive_dio(&p.c.bus, 2, 0x11);
    vbus_assert(&p.c.bus, 2, VBL_DAV);
    REQUIRE(gpib_device_local(&ctx) == GPIB_OK);
    gpib_lineexec_step(&ctx);
    REQUIRE(ctx.line.ah.state == GPIB_AH_ACDS);
    CHECK(!ctx.rtl_pulse && ctx.rl.state == GPIB_RL_RWLS);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_RWLS);
    empty_df(&ctx);
    gpib_lineexec_step(&ctx);
    vbus_release(&p.c.bus, 2, VBL_DAV);
    vbus_release_dio(&p.c.bus, 2);
    gpib_lineexec_step(&ctx);
    vbus_release(&p.c.bus, 2, VBL_ATN);
    vbus_release(&p.c.bus, 1, VBL_REN);
    gpib_lineexec_step(&ctx);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_LOCS);
    end_df(&ctx);
}

/* Enter the command observer used after the bus is taken over. */
static void dv_observer(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t p;
    start_dev(&ctx, &p);
    vbus_assert(&p.c.bus, 1, VBL_REN);
    ctx.line.seq = GPIB_LSEQ_LISTEN_CMDS;
    vbus_attach_as(&p.c.bus, 2);
    vbus_assert(&p.c.bus, 2, VBL_ATN);
    dv_commands(&ctx, &p, (uint8_t[]){ 0x25, 0x08, 0x04, 0x3f, 0x08, 0x14 }, 6);
    vbus_release(&p.c.bus, 2, VBL_ATN);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(ctx.line.seq == GPIB_LSEQ_IDLE);
    if (GPIB_CFG_DF_EVENTS >= 4) expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_REMS);
    if (GPIB_CFG_DF_EVENTS >= 3) expect_df(&ctx, GPIB_DF_TRIGGER, 0, 0);
    if (GPIB_CFG_DF_EVENTS >= 2) expect_df(&ctx, GPIB_DF_CLEAR, 0x04, 0);
    expect_df(&ctx, GPIB_DF_CLEAR, 0x14, 0);
    empty_df(&ctx);
    end_df(&ctx);
}

static void dv_ren_during_data(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t p;
    gpib_handle_t t = { 0 }, b = { 0 };
    gpib_result_t res;
    static const uint8_t bytes[] = {
        0x14, 0x04, 0x08, 0x01, 0x11, 0x14, 0x04, 0x08,
        0x14, 0x04, 0x08, 0x01, 0x11, 0x14, 0x04, 0x08
    };
    start_dev(&ctx, &p);
    vbus_assert(&p.c.bus, 1, VBL_REN);
    REQUIRE(gpib_device_sink(&ctx, s_sink, sizeof(s_sink), &t, &b) == GPIB_OK);
    mock_ctrl_write(&p, 5, bytes, sizeof(bytes));
    unsigned guard = 0;
    while (p.c.tx_pos < 1 && guard++ < 500)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(guard < 500 && !p.c.done);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_REMS);
    vbus_release(&p.c.bus, 1, VBL_REN);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(!p.c.done);
    expect_df(&ctx, GPIB_DF_REMOTE_STATE, 0, GPIB_RL_LOCS);
    while ((!p.c.done || gpib_result_peek(&ctx, t, &res) != GPIB_OK) &&
           guard++ < 1000)
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
    REQUIRE(guard < 1000 && res.reason == GPIB_TERM_COMPLETED);
    CHECK(res.bytes_confirmed == sizeof(bytes));
    CHECK(!memcmp(s_sink, bytes, sizeof(bytes)));
    empty_df(&ctx); /* payload bytes resembling GET, SDC etc. are data */
    CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
    CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    end_df(&ctx);
}

/* Participant 2 supplies IDY independently of the scripted commands.
 * Observe one exchange at a time, including the first after a handoff. */
static void dv_pp(bool observer, bool tx) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_ctrl_port_t p;
    mock_ctrl_init(&p, 0);
    gpib_init_params_t ip = { .own_address = { 5, 3, true },
        .pp_capable = true, .port = &p.base };
    REQUIRE(gpib_init(&ctx, &ip) == GPIB_OK);
    REQUIRE(gpib_start(&ctx) == GPIB_OK);
    vbus_t *bus = &p.c.bus;
    vbus_attach_as(bus, 2);
    if (observer) {
        ctx.line.seq = GPIB_LSEQ_LISTEN_CMDS;
        vbus_assert(bus, 2, VBL_ATN);
    }
    dv_commands(&ctx, &p, (uint8_t[]){ 0x25, 0x64, 5, 0x63 }, 4);
    CHECK(ctx.pp.cfg == GPIB_PP_PUCS && ctx.pp.state == GPIB_PP_PPIS);
    CHECK(!ctx.line.addr.lads);
    /* MLA+MSA, PPC, PPE(S=0,PPR8), DCL. DIO8 has no command meaning. */
    dv_commands(&ctx, &p, (uint8_t[]){ 0xa5, 0xe3, 0x85, 0xe7, 0x14 }, 5);
    if (tx) dv_commands(&ctx, &p, (uint8_t[]){ 0x45, 0x63 }, 2);
    CHECK(ctx.pp.state == GPIB_PP_PPSS && ctx.pp.cfg == GPIB_PP_PUCS);
    CHECK(ctx.pp.dio_line == 7 && !ctx.pp.sense);
    vbus_assert(bus, 2, VBL_ATN);
    if (!observer) ctx.line.seq = GPIB_LSEQ_DEV_WAIT;
    gpib_lineexec_step(&ctx);
    CHECK(!ctx.line.pp_drove_dio);
    vbus_assert(bus, 2, VBL_EOI);
    gpib_lineexec_step(&ctx);
    CHECK(ctx.pp.state == GPIB_PP_PPAS && ctx.line.pp_drove_dio);
    EXPECT_EDGE(PP, GPIB_PP_PPAS, GPIB_WHY_IDY);
    CHECK(bus->pp_active[0] && bus->pp_value[0] == 0x80 && !bus->dio_active[0]);
    /* PP1 sense is zero. Enabling ESB as the ist source must release DIO8. */
    gpib_4882_t module;
    const gpib_4882_ops_t ops = { .pp_capable = true };
    gpib_4882_init_ex(&module, "AC,M,0,V", &ops);
    const char enable[] = "*CLS;*ESE 1;*OPC;*PRE 32;*IST?\n";
    REQUIRE(gpib_4882_feed(&module, enable, sizeof(enable)-1));
    CHECK(module.resp_len == 1 && module.resp[0] == '1');
    gpib_4882_response_consumed(&module);
    REQUIRE(gpib_4882_publish(&ctx, &module) == GPIB_OK);
    CHECK(ctx.pp_ist && ctx.device_stb == 32 && !ctx.device_rsv);
    gpib_lineexec_step(&ctx);
    CHECK(ctx.pp.state == GPIB_PP_PPAS && !ctx.line.pp_drove_dio);
    CHECK(!bus->pp_active[0] && !bus->dio_active[0]);
    REQUIRE(gpib_4882_feed(&module, "*CLS\n", 5));
    REQUIRE(gpib_4882_publish(&ctx, &module) == GPIB_OK);
    CHECK(!ctx.pp_ist && module.pre == 32);
    gpib_lineexec_step(&ctx);
    CHECK(bus->pp_active[0]);
    if (observer) {
        vbus_release(bus, 2, VBL_EOI);
        gpib_lineexec_step(&ctx);
        CHECK(ctx.pp.state == GPIB_PP_PPSS && !bus->pp_active[0]);
        vbus_release(bus, 2, VBL_ATN);
        gpib_lineexec_step(&ctx);
        CHECK(ctx.line.seq == GPIB_LSEQ_IDLE);
    } else {
        /* Release PPR before handing DIO to the pending exchange. */
        gpib_handle_t t = { 0 }, b = { 0 };
        if (tx)
            REQUIRE(gpib_device_supply(&ctx, s_pat, sizeof(s_pat), &t, &b) == GPIB_OK);
        else
            REQUIRE(gpib_device_sink(&ctx, s_sink, sizeof(s_sink), &t, &b) == GPIB_OK);
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
        REQUIRE(ctx.line.seq == GPIB_LSEQ_DEV_WAIT);
        vbus_release(bus, 2, VBL_ATN);
        gpib_lineexec_step(&ctx);
        CHECK(ctx.line.seq == (tx ? GPIB_LSEQ_DATA_TX : GPIB_LSEQ_DATA_RX));
        CHECK(ctx.pp.state == GPIB_PP_PPSS && !ctx.line.pp_drove_dio);
        CHECK(!bus->pp_active[0] && !bus->dio_active[0]);
        /* The next IDY interrupts this exchange. Answer on its first sample. */
        vbus_assert(bus, 2, VBL_ATN);
        gpib_lineexec_step(&ctx);
        CHECK(ctx.pp.state == GPIB_PP_PPAS && bus->pp_active[0]);
        vbus_release(bus, 2, VBL_EOI);
        vbus_release(bus, 2, VBL_ATN);
        REQUIRE(gpib_process(&ctx) == GPIB_OK);
        gpib_result_t r;
        REQUIRE(gpib_result_peek(&ctx, t, &r) == GPIB_OK);
        CHECK(r.reason == GPIB_TERM_PHASE_INTERRUPTED && r.bytes_confirmed == 0);
        CHECK(gpib_result_ack(&ctx, b) == GPIB_OK);
        CHECK(gpib_result_ack(&ctx, t) == GPIB_OK);
    }
    CHECK(!ctx.line.pp_drove_dio && !bus->pp_active[0] && !bus->dio_active[0]);
    CHECK(bus->conflicts == 0);
    vbus_assert(bus, 2, VBL_IFC);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    vbus_release(bus, 2, VBL_IFC);
    CHECK(!ctx.line.addr.lads && ctx.pp.state == GPIB_PP_PPSS);
    vbus_assert(bus, 2, VBL_ATN);
    vbus_assert(bus, 2, VBL_EOI);
    REQUIRE(gpib_process(&ctx) == GPIB_OK);
    CHECK(bus->pp_active[0] && bus->pp_value[0] == 0x80);
    end_df(&ctx);
    CHECK(vbus_participant_clean(bus, 0));
}

void suite_devmode(void) {
    dv_pp(false, false);
    dv_pp(false, true);
    dv_pp(true, false);
    dv_local_race();
    dv_observer();
    dv_ren_during_data();
    dv_remote();
    dv_remote_le(false);
    dv_remote_le(true);
    dv_common_trigger();
    dv_commands_df();
    dv_hold_acds(false);
    dv_hold_acds(true);
    dv_srq_edge(false);
    dv_srq_edge(true);
    dv_df_counter();
    dv_addressing();
    dv_extended_data(false);
    dv_extended_data(true);
    dv_extended_poll(false);
    dv_extended_poll(true);
    dv_01_supply();
    dv_02_sink();
    dv_03_service_channel();
    dv_04_module_e();
    dv_05_df_overflow_fault();
    dv_d01_spas_abort();
    dv_06_response_lifetime();
    dv_07_multiblock_dev_rx_is_rx();
}

#else /* controller build: negative surface only */

void suite_devneg(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    gpib_init_params_t ip;
    gpib_handle_t t = { 0, 0, 0, 0, 0 };
    gpib_handle_t b = { 0, 0, 0, 0, 0 };
    uint8_t buf[4] = { 0 };
    memset(&ip, 0, sizeof(ip));
    ip.system_controller = true;
    ip.own_address.primary = 5;
    CHECK(gpib_init(&ctx, &ip) == GPIB_OK);
    CHECK(gpib_start(&ctx) == GPIB_OK);
    /* REQ-017: the controller initiates; addressed-device exchanges are
     * refused in the controller build. */
    CHECK(gpib_device_supply(&ctx, buf, sizeof(buf), &t, &b) ==
          GPIB_UNSUPPORTED);
    CHECK(gpib_device_sink(&ctx, buf, sizeof(buf), &t, &b) ==
          GPIB_UNSUPPORTED);
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);
}

#endif /* DEVLINE_DEVICE_BUILD */
