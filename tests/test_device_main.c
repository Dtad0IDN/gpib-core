#include <string.h>

/* Device-role build tests: the API smoke surface plus the full device-line
 * E2E suite (suite_devmode) against a simulated external controller.
 * Compiled with GPIB_CFG_ROLE=DEVICE and DEVLINE_DEVICE_BUILD. */

#include "gpib/gpib.h"
#include "gpib/gpib_protocols.h"
#include "gpib/gpib_port.h"
#include "gpib/gpib_storage.h"
#include "test_util.h"

unsigned g_checks;
unsigned g_failures;

void suite_devmode(void);
void suite_async(void);
void suite_status(void);
void suite_sync(void);
void suite_buffers(void);
void suite_msgdiag(void);
void suite_remote(void);
void suite_autoaddr(void);
void suite_device_profile(void);
void suite_reset(void);
void suite_endurance(void);

static uint8_t s_tx[8];

int main(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    gpib_init_params_t p;
    gpib_request_t r;
    gpib_handle_t t = { 0, 0, 0, 0, 0 };
    gpib_handle_t b = { 0, 0, 0, 0, 0 };
    gpib_status_info_t info;
    gpib_trace_info_t tinfo;

    memset(&p, 0, sizeof(p));
    p.system_controller = true;
    CHECK(gpib_init(&ctx, &p) == GPIB_UNSUPPORTED);
    p.system_controller = false; /* a Device is never the system controller */
    p.own_address.primary = 5;
    CHECK(gpib_init(&ctx, &p) == GPIB_OK);
    CHECK(gpib_start(&ctx) == GPIB_OK);
    CHECK(gpib_query_status(&ctx, &info) == GPIB_OK);
    CHECK(info.lifecycle == GPIB_LC_RUNNING);

    memset(&r, 0, sizeof(r));
    r.kind = GPIB_REQ_WRITE;
    r.address.primary = 6;
    r.tx_data = s_tx;
    r.tx_len = sizeof(s_tx);
    CHECK(gpib_submit(&ctx, &r, &t, &b) == GPIB_UNSUPPORTED);
    r.kind = GPIB_REQ_WRITE_MANY;
    CHECK(gpib_submit(&ctx, &r, &t, &b) == GPIB_UNSUPPORTED);

    for (unsigned k = GPIB_REQ_SEND_SETUP; k <= GPIB_REQ_TRIGGER; ++k) {
        r.kind = (gpib_request_kind_t)k;
        CHECK(gpib_submit(&ctx, &r, &t, &b) == GPIB_UNSUPPORTED);
    }

    CHECK(gpib_take_control_sync(&ctx, &t, &b) == GPIB_UNSUPPORTED);
    r.kind = GPIB_REQ_FINDLSTN_EXT;
    CHECK(gpib_submit(&ctx, &r, &t, &b) == GPIB_UNSUPPORTED);
    gpib_4882_t module;
    gpib_4882_init(&module, "AC,M,0,V");
    CHECK(gpib_request_rqc(&ctx, &module) == GPIB_UNSUPPORTED);
    CHECK(!(module.esr & 2u));
    /* Common commands and response terminator on the device build. */
    module.controller_capable = true;
    CHECK(gpib_4882_feed(&module, "*PCB 2\n", 7) && !module.pcb_valid);
    CHECK(module.esr == 0xA0);
    CHECK(gpib_4882_feed(&module, "*CLS;*OPC?\n", 11));
    size_t wire_len;
    const char *wire = gpib_4882_wire(&module, &wire_len);
    CHECK(wire && wire_len == 2 && wire[0] == '1' && wire[1] == '\n');
    CHECK(gpib_4882_confirm(&module, 2) && module.stb == 0 && !module.esr);
    gpib_protocol_t job;
    gpib_protocol_plan_t plan = { .kind = GPIB_PASSCTL };
    CHECK(gpib_protocol_start(&ctx, &job, &plan) == GPIB_UNSUPPORTED);

    /* Own-address configuration: secondary 1 is now valid (TE/LE).
     * Only values 0..30 are valid secondary addresses. */
    {
        gpib_address_t good = { 9, 0, false };
        gpib_address_t sec_ok = { 9, 1, true };
        gpib_address_t bad = { 9, 32, true };
        CHECK(gpib_set_address(&ctx, good) == GPIB_OK);
        CHECK(gpib_set_address(&ctx, sec_ok) == GPIB_OK);
        CHECK(gpib_set_address(&ctx, bad) == GPIB_UNSUPPORTED_ADDRESSING);
    }
    CHECK(gpib_recover(&ctx) == GPIB_OK); /* idle RUNNING: allowed */
    CHECK(gpib_trace_query(&ctx, &tinfo) == GPIB_OK);
#if GPIB_CFG_DIAG_LEVEL >= 2
    CHECK(tinfo.count > 0);
#elif GPIB_CFG_DIAG_LEVEL == 0
    CHECK(tinfo.count == 0);
#endif
    {
        uint8_t cmd = 0;
        CHECK(gpib_poll_device_event(&ctx, &cmd) == GPIB_NO_RESULT);
    }
    CHECK(gpib_request_shutdown(&ctx) == GPIB_OK);
    CHECK(gpib_process(&ctx) == GPIB_OK);
    CHECK(gpib_deinit(&ctx) == GPIB_OK);

    /* Full device-line E2E: supply/sink/service channel. */
    suite_async();
    suite_status();
    suite_sync();
    suite_buffers();
    suite_msgdiag();
    suite_remote();
    suite_autoaddr();
    suite_device_profile();
    suite_reset();
    suite_endurance();
    suite_devmode();

    printf("gpib-core DEVICE: checks=%u failures=%u\n", g_checks,
        g_failures);
    return (g_failures == 0u) ? 0 : 1;
}
