/* Host fixture for examples/test_gpib_log.py. Deliberately inject boundary
 * field values into the formatter without executing protocol actions. */
#include <stdio.h>
#include "../src/gpib_internal.h"
#include "mock_port.h"

static bool emit(void *user, const char *line, size_t n) {
    (void)user;
    return n >= 2 && n <= GPIB_DIAG_LINE_MAX && line[n-2] == '\r' && line[n-1] == '\n'
        && fwrite(line, 1, n, stdout) == n;
}

int main(void) {
    GPIB_CONTEXT_STORAGE_DEFINE(ctx);
    mock_port_t port;
    mock_init(&port);
    gpib_init_params_t p = {.port=&port.base, .system_controller=true, .own_address.primary=5};
    if (gpib_init(&ctx, &p) != GPIB_OK || gpib_start(&ctx) != GPIB_OK) return 1;
    gpib_diag_stream_t s = {.started=true, .epoch=ctx.epoch,
        .next=ctx.trace_dropped + ctx.trace_count};
    for (unsigned pass = 0; pass < 2; ++pass) {
        for (unsigned k = GPIB_TRC_INIT; k <= GPIB_TRC_API_LATE; ++k) {
            gpib_trace_write_at(&ctx, k, pass ? UINT16_MAX : 0, pass ? UINT16_MAX : 0,
                pass ? UINT32_MAX : 0, pass ? UINT64_MAX : 0);
            if (gpib_diag_poll(&ctx, &s, 0, 0, emit, NULL) != GPIB_OK) return 2;
        }
    }
    ctx.monitor.first = (gpib_diag_report_t){
        .time_us=UINT64_MAX, .snapshot_id=UINT32_MAX, .reason=GPIB_TERM_PHASE_INTERRUPTED,
        .fault=UINT8_MAX, .has_txn=true, .slot=UINT16_MAX, .generation=UINT32_MAX,
        .has_action=true, .action=UINT16_MAX, .wait=GPIB_WAIT_NO_ACCEPTOR_CHECK,
        .phase=GPIB_LSEQ_FINDLSTN_PROBE, .quiet_us=UINT64_MAX, .committed=SIZE_MAX,
        .uncertain=true, .sampled=true, .lines=UINT8_MAX, .drive=UINT8_MAX, .sample_failed=true
    };
    if (gpib_diag_poll(&ctx, &s, UINT64_MAX, 1, emit, NULL) != GPIB_OK) return 3;
    if (gpib_diag_poll(&ctx, &s, UINT64_MAX, 1, emit, NULL) != GPIB_OK) return 4;
    return 0;
}
