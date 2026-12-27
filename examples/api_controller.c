/* Host demo. stdout = G1 telemetry, stderr = simulated client.
 * Replace the oracle fixture with a board port in firmware. */
#include <stdio.h>
#include <string.h>
#include "gpib/gpib_api.h"
#include "gpib/gpib_storage.h"
#include "oracle_peer.h"

#if GPIB_API_ENABLED && GPIB_CFG_API_DATA_BYTES >= 32 && GPIB_CFG_DIAG_LEVEL >= 2
GPIB_CONTEXT_STORAGE_DEFINE(ctx);
static gpib_api_t api;
static gpib_diag_stream_t stream;
static oracle_peer_t instrument;
static vbus_t bus;
static gpib_session_t session;

#define OK(expr) do { if ((expr) != GPIB_OK) { \
    fprintf(stderr, "Error at line %d: %s\n", __LINE__, #expr); return 1; \
} } while (0)

static bool send_line(void *user, const char *line, size_t n) {
    (void)user;
    return fwrite(line, 1, n, stdout) == n;
}

static int drain_log(void) {
    gpib_status_t status;
    do {
        status = gpib_diag_poll(&ctx, &stream, instrument.now_us, 0, send_line, NULL);
    } while (status == GPIB_OK);
    return status == GPIB_NO_RESULT ? 0 : 1;
}

static int query(bool timeout) {
    const uint8_t reply[] = "ACME,DMM,001,1.0\n";
    gpib_request_id_t id;
    oracle_stall_talker(&instrument, timeout);
    oracle_arm_reply(&instrument, reply, sizeof(reply)-1, true);
    OK(gpib_api_query(&api, session, "*IDN?\n", 6, &id));
    for (unsigned tick = 0; tick < 5000; ++tick) {
        gpib_api_result_t result;
        OK(gpib_api_process(&api));
        if (drain_log()) return 1;
        gpib_status_t st = gpib_api_poll(&api, session, id, &result);
        if (st == GPIB_NO_RESULT) continue;
        OK(st);
        if (timeout) {
            if (result.terminal.reason != GPIB_TERM_TIMEOUT) return 1;
            fprintf(stderr, "Expected timeout, TX confirmed = %zu\n", result.written);
        } else {
            if (result.terminal.reason != GPIB_TERM_COMPLETED ||
                result.length != sizeof(reply)-1 || !result.data ||
                memcmp(result.data, reply, result.length)) return 1;
            fwrite(result.data, 1, result.length, stderr);
        }
        /* An asynchronous transport must copy the bytes or defer release. */
        OK(gpib_api_release(&api, session, id));
        return drain_log();
    }
    return 1;
}

int main(void) {
    vbus_init(&bus);
    vbus_attach_as(&bus, 0);
    oracle_init(&instrument, &bus, 0, 6);
    gpib_init_params_t params = { .system_controller = true,
        .own_address = { .primary = 5 }, .port = &instrument.base };
    OK(gpib_init(&ctx, &params));
    OK(gpib_diag_exclude(&ctx, ~(uint32_t)GPIB_DIAG_API));
    OK(gpib_start(&ctx));
    OK(gpib_api_init(&api, &ctx));
    gpib_client_t client;
    OK(gpib_api_connect(&api, &client));
    gpib_address_t address = { .primary = 6 };
    OK(gpib_api_open(&api, client, address, &session));
    OK(gpib_api_set_attribute(&api, session, GPIB_ATTR_TIMEOUT_MS, 2));
    if (query(false) || query(true)) return 1;
    OK(gpib_api_close(&api, session));
    OK(gpib_api_disconnect(&api, client));
    OK(gpib_api_deinit(&api));
    OK(gpib_request_shutdown(&ctx));
    OK(gpib_process(&ctx));
    if (drain_log()) return 1;
    OK(gpib_deinit(&ctx));
    return 0;
}
#else
int main(void) {
    fputs("Demo requires API, DATA_BYTES >= 32, DIAG_LEVEL >= 2\n", stderr);
    return 2;
}
#endif
