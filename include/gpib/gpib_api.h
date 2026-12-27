#ifndef GPIB_API_H
#define GPIB_API_H

#include "gpib.h"
#include "gpib_diag.h"

#if GPIB_API_ENABLED
#ifdef __cplusplus
extern "C" {
#endif

/* Single owner only. Zero-initialize the storage before first use.
 * IDs are local tokens. Never accept a raw ID from an untrusted transport.
 * Store the session with the connection that opened it. */
typedef uint64_t gpib_client_t;
typedef uint64_t gpib_session_t;
typedef uint64_t gpib_request_id_t;

typedef enum {
    GPIB_API_WRITE, GPIB_API_READ, GPIB_API_QUERY, GPIB_API_STB,
    GPIB_API_CLEAR, GPIB_API_TRIGGER, GPIB_API_REMOTE, GPIB_API_LOCAL,
    GPIB_API_FIND
} gpib_api_op_t;
typedef enum {
    GPIB_ATTR_TIMEOUT_MS, GPIB_ATTR_SEND_TERM, GPIB_ATTR_STOP_COND,
    GPIB_ATTR_STOP_DAB, GPIB_ATTR_READ_LIMIT
} gpib_api_attr_t;
typedef enum {
    GPIB_API_FREE, GPIB_API_QUEUED, GPIB_API_ACTIVE, GPIB_API_READY
} gpib_api_state_t;
typedef enum { GPIB_API_RESULT, GPIB_API_SRQ } gpib_api_event_kind_t;

typedef struct {
    uint64_t timestamp_us;
    gpib_session_t session;
    gpib_request_id_t request;
    gpib_api_event_kind_t kind;
} gpib_api_event_t;

typedef struct {
    gpib_result_t terminal; /* final phase, or reason for pre-dispatch failure */
    gpib_api_op_t operation;
    const uint8_t *data; /* confirmed RX prefix valid until release/disconnect */
    size_t length, written;
    uint32_t found; /* FIND: bit n = listener at PAD n, valid on completion */
    gpib_status_t decode_status; /* NO_RESULT if no complete tagged reply */
    int16_t decoded; /* valid only when decode_status == GPIB_OK */
    uint32_t visa_hint; /* advisory ViStatus bit pattern */
    uint64_t queued_us, elapsed_us;
} gpib_api_result_t;

typedef struct {
    gpib_client_t client;
    gpib_session_t session;
    gpib_request_id_t request;
    gpib_address_t address;
    gpib_api_op_t operation;
    gpib_api_state_t state;
    uint64_t submitted_us, started_us, finished_us, deadline_us;
    bool receiving, cancel_pending;
} gpib_api_info_t;

typedef struct {
    /* Cumulative counters through late_releases saturate at UINT32_MAX. */
    uint32_t submitted, completed, failed, canceled, timed_out;
    uint32_t queue_warnings;
    uint32_t rejected, lock_conflicts, dropped_events, srq, late_releases;
    uint32_t high_water, clients, sessions, locks, queued, ready;
    uint64_t max_queue_us, max_elapsed_us;
    gpib_request_id_t active, first_failed;
    gpib_term_reason_t first_reason;
    gpib_status_t first_status;
    gpib_api_info_t first_failure;
} gpib_api_report_t;

/* Public for static allocation only. Treat all storage below as private. */
typedef struct {
    gpib_client_t id;
    gpib_api_event_t events[GPIB_CFG_API_EVENTS];
    uint32_t lost;
    uint8_t head, count;
    bool subscribed;
} gpib_api_client_slot_t;
typedef struct {
    uint32_t timeout_ms;
    uint16_t limit;
    uint8_t send, stop, dab;
} gpib_api_options_t;
typedef struct {
    gpib_client_t client;
    gpib_session_t id;
    gpib_address_t address;
    gpib_api_options_t options;
    bool locked;
} gpib_api_session_slot_t;
typedef struct {
    gpib_api_info_t info;
    gpib_api_options_t options;
    gpib_api_result_t result;
    uint32_t scan;
    uint16_t tx_len;
    uint8_t reply_tag;
    bool orphan, warned;
    uint8_t data[GPIB_CFG_API_DATA_BYTES];
} gpib_api_slot_t;
typedef struct {
    gpib_context_t *ctx;
    uint64_t epoch;
    gpib_api_client_slot_t clients[GPIB_CFG_API_CLIENTS];
    gpib_api_session_slot_t sessions[GPIB_CFG_API_SESSIONS];
    gpib_api_slot_t requests[GPIB_CFG_API_REQUESTS];
    gpib_api_slot_t *running;
    gpib_handle_t txn, block;
    bool block_acked;
    uint8_t pads[31], count;
    bool present[31];
    gpib_api_report_t report;
} gpib_api_t;

/* Attach to an idle running line-mode Controller. One process call advances
 * the core once. Do not mix with other owners of the core or SRQ latch. */
gpib_status_t gpib_api_init_checked(gpib_api_t *, gpib_context_t *, size_t, uint64_t);
static inline uint64_t gpib_api_config(void) {
    return ((uint64_t)GPIB_CFG_API_CLIENTS << 40) |
        ((uint64_t)GPIB_CFG_API_SESSIONS << 32) | ((uint64_t)GPIB_CFG_API_REQUESTS << 24) |
        ((uint64_t)GPIB_CFG_API_EVENTS << 16) | GPIB_CFG_API_DATA_BYTES;
}
static inline gpib_status_t gpib_api_init(gpib_api_t *api, gpib_context_t *ctx) {
    return gpib_api_init_checked(api, ctx, sizeof(*api), gpib_api_config());
}
gpib_status_t gpib_api_process(gpib_api_t *);
gpib_status_t gpib_api_deinit(gpib_api_t *);
gpib_status_t gpib_api_connect(gpib_api_t *, gpib_client_t *);
gpib_status_t gpib_api_disconnect(gpib_api_t *, gpib_client_t);
gpib_status_t gpib_api_open(gpib_api_t *, gpib_client_t, gpib_address_t, gpib_session_t *);
bool gpib_api_owns(gpib_api_t *, gpib_client_t, gpib_session_t);
gpib_status_t gpib_api_close(gpib_api_t *, gpib_session_t);
gpib_status_t gpib_api_lock(gpib_api_t *, gpib_session_t);
gpib_status_t gpib_api_unlock(gpib_api_t *, gpib_session_t);
gpib_status_t gpib_api_set_attribute(gpib_api_t *, gpib_session_t, gpib_api_attr_t, uint32_t);
gpib_status_t gpib_api_get_attribute(gpib_api_t *, gpib_session_t, gpib_api_attr_t, uint32_t *);

/* Success means queued. TX is copied before return. QUERY reuses the same
 * buffer for RX only after the send block has been acknowledged. */
gpib_status_t gpib_api_write(gpib_api_t *, gpib_session_t, const void *, size_t, gpib_request_id_t *);
gpib_status_t gpib_api_query(gpib_api_t *, gpib_session_t, const void *, size_t, gpib_request_id_t *);
/* Same transport semantics as query. Parse a complete tagged response before
 * the block ACK. A decode error does not change the bus result. */
gpib_status_t gpib_api_query_tagged(gpib_api_t *, gpib_session_t, const void *, size_t,
                                    gpib_diag_reply_t, gpib_request_id_t *);
gpib_status_t gpib_api_read(gpib_api_t *, gpib_session_t, gpib_request_id_t *);
gpib_status_t gpib_api_read_stb(gpib_api_t *, gpib_session_t, gpib_request_id_t *);
gpib_status_t gpib_api_clear(gpib_api_t *, gpib_session_t, gpib_request_id_t *);
gpib_status_t gpib_api_trigger(gpib_api_t *, gpib_session_t, gpib_request_id_t *);
gpib_status_t gpib_api_remote(gpib_api_t *, gpib_session_t, gpib_request_id_t *);
gpib_status_t gpib_api_local(gpib_api_t *, gpib_session_t, gpib_request_id_t *);
/* FIND scans a primary address mask. The controller's PAD is excluded. */
gpib_status_t gpib_api_find(gpib_api_t *, gpib_session_t, uint32_t, gpib_request_id_t *);

gpib_status_t gpib_api_abort(gpib_api_t *, gpib_session_t, gpib_request_id_t);
gpib_status_t gpib_api_poll(gpib_api_t *, gpib_session_t, gpib_request_id_t, gpib_api_result_t *);
gpib_status_t gpib_api_release(gpib_api_t *, gpib_session_t, gpib_request_id_t);
gpib_status_t gpib_api_subscribe_srq(gpib_api_t *, gpib_client_t, bool);
/* Notifications are advisory. Poll remains authoritative after overflow. */
/* lost is cumulative per connection, saturates at UINT32_MAX, and is also
 * reported on GPIB_NO_RESULT. */
gpib_status_t gpib_api_next_event(gpib_api_t *, gpib_client_t, gpib_api_event_t *, uint32_t *lost);
gpib_status_t gpib_api_inspect(gpib_api_t *, gpib_session_t, gpib_request_id_t, gpib_api_info_t *);
gpib_status_t gpib_api_diag(gpib_api_t *, gpib_api_report_t *);
gpib_status_t gpib_api_clear_failure(gpib_api_t *);
uint32_t gpib_api_visa_hint(gpib_status_t, gpib_term_reason_t);
#ifdef __cplusplus
}
#endif
#endif
#endif
