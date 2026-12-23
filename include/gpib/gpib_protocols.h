#ifndef GPIB_PROTOCOLS_H
#define GPIB_PROTOCOLS_H
#include "gpib/gpib.h"
#include "gpib/gpib_4882.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Optional, caller-owned controller protocols. The other four protocols
 * (RESET, ALLSPOLL, FINDRQS, FINDLSTN_EXT) are native gpib_submit requests. */
typedef enum gpib_protocol_kind {
    GPIB_PASSCTL, GPIB_REQUESTCTL, GPIB_TESTSYS, GPIB_SETADD,
    /* Section 13.3 after DCL + 100 ms. Preserve the current listener
     * set, no input list. Ordinary SETADD with count=0 remains a no-op. */
    GPIB_SETADD_CURRENT
} gpib_protocol_kind_t;

typedef struct gpib_selftest_failure {
    gpib_address_t address;
    int16_t response;
} gpib_selftest_failure_t;

#define GPIB_ID_FIELD_SIZE 67 /* 72 - three commas - three bytes + NUL */
typedef struct gpib_config_entry {
    char id[3][GPIB_ID_FIELD_SIZE]; /* maker, model, serial, NUL-terminated */
    gpib_address_t address;
    bool has_address, matched, added;
} gpib_config_entry_t;

typedef struct gpib_protocol_plan {
    gpib_protocol_kind_t kind;
    const gpib_address_t *addresses; /* one target for PASSCTL/REQUESTCTL */
    size_t count;
    gpib_selftest_failure_t *failures; /* TESTSYS, capacity >= count */
    gpib_config_entry_t *table;       /* SETADD */
    size_t capacity;                  /* output entries */
    uint64_t deadline_us;             /* absolute us, 0 disables, horizon < 2^63 us */
} gpib_protocol_plan_t;

typedef enum gpib_protocol_error {
    GPIB_PROTO_OK, GPIB_PROTO_TRANSFER, GPIB_PROTO_RESPONSE,
    GPIB_PROTO_NO_RQC, GPIB_PROTO_ID, GPIB_PROTO_TABLE_FULL,
    GPIB_PROTO_ADDRESS_WIDTH, GPIB_PROTO_ABORTED
} gpib_protocol_error_t;

typedef struct gpib_protocol {
    gpib_protocol_plan_t plan;
    size_t failed;                   /* valid on successful TESTSYS */
    gpib_address_t passed_to;        /* valid on successful handoff */
    uint8_t esr;                     /* *ESR? clears the device register */
    gpib_protocol_error_t error;
    gpib_term_reason_t reason;
    /* Private working storage, never borrowed from the stack of step(). */
    gpib_context_t *ctx;
    gpib_handle_t txn, block;
    uint64_t since, epoch;
    size_t index, size, selected;
    unsigned state, delay;
    bool pending, cancel;
    bool cleanup; /* SETADD SDC outstanding after a transport failure */
    uint8_t data[32];
    union {
        struct {
            gpib_config_entry_t device;
            uint8_t field, pos, value, delta, address[2], width;
        } aad;
        uint8_t response[32];
    } work;
} gpib_protocol_t;

/* Single owner. Retain the job, lists and outputs until step returns a
 * terminal status. step pumps gpib_process and returns GPIB_NO_RESULT
 * while busy. Call cancel, then continue stepping for cancellation.
 * Use an idle line port and do not change local address or REN mid-job. */
gpib_status_t gpib_protocol_start(gpib_context_t *ctx, gpib_protocol_t *job,
    const gpib_protocol_plan_t *plan);
gpib_status_t gpib_protocol_step(gpib_protocol_t *job);
void gpib_protocol_cancel(gpib_protocol_t *job);

/* 17.5 requesting side. Feed incoming messages through gpib_4882_feed,
 * and synchronize STB/rsv after each message. Submit DEV_RX / DEV_TX
 * via gpib_submit while in CIDS. Return is the plain 16.2.14 sequence. */
gpib_status_t gpib_request_rqc(gpib_context_t *ctx, gpib_4882_t *m);
gpib_status_t gpib_return_control(gpib_context_t *ctx, const gpib_4882_t *m,
    gpib_handle_t *txn, gpib_handle_t *block);

#ifdef __cplusplus
}
#endif
#endif
