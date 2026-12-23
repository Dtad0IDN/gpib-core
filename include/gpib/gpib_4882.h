/**
 * @file gpib_4882.h
 * @brief IEEE 488.2 Module E helper: common-command status model.
 *
 * IEEE 488.2-1992 sections 10-13. Mandatory common headers plus the
 * conditional PP1, DT1 and non-C0 groups. See docs/IEEE488_2_12_RU.md for synchronization.
 */
#ifndef GPIB_4882_H
#define GPIB_4882_H

#include "gpib/gpib_types.h"
#include "gpib/gpib_cfg.h"
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* IEEE 488.2 module E: status reporting model and common commands.
 * Pure logic, no core dependency: the integration layer feeds received
 * device-message bytes in, publishes the status, and supplies the
 * pending response buffer back to the bus. Numeric values follow
 * IEEE 488.2-1992; response queue depth is 1 ([P]).
 *
 * STB bits 0..3 and 7 are device-defined. ESB is B5 = 0x20 and MAV
 * is B4 = 0x10. B6 (0x40) is the
 * serial-poll RQS/MSS bit --- NOT stored in the device STB here: the core
 * ORs RQS in during SPAS. MSS can remain true after a poll clears rsv.
 * ESR bits: PON 0x80, URQ 0x40, CME 0x20, EXE 0x10, DDE 0x08, QYE 0x04,
 * RQC 0x02, OPC 0x01. (488.2 --10.) */

/* Legacy operations are reported as one aggregate by the owner.
 * Callbacks run on the owner thread, must not re-enter this module,
 * and must return promptly. The descriptor and user data are borrowed. */
typedef enum gpib_4882_trigger_result {
    GPIB_4882_TRIGGER_DONE, GPIB_4882_TRIGGER_PENDING, GPIB_4882_TRIGGER_REJECT
} gpib_4882_trigger_result_t;

/* Optional 12.3-12.4 operation tracking. Supply 1..32 ticket slots and
 * a zero-initialized descriptor per module. Keep both alive and exclusive
 * until re-init. If installed, trigger replaces the legacy DT1 hook for
 * both GET and *TRG. Its ticket is selected for synchronization. */
typedef struct gpib_4882_sync {
    uint32_t *tickets;
    uint8_t capacity;
    void *user;
    gpib_4882_trigger_result_t (*trigger)(void *user, uint32_t ticket);
    /* Private after bind. */
    uint32_t selected;
    uint32_t serial;
} gpib_4882_sync_t;

typedef enum gpib_4882_completion {
    GPIB_4882_COMPLETE, GPIB_4882_ABORT, GPIB_4882_EXEC_ERROR
} gpib_4882_completion_t;

typedef struct gpib_4882_ops {
    void *user;
    void (*reset)(void *user);
    /* Install for DT1. GET and *TRG call exactly the same function. */
    gpib_4882_trigger_result_t (*trigger)(void *user);
    /* true: synchronous NR1 result. false: complete later with test_done.
     * Restore device settings on success. Retire jobs before re-init. */
    bool (*self_test)(void *user, uint32_t token, int32_t *result);
    bool pp_capable; /* PP1, must match the port configuration */
} gpib_4882_ops_t;

/* Optional 11.4 sources. Initialize one entry per device-defined STB
 * summary bit. All storage (including FIFO items) belongs to the owner.
 * Configure before binding, then use the functions below for all changes. */
typedef struct gpib_4882_source {
    uint8_t summary; /* one of 1, 2, 4, 8, 128 */
    bool queue;
    union {
        struct {
            uint16_t rising, falling; /* union is the implemented mask */
            uint16_t condition, events, enable;
            bool programmable; /* false: all used event bits enabled */
        } reg;
        struct {
            uint16_t *items;
            uint16_t capacity, head, count;
        } fifo;
    };
} gpib_4882_source_t;

typedef enum gpib_4882_read {
    GPIB_4882_CONDITION, GPIB_4882_EVENTS, GPIB_4882_ENABLE, GPIB_4882_FIFO
} gpib_4882_read_t;

/* The continuation after a suspended final unit can be limit + 1. */
typedef uint16_t gpib_4882_length_t;

/* Diagnostic positions are zero-based offsets into the retained command
 * buffer, not bus byte numbers. UINT16_MAX means no applicable offset. */
struct gpib_context;
typedef struct gpib_4882_error {
    uint32_t message;
    uint16_t offset;
    int16_t code;
} gpib_4882_error_t;

typedef struct gpib_4882_counts {
    uint32_t messages, units, suppressed, input_overruns, output_overruns;
    uint32_t responses, consumed, discarded, rejected_confirms;
    uint32_t errors, lost_errors, fifo_rejects, waits, resumes;
    uint16_t peak_input, peak_output; /* output includes NL */
    uint8_t peak_errors;
} gpib_4882_counts_t;

typedef struct gpib_4882_source_report {
    uint16_t count, capacity, condition, events, enable;
    uint8_t summary;
    bool queue;
} gpib_4882_source_report_t;

typedef struct gpib_4882_report {
    gpib_4882_counts_t counts;
    gpib_4882_error_t last_error;
    gpib_4882_source_report_t sources[5]; /* summaries only, no FIFO payloads */
    uint8_t source_count;
    uint32_t message, block_left;
    uint16_t input, output, confirmed, remaining, resume_at, pre;
    uint8_t framing, waiting, errors, esr, ese, sre, stb, enabled;
    bool suppressed, overflow, available, mss, reqt, ist, opc, pending, dirty;
} gpib_4882_report_t;

typedef struct gpib_4882 {
    gpib_4882_sync_t *sync;
    gpib_4882_source_t *sources;
    const gpib_4882_ops_t *ops;
    uint32_t test_token;
    uint16_t pre;
    uint8_t pp_conditions; /* device-defined conditions for PRE 8..15 */
    uint8_t waiting;
    gpib_4882_length_t resume_at;
    bool pending, opc_armed, indefinite; /* pending: legacy group only */
    uint32_t block_left;
    char idn[73];
    uint8_t esr;
    uint8_t ese;
    uint8_t sre;
    char line_buf[GPIB_4882_BUFFER_SIZE];
    gpib_4882_length_t line_len;
    uint8_t framing;
    uint8_t length_digits;
    bool line_suppressed; /* overflow: the WHOLE line incl. tail drops */
    char resp[GPIB_4882_BUFFER_SIZE];
    gpib_4882_length_t resp_len;
    gpib_4882_length_t resp_sent;
    bool no_data; /* recognized query failed without producing any bytes */
    bool done;    /* complete response already transferred */
    bool resp_overflow; /* QYE latched: the message was dropped */
    uint8_t stb;   /* without B6 */
    union {
        bool mss;
        bool rsv; /* legacy spelling for MSS, not the physical request */
    };
    uint8_t source_count;
    uint8_t enabled; /* STB & SRE, excluding bit 6 */
    bool reqt;       /* unpublished new reason for service */
    bool stb_dirty;
    bool controller_capable; /* defaults to the compiled role */
    bool pcb_valid;
    gpib_address_t pcb;
    /* Private section 13 state. Reuse IDN in place, no second text buffer. */
    struct {
        uint8_t phase, field, pos, primary, dab;
        bool first, rsv, end;
    } aad;
#if GPIB_CFG_DIAG_LEVEL > 0 || GPIB_CFG_SCPI_QUERIES
    struct {
        gpib_4882_error_t fifo[GPIB_CFG_ERROR_DEPTH];
        uint32_t message;
        uint16_t offset;
        uint8_t head, count;
#if GPIB_CFG_DIAG_LEVEL > 0
        gpib_4882_counts_t counts;
        gpib_4882_error_t last;
        struct gpib_context *owner;
        void (*emit)(struct gpib_context *, uint16_t, uint16_t, uint16_t, uint32_t);
        uint32_t registers;
        uint16_t pre, flags;
#endif
    } diag;
#endif
} gpib_4882_t;

/* Owner only. Non-destructive snapshot, independent of STB dirty notification.
 * error_peek indexes from the oldest item. Only pop and the optional SCPI
 * error query remove one entry. *CLS clears the FIFO, preserving statistics. */
gpib_status_t gpib_4882_diag(const gpib_4882_t *m, gpib_4882_report_t *out);
gpib_status_t gpib_4882_error_peek(const gpib_4882_t *m, size_t index, gpib_4882_error_t *out);
gpib_status_t gpib_4882_error_pop(gpib_4882_t *m, gpib_4882_error_t *out);
/* Application error: negative SCPI classes -100..-499 or positive
 * device-specific code. -350 is reserved for FIFO overflow. Updates ESR even if diagnostic storage is off. */
gpib_status_t gpib_4882_report_error(gpib_4882_t *m, int16_t code);

/* Bind once after init, retaining all storage until the next init.
 * condition/enqueue report local hardware state, never raw event writes.
 * Full FIFO rejects the incoming item. source_query emits one standalone
 * NR1 reply; false leaves the source intact (busy/empty/invalid). */
bool gpib_4882_bind_sources(gpib_4882_t *m, gpib_4882_source_t *sources, size_t count);
bool gpib_4882_condition(gpib_4882_t *m, uint8_t summary, uint16_t value);
bool gpib_4882_enable(gpib_4882_t *m, uint8_t summary, uint16_t mask);
bool gpib_4882_enqueue(gpib_4882_t *m, uint8_t summary, uint16_t item);
bool gpib_4882_source_query(gpib_4882_t *m, uint8_t summary, gpib_4882_read_t kind);

/* Owner notifications, not writable ESR masks. */
void gpib_4882_user_request(gpib_4882_t *m);
void gpib_4882_device_error(gpib_4882_t *m);
void gpib_4882_raise_rqc(gpib_4882_t *m);
void gpib_4882_init(gpib_4882_t *m, const char *idn);

void gpib_4882_init_ex(gpib_4882_t *m, const char *idn, const gpib_4882_ops_t *ops);
/* Legacy group including a legacy trigger returning PENDING. Its
 * completion never retires separately tracked operations. Use nop()
 * to read the combined No-Operation-Pending flag. */
void gpib_4882_set_pending(gpib_4882_t *m, bool pending);
bool gpib_4882_nop(const gpib_4882_t *m);
/* Bind once after init. Do not install both trigger hooks. Call begin
 * before starting the hardware. Zero means no slot, do not start.
 * Use finish only from the owner, once results are valid or the job
 * has stopped. Retire stale notifications before re-init or ticket wrap. */
bool gpib_4882_bind_sync(gpib_4882_t *m, gpib_4882_sync_t *sync);
uint32_t gpib_4882_begin(gpib_4882_t *m, bool selected);
bool gpib_4882_finish(gpib_4882_t *m, uint32_t ticket, gpib_4882_completion_t result);
bool gpib_4882_test_done(gpib_4882_t *m, uint32_t token, int32_t result);
void gpib_4882_set_conditions(gpib_4882_t *m, uint8_t conditions);
bool gpib_4882_ist(const gpib_4882_t *m);
struct gpib_context;
/* Integrated profiles. Bind a fresh module between gpib_init and
 * gpib_start on a non-SC line port. Keep it exclusive until deinit.
 * The core owns DAB input and Device Clear. Do not replay CLEAR or
 * feed DABs, or use DEV_RX. The owner handles GET and publishes status.
 * DEV_TX is response traffic: a clear cancels outstanding responses.
 * Still ACK all terminal records. See docs/IEEE488_2_4_5_RU.md. */
gpib_status_t gpib_4882_bind_device(struct gpib_context *ctx, gpib_4882_t *m);
/* Same ownership, plus the optional *DLF + *AAD pair (section 13). */
gpib_status_t gpib_4882_bind_autoaddr(struct gpib_context *ctx, gpib_4882_t *m);
/* One owner and one target context. Successful publication consumes
 * reqt, independently of the stb_dirty notification. Publish after
 * every operation that may change status. Do not mix with manual rsv. */
gpib_status_t gpib_4882_publish(struct gpib_context *ctx, gpib_4882_t *m);

/* Use accept for asynchronous operation. It returns the accepted byte
 * count. Keep the unaccepted suffix (including END) during *WAI holdoff.
 * Retry after holdoff clears. A new DAB interrupts a deferred query.
 * feed is the synchronous convenience API for unblocked messages. */
bool gpib_4882_holdoff(const gpib_4882_t *m);
size_t gpib_4882_accept(gpib_4882_t *m, const char *bytes, size_t n);

/* Feed DABs in bus order. Return true for a completed, non-suppressed
 * message (including a parser error). After a DAB bearing END, always
 * call feed_end, even for NL, since #0 consumes embedded NL as data.
 * Publish status after each event. No action on IFC/ATN alone. */
bool gpib_4882_feed(gpib_4882_t *m, const char *bytes, size_t n);
bool gpib_4882_feed_end(gpib_4882_t *m);

/* DCL or addressed SDC. With a trigger hook GET returns true on
 * acceptance, and the hook has already fired. Without a hook true
 * delegates the trigger to the caller, as in the original API.
 * Retain a GET during *WAI holdoff and submit it after the holdoff.
 * Report a real bus request (brq) only with a listener, outside serial poll.
 * A passive peek at the queue never triggers UNTERMINATED. */
void gpib_4882_device_clear(gpib_4882_t *m);
bool gpib_4882_get(gpib_4882_t *m);
bool gpib_4882_talk_request(gpib_4882_t *m);

/* Legacy payload view (whole payload, no NL) and whole-message ACK.
 * Use wire/confirm instead for DEV_TX. wire returns the unsent suffix
 * including NL. Assert EOI only on that NL. Confirm only transferred bytes.
 * Both views are borrowed. Retire the transfer before mutating this object. */
const char *gpib_4882_response(const gpib_4882_t *m, size_t *len);
void gpib_4882_response_consumed(gpib_4882_t *m);
const char *gpib_4882_wire(const gpib_4882_t *m, size_t *len);
bool gpib_4882_confirm(gpib_4882_t *m, size_t sent);

static inline uint8_t gpib_4882_stb(const gpib_4882_t *m) {
    return m->stb;
}
static inline bool gpib_4882_mss(const gpib_4882_t *m) {
    return m->mss;
}
/* Compatibility accessor for MSS. Use publish for actual SR signaling. */
static inline bool gpib_4882_rsv(const gpib_4882_t *m) {
    return m->mss;
}
static inline bool gpib_4882_stb_dirty(gpib_4882_t *m) {
    bool d = m->stb_dirty;
    m->stb_dirty = false;
    return d;
}

#ifdef __cplusplus
}
#endif

#endif /* GPIB_4882_H */
