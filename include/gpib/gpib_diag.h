#ifndef GPIB_DIAG_H
#define GPIB_DIAG_H

#include "gpib.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Single owner, like gpib_process. Zero-initialize one cursor per reader.
 * A disabled group is excluded BEFORE insertion into the shared ring. */
enum {
    GPIB_DIAG_CORE = 1u,
    GPIB_DIAG_EXEC = 2u,
    GPIB_DIAG_TXN = 4u,
    GPIB_DIAG_PORT = 8u,
    GPIB_DIAG_FSM = 16u,
    GPIB_DIAG_BUS = 32u,
    GPIB_DIAG_VISA = 64u,
    GPIB_DIAG_PROGRESS = 128u,
    GPIB_DIAG_RESOURCES = 256u,
    GPIB_DIAG_MESSAGES = 512u,
    GPIB_DIAG_STATUS = 1024u,
    GPIB_DIAG_SCPI = 2048u,
    GPIB_DIAG_API = 4096u
};

/* Diagnostic IDs are independent of the protocol state values. */
typedef enum gpib_diag_machine {
    GPIB_FSM_SH,
    GPIB_FSM_AH,
    GPIB_FSM_T,
    GPIB_FSM_SP,
    GPIB_FSM_TE,
    GPIB_FSM_L,
    GPIB_FSM_LE,
    GPIB_FSM_SR,
    GPIB_FSM_RL,
    GPIB_FSM_DC,
    GPIB_FSM_DT,
    GPIB_FSM_PP,
    GPIB_FSM_PP_CFG,
    GPIB_FSM_C,
    GPIB_FSM_C_SRQ,
    GPIB_FSM_C_SC,
    GPIB_FSM_C_IFC,
    GPIB_FSM_C_REN,
    GPIB_FSM_COUNT
} gpib_diag_machine_t;

typedef enum gpib_diag_wait {
    GPIB_WAIT_IDLE,
    GPIB_WAIT_DISPATCH,
    GPIB_WAIT_PORT_SAMPLE,
    GPIB_WAIT_DEVICE_ADDRESS,
    GPIB_WAIT_BYTE_PORT,
    GPIB_WAIT_T1,
    GPIB_WAIT_NRFD,
    GPIB_WAIT_NDAC,
    GPIB_WAIT_DAV,
    GPIB_WAIT_DAV_RELEASE,
    GPIB_WAIT_T3,
    GPIB_WAIT_LOCAL_READY,
    GPIB_WAIT_CONTROL,
    GPIB_WAIT_REN,
    GPIB_WAIT_IFC,
    GPIB_WAIT_PPOLL,
    GPIB_WAIT_NO_ACCEPTOR_CHECK,
    GPIB_WAIT_EXECUTOR,
} gpib_diag_wait_t;

typedef enum gpib_diag_cause {
    GPIB_WHY_INIT,
    GPIB_WHY_SOURCE_ACTIVE,
    GPIB_WHY_NEW_BYTE,
    GPIB_WHY_T1_RFD,
    GPIB_WHY_DAC,
    GPIB_WHY_NBA_CLEAR,
    GPIB_WHY_ROLE_LOST,
    GPIB_WHY_ADDRESSED,
    GPIB_WHY_READY,
    GPIB_WHY_DAV_ASSERT,
    GPIB_WHY_DAV_RELEASE,
    GPIB_WHY_T3,
    GPIB_WHY_DATA_ACCEPTED,
    GPIB_WHY_NOT_READY,
    GPIB_WHY_UNADDRESSED,
    GPIB_WHY_IFC,
    GPIB_WHY_RESET,
    GPIB_WHY_RX_DRAIN,
    GPIB_WHY_ATN_ON,
    GPIB_WHY_ATN_OFF,
    GPIB_WHY_ADDRESS_CONFIG,
    GPIB_WHY_AUTO_ADDRESS,
    GPIB_WHY_RSV,
    GPIB_WHY_SERIAL_POLL,
    GPIB_WHY_REQUEST_CLEARED,
    GPIB_WHY_REN_RELEASE,
    GPIB_WHY_RTL,
    GPIB_WHY_ACDS_END,
    GPIB_WHY_IDY,
    GPIB_WHY_IDY_END,
    GPIB_WHY_TCT_RECEIVED,
    GPIB_WHY_TCT_SENT,
    GPIB_WHY_TCT_END,
    GPIB_WHY_GTS,
    GPIB_WHY_RPP,
    GPIB_WHY_RPP_END,
    GPIB_WHY_T6,
    GPIB_WHY_T7,
    GPIB_WHY_T8,
    GPIB_WHY_T9,
    GPIB_WHY_T10,
    GPIB_WHY_TADS,
    GPIB_WHY_TCA,
    GPIB_WHY_TCS,
    GPIB_WHY_TCS_END,
    GPIB_WHY_SRQ_ON,
    GPIB_WHY_SRQ_OFF,
    GPIB_WHY_SYSTEM_ON,
    GPIB_WHY_SYSTEM_OFF,
    GPIB_WHY_SIC,
    GPIB_WHY_SRE_OFF,
    GPIB_WHY_STOP,
    /* Add gpib_ifcmd_class_t to this base for accepted commands. */
    GPIB_WHY_COMMAND
} gpib_diag_cause_t;

typedef struct gpib_diag_state {
    uint64_t entered_us, elapsed_us;
    uint8_t state, previous, cause;
} gpib_diag_state_t;

/* A self-contained copy, never a pointer into an application buffer.
 * Slot/action fields only apply when the corresponding flag is true.
 * Sample and drive bits use the same asserted-line order as G1 BUS. */
typedef struct gpib_diag_report {
    uint64_t epoch, time_us, sample_us, quiet_us, process_gap_us;
    size_t committed, length;
    uint32_t generation, block_generation, snapshot_id;
    uint16_t slot, block, action;
    gpib_address_t address; /* Stored descriptor address, not inferred from wire. */
    uint8_t fsm[GPIB_FSM_COUNT];
    uint8_t phase, wait, reason, fault, kind, action_state;
    uint8_t lines, drive, dio;
    bool has_txn, has_action, uncertain, stalled;
    bool sampled, sample_failed, dio_valid;
} gpib_diag_report_t;

/* Same single-owner rules as gpib_process. Levels 1+ keep the first
 * failure until explicit clear or deinit. A stall alone is advisory. */
gpib_status_t gpib_diag_live(gpib_context_t *ctx, gpib_diag_report_t *out);
gpib_status_t gpib_diag_snapshot(gpib_context_t *ctx, gpib_diag_report_t *out);
gpib_status_t gpib_diag_clear_snapshot(gpib_context_t *ctx);
/* Level 2+. Zero disables warnings. Changing the threshold starts a new window. */
gpib_status_t gpib_diag_set_stall_us(gpib_context_t *ctx, uint64_t threshold);
/* Level 3+. cause is a GPIB_WHY_* value or GPIB_WHY_COMMAND + command class. */
gpib_status_t gpib_diag_state(gpib_context_t *ctx, gpib_diag_machine_t machine,
    gpib_diag_state_t *out);

/* Level 2+, owner thread only. Cumulative counters saturate per epoch. */
typedef struct gpib_diag_counts {
    uint32_t txn_full, block_full, early_ack, invalid_ack, overdue_ack, late_ack;
    uint32_t queue_waits, mailbox_waits, detach_waits, full_batches;
    uint16_t txns, blocks, queued, txn_ack, block_ack;
    uint16_t peak_txns, peak_blocks, peak_queued, peak_txn_ack, peak_block_ack;
    size_t peak_device, peak_df;
} gpib_diag_counts_t;

typedef struct gpib_diag_resources {
    gpib_diag_counts_t counts;
    uint64_t epoch, now_us, oldest_queue_us, oldest_ack_us;
    uint64_t mailbox_us, quiet_us, detach_us;
    uint64_t device_drops, df_drops, trace_drops;
    size_t device_depth, df_depth, trace_depth;
    uint16_t waiting_rx, borrowed_tx, borrowed_rx, quarantined, retired_txns, retired_blocks;
    uint16_t overdue_txns, overdue_blocks, action;
    uint8_t action_state, wait;
    bool mailbox_stalled, executor_stalled, detach_pending, detach_stalled;
} gpib_diag_resources_t;

typedef struct gpib_diag_slot {
    gpib_handle_t handle, parent; /* parent is historical, may already be released */
    uint64_t age_us; /* txn: submission or result, block: latest stage */
    size_t capacity, confirmed, block_count, terminal;
    uint8_t state, request, reason; /* state: gpib_{txn,block}_state_t */
    bool ready, warned, quarantined, external, rx, waiting_rx;
} gpib_diag_slot_t;

typedef struct gpib_diag_buffer {
    gpib_handle_t first;
    size_t tx, rx, descriptors; /* intersecting ranges, not unique allocations */
} gpib_diag_buffer_t;

gpib_status_t gpib_diag_resources(gpib_context_t *ctx, gpib_diag_resources_t *out);
/* Enumerate occupied records without a saved handle. Free slot: GPIB_NO_RESULT. */
gpib_status_t gpib_diag_slot(gpib_context_t *ctx, gpib_handle_kind_t kind,
    uint16_t slot, gpib_diag_slot_t *out);
/* Query one instance only. Never dereferences data or transfers ownership. */
gpib_status_t gpib_diag_buffer(gpib_context_t *ctx, const void *data, size_t len,
    gpib_diag_buffer_t *out);
/* Optional owner watchdog tick. Also called by gpib_process. */
gpib_status_t gpib_diag_check(gpib_context_t *ctx);

/* Inspect one complete, confirmed ASCII response in an unacknowledged
 * RX block. Caller chooses the query type. No I/O, no ACK, no status read. */
typedef enum gpib_diag_reply {
    GPIB_REPLY_SCPI, GPIB_REPLY_ESR, GPIB_REPLY_STB, GPIB_REPLY_ESE, GPIB_REPLY_SRE
} gpib_diag_reply_t;
gpib_status_t gpib_diag_4882_reply(gpib_context_t *ctx, gpib_handle_t block,
    gpib_diag_reply_t query, int16_t *value);

typedef struct gpib_diag_stream {
    uint64_t epoch;
    uint64_t next;
    uint64_t last_beat_us;
    uint32_t snapshot_id;
    bool started;
    bool last_was_beat;
} gpib_diag_stream_t;

#define GPIB_DIAG_LINE_MAX 336u
/* Return true only after copying ALL bytes. On false consume NOTHING.
 * No wait, no re-entry. Data valid only during the call. */
typedef bool (*gpib_diag_send_t)(void *user, const char *data, size_t n);

/* Try one event or a periodic heartbeat. Zero interval disables heartbeat.
 * GPIB_NO_RESULT: caught up. GPIB_BUSY_RESOURCES: retry on next owner tick.
 * A newly initialized context starts a new stream. */
gpib_status_t gpib_diag_poll(gpib_context_t *ctx, gpib_diag_stream_t *stream,
    uint64_t now_us, uint64_t interval_us, gpib_diag_send_t send, void *user);
gpib_status_t gpib_diag_exclude(gpib_context_t *ctx, uint32_t groups);
/* Explicitly reported ViStatus bit pattern, never synthesized by the core.
 * The application supplies a correlation tag (e.g. a job ID). */
gpib_status_t gpib_diag_visa(gpib_context_t *ctx, uint32_t tag, uint32_t status);

#ifdef __cplusplus
}
#endif
#endif
