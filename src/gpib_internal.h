#ifndef GPIB_INTERNAL_H
#define GPIB_INTERNAL_H

enum { GPIB_RSV_DIRECT, GPIB_RSV_SRIS, GPIB_RSV_SRWS, GPIB_RSV_SRAS };

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gpib/gpib.h"
#include "gpib/gpib_port.h"
#include "gpib/gpib_storage.h"
#include "gpib/gpib_4882.h"

#include "autoaddr_internal.h"
static inline bool gpib_aad_active(const struct gpib_context *ctx) {
    return ctx->device_module && ctx->device_module->aad.phase >= AA_STX;
}
void gpib_auto_dab(struct gpib_context *ctx);
void gpib_discard_responses(struct gpib_context *ctx);
void gpib_auto_clear(struct gpib_context *ctx, bool ifc);

/* Internal helpers. All entry points run on the single protocol-owner context
 * only (REQ-021, PROGRESS_CONTRACT --2): no cross-context mutation happens in
 * this increment; IRQ/executor paths arrive with the mailbox work (OPEN-03). */

/* Absolute port deadlines use serial time. Both the scheduling horizon
 * and the maximum observation delay must be less than half a clock turn.
 * Zero remains the API sentinel for an unlimited operation. */
static inline bool gpib_deadline_due(uint64_t now, uint64_t deadline) {
    return deadline != 0 && now - deadline < (UINT64_C(1) << 63);
}

/* For work without a pending core transaction, after leaving RUNNING.
 * The fault latch survives the transition from STOPPING to DRAINING. */
static inline gpib_term_reason_t gpib_shutdown_reason(const gpib_context_t *ctx) {
    return ctx->fault_latched ? GPIB_TERM_FAULT : GPIB_TERM_SHUTDOWN;
}

/* Instance identity manager (R14/REQ-072). */
gpib_status_t gpib_epoch_next(uint64_t *out);

/* Free-slot search only; the caller commits both reservations atomically
 * (RUNNING submit row: txn record + slots of all offered blocks, or nothing). */
int gpib_ledger_find_free_txn(const struct gpib_context *ctx);
int gpib_ledger_find_free_block(const struct gpib_context *ctx);

/* Validated slot lookup: epoch/kind/slot-range/generation must all match.
 * A miss never touches the slot occupied by a newer generation. */
int gpib_ledger_txn_slot(const struct gpib_context *ctx, gpib_handle_t h);
int gpib_ledger_block_slot(const struct gpib_context *ctx, gpib_handle_t h);

gpib_handle_t gpib_make_handle(const struct gpib_context *ctx, uint8_t kind,
                               uint16_t slot, uint32_t generation);

/* Terminalize all still-queued correlated blocks as NOT_STARTED. Valid in
 * this increment because no executor exists: never_dispatched is provable
 * for every CORE_QUEUED block (FIX-02/REQ-064); no fake ACTION_QUIESCED. */
void gpib_ledger_terminalize_txn_blocks(struct gpib_context *ctx,
    uint16_t txn_slot);

/* Publish the single transaction terminal record; guarded by
 * blocks_terminal == block_count (TXN_FINISHING row). Block ACKs are not
 * waited for (REQ-033, api_contract --8). */
void gpib_ledger_try_publish_txn(struct gpib_context *ctx, uint16_t txn_slot,
    gpib_status_t status, gpib_term_reason_t reason, gpib_end_cause_t end);

/* STOPPING -> DRAINING guard ingredients (LIF-07). */
bool gpib_ledger_all_terminal(const struct gpib_context *ctx);
size_t gpib_ledger_unacked(const struct gpib_context *ctx);

/* REQ-078/079: address form support of this build (TE/LE absent). */
bool gpib_address_supported(const gpib_address_t *a);

/* --- mailbox host model (executor.c) ------------------------------------- */

/* Publish the next queued block of an open, non-stop-latched transaction.
 * Returns true when an action was published. Linearization: the release
 * transition EMPTY -> PUBLISHED (MBX --3). */
bool gpib_executor_try_publish(struct gpib_context *ctx);

/* One bounded executor step: consume at most one port event, honour the stop
 * latch, move at most a bounded number of bytes. Returns true while the
 * current action still has work. */
bool gpib_executor_step(struct gpib_context *ctx);

/* Owner-side accounting of a quiesced action: exactly one terminal block
 * record (unless quarantined), then RESULT_ACCOUNTED. */
void gpib_executor_account(struct gpib_context *ctx);

/* Latch an instance fault with timestamps (RECOVERY_CONTRACT --4). */
void gpib_fault_latch(struct gpib_context *ctx, gpib_fault_code_t code);

/* True when the action slot holds unfinished work. */
bool gpib_action_busy(const struct gpib_context *ctx);

/* --- line-level engine (lineexec.c) --------------------------------------- */

enum gpib_lseq {
    GPIB_LSEQ_IDLE = 0,
    GPIB_LSEQ_CMD,
    GPIB_LSEQ_TAKE_CONTROL, /* complete only in CACS */
    GPIB_LSEQ_DATA_START,
    GPIB_LSEQ_DATA_TX,
    GPIB_LSEQ_DATA_RX,
    GPIB_LSEQ_EPILOGUE,     /* command epilogue after the data phase */
    GPIB_LSEQ_LISTEN_CMDS,
    GPIB_LSEQ_DEV_WAIT,     /* device role: wait for addressing, exchange */
    GPIB_LSEQ_POLL_ADDR,    /* ALLSPOLL/FINDRQS: MTA(next) with SPE armed */
    GPIB_LSEQ_WAIT_REN,      /* 16.2.10-13, before any addressing */
    GPIB_LSEQ_RESET_REN,     /* wait for REN on the bus */
    GPIB_LSEQ_RESET_IFC,     /* wait for the dedicated RESET pulse */
    GPIB_LSEQ_DATA_TX_PENDING, /* RESET: MLA staged, switch to DATA_TX */
    GPIB_LSEQ_PPOLL_IDY,    /* PPOLL: ATN+EOI asserted, wait T6, read PPR */
    GPIB_LSEQ_FINDLSTN_PROBE /* FINDLSTN: send MLA, observe NDAC */
};

/* True when the port provides the line slice. */
bool gpib_line_mode(const struct gpib_context *ctx);
bool gpib_lineexec_can_sync(const struct gpib_context *ctx);

/* Build the controller command prologue for the published action:
 * TX to listeners: UNL, MLA*, MTA(own); RX from device: UNL, MLA(own),
 * MTA(device); serial poll: SPE, MTA(device) with epilogue SPD, UNT.
 * Marks the action PUBLISHED -> sequencer CMD. */
/* Reconfigure every own-address automaton (init, set_address, IFC reset). */
void gpib_apply_own_address(struct gpib_context *ctx);

/* Off-bus electrical detach: releases EVERY output including the SC pair.
 * Called once at the STOPPING->DRAINING boundary (T8-01). */
void gpib_lineexec_detach(struct gpib_context *ctx);

/* AUD-10: command-action end keeps ATN held (16.2.1). */
void gpib_lineexec_release_hold_atn(struct gpib_context *ctx);

/* AUD-17: bounded drain of the port event queue from idle/queued
 * rounds. Consumes HISTORY_LOST and untagged facts; stale tagged facts
 * are discarded by generation. False defers sampling if the queue
 * may still contain older facts or a terminal event has arrived. */
bool gpib_executor_pump_events(struct gpib_context *ctx, int budget);

/* A02: reset the device-side interface functions on an UNTAGGED queued
 * IFC fact (works with and without a live action). */
void gpib_lineexec_external_ifc(struct gpib_context *ctx);
bool gpib_lineexec_byte_pending(const struct gpib_context *ctx);

/* The drive composer (R7-01): merges the persistent SC lines into every
 * exchange-scoped drive. Exported for the executor's stop path (C3). */
void gpib_lineexec_drive_out(struct gpib_context *ctx,
    gpib_line_drive_t *req);

void gpib_lineexec_begin(struct gpib_context *ctx);
/* One bounded bus exchange: read snapshot, step SH/AH, apply drives.
 * Reports completion by setting action stop_cause and quiescing it (the
 * regular accounting path then produces the terminal record). */
void gpib_lineexec_step(struct gpib_context *ctx);

/* Idle bus observation: one snapshot exchange to keep the SRQ monitor and
 * the simulated peers progressing while no action is dispatched. */
void gpib_lineexec_poll_idle(struct gpib_context *ctx);

/* Release all lines (used when the action ends or the instance stops). */
void gpib_lineexec_release(struct gpib_context *ctx);
void gpib_event_drop(gpib_context_t *ctx, bool df);
void gpib_lineexec_drain_rx(struct gpib_context *ctx);

/* --- binary trace (trace.c) ----------------------------------------------- */

#if GPIB_CFG_TRACE_EVENTS > 0
void gpib_diag_sample(struct gpib_context *ctx, const gpib_line_snap_t *snap);
#define GPIB_DIAG_SAMPLE(ctx, snap) gpib_diag_sample(ctx, snap)
void gpib_trace_write_at(struct gpib_context *ctx, uint16_t kind, uint16_t a,
    uint16_t b, uint32_t c, uint64_t stamp);
void gpib_trace_write(struct gpib_context *ctx, uint16_t kind, uint16_t a,
    uint16_t b, uint32_t c);
#define GPIB_TRACE(ctx, kind, a, b, c) \
    gpib_trace_write(ctx, (uint16_t)(kind), (uint16_t)(a), (uint16_t)(b), \
        (uint32_t)(c))
#else
#define GPIB_TRACE(ctx, kind, a, b, c) ((void)(ctx))
#define GPIB_DIAG_SAMPLE(ctx, snap) ((void)(ctx))
#endif

#if GPIB_CFG_DIAG_LEVEL > 0
void gpib_monitor_init(struct gpib_context *ctx);
void gpib_monitor_process(struct gpib_context *ctx);
void gpib_monitor_start(struct gpib_context *ctx);
void gpib_monitor_capture(struct gpib_context *ctx, gpib_term_reason_t reason,
    gpib_fault_code_t fault, int queued_slot);
gpib_diag_wait_t gpib_monitor_wait(const struct gpib_context *ctx);
#define MON_CAPTURE(ctx, reason, fault, slot) gpib_monitor_capture(ctx, reason, fault, slot)
#define MON_LINES(s) ((uint8_t)((s)->dav | ((s)->nrfd << 1) | ((s)->ndac << 2) | \
    ((s)->atn << 3) | ((s)->eoi << 4) | ((s)->srq << 5) | ((s)->ifc << 6) | ((s)->ren << 7)))
#define MON_DRIVE(ctx, s) ((ctx)->monitor.drive = MON_LINES(s))
#else
#define MON_CAPTURE(ctx, reason, fault, slot) ((void)(ctx))
#define MON_DRIVE(ctx, s) ((void)(ctx))
#endif
#if GPIB_CFG_DIAG_LEVEL >= 2
void gpib_monitor_tick(struct gpib_context *ctx);
void gpib_res_tick(gpib_context_t *ctx, uint64_t now);
void gpib_res_hold(gpib_context_t *ctx, int block, bool first);
void gpib_res_full(gpib_context_t *ctx, bool txn, bool block);
void gpib_res_publish(gpib_context_t *ctx);
void gpib_res_mailbox(gpib_context_t *ctx);
void gpib_res_detach(gpib_context_t *ctx, bool waiting);
void gpib_res_ready(gpib_context_t *ctx, int block, bool queued);
void gpib_res_txn_ready(gpib_context_t *ctx, uint16_t slot);
void gpib_res_release(gpib_context_t *ctx, gpib_handle_t h);
gpib_status_t gpib_res_reject(gpib_context_t *ctx, gpib_handle_t h, gpib_status_t status);
void gpib_res_batch(gpib_context_t *ctx);
void gpib_res_events(gpib_context_t *ctx);
#define RES(call) do { call; } while (0)
#define ACK_REJECT(status) gpib_res_reject(ctx, handle, status)
#else
#define RES(call) ((void)0)
#define ACK_REJECT(status) (status)
#endif
#if GPIB_CFG_DIAG_LEVEL >= 3
void gpib_monitor_edge(struct gpib_context *ctx, unsigned id, uint8_t state, unsigned cause);
unsigned gpib_monitor_sh(const struct gpib_context *ctx);
unsigned gpib_monitor_ah(const struct gpib_context *ctx, bool atn);
unsigned gpib_monitor_c(const struct gpib_context *ctx, const gpib_c_in_t *in);
#define MON_EDGE(ctx, id, member, why) do { \
    if ((ctx)->monitor.current[GPIB_FSM_##id] != (ctx)->member) \
        gpib_monitor_edge(ctx, GPIB_FSM_##id, (uint8_t)(ctx)->member, (why)); \
} while (0)
#else
#define MON_EDGE(ctx, id, member, why) ((void)(ctx))
#endif
#define MON_ADDRESS(ctx, cause) do { \
    MON_EDGE(ctx, T, line.tk.state, cause); \
    MON_EDGE(ctx, TE, line.tk.sec, cause); \
    MON_EDGE(ctx, SP, line.tk.sp, cause); \
    MON_EDGE(ctx, L, line.ln.state, cause); \
    MON_EDGE(ctx, LE, line.ln.sec, cause); \
} while (0)

#endif /* GPIB_INTERNAL_H */
