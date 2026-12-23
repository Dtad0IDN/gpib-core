/**
 * @file executor.c
 * @brief Action lifecycle (PUBLISHED->ACTIVE->QUIESCED->ACCOUNTED), event consumption, stop paths, per-block accounting, stream-session arbitration.
 */
#include <stddef.h>
#include <string.h>
#include "gpib_internal.h"

#define STOP_TARGET_ALL 0xFFFFu

bool gpib_action_busy(const struct gpib_context *ctx) {
    uint8_t st = ctx->action.state;
    return st == (uint8_t)GPIB_ACTION_PUBLISHED || st == (uint8_t)GPIB_ACTION_ACTIVE;
}

/* Prefer the lowest eligible transaction slot. When the single action
 * slot is free, an OPEN transaction's nonterminal blocks are queued.
 * A READ waiting for its next buffer has all accepted blocks terminal. */
static int next_transaction(const struct gpib_context *ctx) {
    for (int i = 0; i < GPIB_CFG_MAX_OPERATIONS; i++) {
        const struct gpib_txn_record *t = &ctx->txn[i];
        if (t->state != TXN_OPEN || t->blocks_terminal == t->block_count) {
            continue;
        }
        if (ctx->stop_request.active &&
            (ctx->stop_request.txn_slot == STOP_TARGET_ALL ||
             ctx->stop_request.txn_slot == i)) {
            continue;
        }
        /* N11-01: an open READ owns the bus even between buffers. */
        if (ctx->line.rx_session_open &&
            (ctx->line.rx_session_slot != i ||
             ctx->line.rx_session_gen != t->generation)) {
            continue;
        }
        return i;
    }
    return -1;
}

/* R17-01 / A12: submit assigns consecutive sequence numbers. While
 * the transaction is OPEN, completion removes only the FIFO head. ACK
 * may recycle its physical slot but leaves both counters unchanged.
 * Unsigned subtraction recovers the head even across UINT32_MAX. */
static int next_queued_block(const struct gpib_context *ctx, int slot) {
    const struct gpib_txn_record *t = &ctx->txn[slot];
    uint32_t pending = (uint32_t)(t->block_count - t->blocks_terminal);
    uint32_t head = t->next_block_seq - pending;

    for (int i = 0; i < GPIB_CFG_MAX_BLOCKS; i++) {
        const struct gpib_block_record *b = &ctx->block[i];
        if (b->state == BLOCK_CORE_QUEUED && b->txn_slot == slot &&
            b->txn_generation == t->generation && b->queued.txn_seq == head) {
            return i;
        }
    }
    return -1;
}

/** @brief Publish at most one action, leaving the ledger intact on a miss. */
bool gpib_executor_try_publish(struct gpib_context *ctx) {
    if (gpib_action_busy(ctx) || ctx->line.tcs) {
        return false;
    }
    if (ctx->action.state == (uint8_t)GPIB_ACTION_QUIESCED) {
        return false; /* must be accounted before the slot is reusable */
    }
    int slot = next_transaction(ctx);
    if (slot < 0) {
        return false;
    }
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    bool standby = ctx->txn[slot].kind == GPIB_REQ_DEV_TX ||
                   ctx->txn[slot].kind == GPIB_REQ_DEV_RX;
    if (gpib_line_mode(ctx) &&
        ((standby ? ctx->line.ctrl.main == GPIB_C_CADS :
         (ctx->line.ctrl.main != GPIB_C_CACS &&
          ctx->line.ctrl.main != GPIB_C_CSBS &&
          !(ctx->line.ctrl.main == GPIB_C_CAWS &&
            ctx->txn[slot].kind == GPIB_REQ_PPOLL))) ||
         ctx->line.ctrl.ifc == GPIB_C_SIAS || ctx->ifc_request ||
         ctx->line.sc_ifc_last)) {
        return false;
    }
#endif
    int b = next_queued_block(ctx, slot);
    if (b < 0) {
        return false;
    }

    struct gpib_block_record *br = &ctx->block[b];
    const struct gpib_txn_record *tr = &ctx->txn[br->txn_slot];
    struct gpib_action *a = &ctx->action;
    /* R17-05: zero is reserved for untagged port events. */
    uint16_t gen = (uint16_t)(a->generation + 1u);
    memset(a, 0, sizeof(*a));
    a->generation = gen == 0u ? 1u : gen;
    a->state = (uint8_t)GPIB_ACTION_PUBLISHED;
    a->block_slot = (uint16_t)b;
    a->block_generation = br->generation;
    a->txn_slot = br->txn_slot;
    a->kind = (tr->kind == GPIB_REQ_READ ||
               tr->kind == GPIB_REQ_RECEIVE ||
               tr->kind == GPIB_REQ_RECEIVE_RESPONSE ||
               tr->kind == GPIB_REQ_SPOLL ||
               tr->kind == GPIB_REQ_DEV_RX)
                  ? (uint8_t)GPIB_ACTION_RX_BLOCK
                  : (uint8_t)GPIB_ACTION_TX_BLOCK;
    a->data = br->data;
    a->len = br->queued.len;
    a->deadline_us = tr->deadline_us;
    /* Stream-level completion is decided by txn_after_block_terminal. */
    a->limit = br->queued.len;
    br->state = BLOCK_EXECUTOR_IN_USE; /* dispatch linearization */
#if GPIB_CFG_DIAG_LEVEL > 0
    gpib_monitor_start(ctx);
#endif
    RES(gpib_res_publish(ctx));
    GPIB_TRACE(ctx, GPIB_TRC_PUBLISH, a->generation, (uint16_t)b, br->queued.txn_seq);
    return true;
}

/* Quarantine: mandatory edge history is unrecoverable, so no safe terminal
 * result exists; the pinned block stays in BLOCK_WAIT_QUIESCENCE forever
 * (LED-04/QSC-02) and the instance escalates to STOPPING with a fault. */
static void fault_history_lost(struct gpib_context *ctx) {
    MON_CAPTURE(ctx, GPIB_TERM_FAULT, GPIB_FAULT_HISTORY_LOST, -1);
    struct gpib_action *a = &ctx->action;
    /* Only a live action holds a pinned block; an idle action must NOT be
     * marked QUIESCED, otherwise owner accounting would fabricate a result
     * for a stale block_slot. */
    if (a->state == (uint8_t)GPIB_ACTION_PUBLISHED ||
        a->state == (uint8_t)GPIB_ACTION_ACTIVE) {
        struct gpib_block_record *b = &ctx->block[a->block_slot];
        if (b->state == BLOCK_EXECUTOR_IN_USE) {
            b->state = BLOCK_WAIT_QUIESCENCE;
            b->quarantined = true;
            ctx->quarantined_blocks++;
            GPIB_TRACE(ctx, GPIB_TRC_QUARANTINE, a->block_slot, a->generation, 0);
        }
        a->state = (uint8_t)GPIB_ACTION_QUIESCED; /* no further access */
    }
    /* A01: after QUIESCED the execution is OVER -- the sequencer dies and
     * the electrical outputs come off. The old code left line.seq alive:
     * the remaining RUNNING slice kept stepping DATA_TX on the cancelled
     * block (DAV stayed asserted in STOPPING, the shared bus hung). */
    ctx->line.seq = (uint8_t)GPIB_LSEQ_IDLE;
    /* A pinned block may prevent DRAINING forever. Withdraw persistent
     * SRQ/REN/IFC as well as the transfer signals immediately. */
    if (gpib_line_mode(ctx)) gpib_lineexec_detach(ctx);
    gpib_fault_latch(ctx, GPIB_FAULT_HISTORY_LOST);
    if (ctx->lifecycle == GPIB_LC_RUNNING ||
        ctx->lifecycle == GPIB_LC_INITIALIZED) {
        ctx->lifecycle = GPIB_LC_STOPPING;
    }
    ctx->stop_request.active = true;
    ctx->stop_request.cause = (uint8_t)GPIB_TERM_FAULT;
    ctx->stop_request.txn_slot = STOP_TARGET_ALL;
}

static void action_quiesce(struct gpib_context *ctx) {
    ctx->action.state = (uint8_t)GPIB_ACTION_QUIESCED;
    /* Deferred host model: quiescence proof is synchronous; a real port must
     * prove it via the async fence procedure (MBX --5). */
}

/* C1 (final audit): the ONE stop path for a live action. A stop (cancel,
 * deadline, shutdown, fault) must kill the sequencer EXACTLY like
 * finish_action does: a QUIESCED action with a live seq left the process
 * loop stepping DATA_TX/DATA_RX on the cancelled block's buffer -- the
 * application had ACKed and reused that memory (use-after-ACK), and the
 * zombie's eventual finish_action accounted a SECOND result into a block
 * slot possibly owned by the NEXT transaction. */
static void stop_quiesce(struct gpib_context *ctx) {
    if (ctx->line.tcs ||
        (ctx->line.ctrl.main != GPIB_C_CIDS &&
         (ctx->line.seq == GPIB_LSEQ_TAKE_CONTROL ||
          ctx->line.ctrl.main == GPIB_C_CAWS))) {
        /* Retire only the action. The local tcs signal belongs to C,
         * and cannot fall before CAWS (2.12.5). No driver glitch. */
        ctx->line.seq = GPIB_LSEQ_IDLE;
        action_quiesce(ctx);
        return;
    }
    if (ctx->line.seq == GPIB_LSEQ_WAIT_REN ||
        ctx->line.seq == GPIB_LSEQ_RESET_REN) {
        /* Do not leave an unfulfilled request armed after a timeout.
         * No command phase has started, so retain the idle drive. */
        ctx->ren_request = ctx->line.sc_ren;
        ctx->line.seq = (uint8_t)GPIB_LSEQ_IDLE;
        action_quiesce(ctx);
        return;
    }
    if (ctx->line.seq == GPIB_LSEQ_DATA_RX &&
        ctx->txn[ctx->action.txn_slot].kind == GPIB_REQ_DEV_RX &&
        (ctx->line.ah.state == GPIB_AH_ACDS || ctx->line.ah.state == GPIB_AH_AWNS) &&
        (ctx->action.stop_cause == GPIB_TERM_CANCELED ||
         ctx->action.stop_cause == GPIB_TERM_TIMEOUT)) {
        ctx->line.seq = (uint8_t)GPIB_LSEQ_IDLE;
        gpib_lineexec_drain_rx(ctx);
        action_quiesce(ctx);
        return;
    }
    if (ctx->line.seq == GPIB_LSEQ_DEV_WAIT &&
        (ctx->action.stop_cause == GPIB_TERM_CANCELED ||
         ctx->action.stop_cause == GPIB_TERM_TIMEOUT)) {
        /* End the waiting buffer only. An independent command or STB
         * handshake keeps its drivers until the next idle sample. */
        ctx->line.seq = (uint8_t)GPIB_LSEQ_IDLE;
        action_quiesce(ctx);
        return;
    }
    ctx->line.seq = (uint8_t)GPIB_LSEQ_IDLE;
    ctx->line.rx_session_open = false; /* C5: a stopped stream is dead */
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    if (gpib_line_mode(ctx) && (ctx->line.ctrl.main == GPIB_C_CPWS ||
                               ctx->line.ctrl.main == GPIB_C_CPPS)) {
        /* Cancel IDY without losing ATN. The idle C step starts T9
         * after this release, before another command can be issued. */
        ctx->line.idy_rounds = 0;
        gpib_lineexec_release_hold_atn(ctx);
        action_quiesce(ctx);
        return;
    }
    if (gpib_line_mode(ctx) && ctx->line.ctrl.main == GPIB_C_CTRS) {
        /* TCT is already on the bus. A peer may have taken control
         * even though common DAC was never observed. Never reassert
         * ATN on this stop path. An SC can recover through IFC. */
        ctx->line.ctrl.main = GPIB_C_CIDS;
        MON_EDGE(ctx, C, line.ctrl.main, GPIB_WHY_STOP);
        ctx->line.ctrl.main_hold = false;
        ctx->line.send_tct = false;
        ctx->action.last_byte_uncertain = true;
        gpib_sh_init(&ctx->line.sh);
        MON_EDGE(ctx, SH, line.sh.state, GPIB_WHY_STOP);
        ctx->line.sh.require_dac_low = true;
        gpib_lineexec_release(ctx);
        action_quiesce(ctx);
        return;
    }
    if (gpib_line_mode(ctx) &&
        ctx->line.ctrl.main != GPIB_C_CIDS &&
        (ctx->line.sh.state == GPIB_SH_SDYS ||
         ctx->line.sh.state == GPIB_SH_STRS ||
         ctx->line.sh.state == GPIB_SH_SWNS)) {
        /* C3/N11-04: a byte cycle is OPEN (SDYS: driven not yet sent,
         * STRS: DAV up awaiting acceptance, SWNS: accepted, cycle not
         * closed). Interrupt via ATN -- the normative controller
         * takeover: request ATN in the SAME drive that drops DAV.
         * Per 2.12.5 this cannot guarantee what a peer has latched. The ATN line is then HELD by the idle CACS
         * drive (no one-round false gap: we skip the full release and
         * let the idle drive own ATN from the next round on) until the
         * next control sequence or the off-bus detach. Only a byte
         * still in STRS is unproven. Hold width must be
         * re-verified against real transceivers. */
        gpib_line_drive_t req;
        memset(&req, 0, sizeof(req));
        req.atn = true;
        gpib_lineexec_drive_out(ctx, &req);
        ctx->port->drive_data(ctx->port->user, NULL);
        /* The C model walks the takeover chain (CSBS -> CSWS -> CAWS ->
         * CACS) on tca: mark the line intent so the idle drive holds
         * ATN through the whole march instead of dropping it while the
         * FSM is between states. */
        ctx->line.we_drive_atn = true;
        action_quiesce(ctx);
        return;
    }
#endif /* CONTROLLER */
    /* A device releases its own drivers without asserting ATN. */
    gpib_lineexec_release(ctx);
    action_quiesce(ctx);
}

static void consume_event(struct gpib_context *ctx, const gpib_port_event_t *ev);

bool gpib_executor_pump_events(struct gpib_context *ctx, int budget) {
    gpib_port_event_t ev;
    while (budget-- > 0) {
        if (!ctx->port->poll_event(ctx->port->user, &ev)) return true;
        consume_event(ctx, &ev);
        if (ctx->lifecycle != GPIB_LC_RUNNING ||
            (gpib_action_busy(ctx) && ctx->action.stop_cause != GPIB_TERM_NONE))
            return false;
    }
    RES(gpib_res_batch(ctx));
    /* A full batch can still hide a short IFC behind SRQ facts. */
    return false;
}

static void consume_event(struct gpib_context *ctx, const gpib_port_event_t *ev) {
    struct gpib_action *a = &ctx->action;
    if (ev->type == (uint8_t)GPIB_PEVT_HISTORY_LOST) {
        fault_history_lost(ctx);
        return;
    }
    /* Untagged events (IFC from the line) apply globally; tagged events must
     * match the live action generation, else they are stale IRQ facts. */
    if (ev->tag != 0 && (ev->tag != a->generation || !gpib_action_busy(ctx))) {
        ctx->dropped_stale_events++; /* old front may not act for new action */
        GPIB_TRACE(ctx, GPIB_TRC_STALE_DROP, ev->tag, a->generation,
            (uint32_t)ctx->dropped_stale_events);
        return;
    }
    if (ev->type == (uint8_t)GPIB_PEVT_SRQ) {
        /* Preserve the diagnostic IRQ count separately from the sticky
         * application notification. Never end a block on SRQ. */
        ctx->line.srq_pending = true;
        ctx->srq_events++;
        GPIB_TRACE(ctx, GPIB_TRC_SRQ, 0, 0, (uint32_t)ctx->srq_events);
        return;
    }
    if (ev->type == (uint8_t)GPIB_PEVT_DEVICE_CMD) {
        /* Raw observed command byte for this device: latched for the
         * application, unclassified, never affecting the running action
         * (REQ-016 structural part; classification awaits OPEN-01/02). */
        ctx->dev_evt[ctx->dev_evt_head] = ev->data;
        ctx->dev_evt_head = (ctx->dev_evt_head + 1u) % GPIB_CFG_DEVICE_EVENTS;
        if (ctx->dev_evt_count < GPIB_CFG_DEVICE_EVENTS) {
            ctx->dev_evt_count++;
            RES(gpib_res_events(ctx));
        } else {
            ctx->dev_evt_dropped++;
            RES(gpib_res_drop(ctx, false));
        }
        GPIB_TRACE(ctx, GPIB_TRC_DEVICE_CMD, 0, 0, ev->data);
        return;
    }
    bool live = a->state == (uint8_t)GPIB_ACTION_PUBLISHED ||
                a->state == (uint8_t)GPIB_ACTION_ACTIVE;
    if (!live) {
        /* No action is dispatched: an SRQ fact is still counted; any action
         * scoped fact (deadline/ATN/EOI aimed at a finished action) is a
         * late IRQ and may not touch retired blocks.
         * A02: an UNTAGGED IFC is GLOBAL (488.1 3.8) -- it resets the
         * device-side interface functions regardless of any operation;
         * dropping it as "stale" left a Listener addressed after the
         * interface had been cleared on the wire. */
        if (ev->type == (uint8_t)GPIB_PEVT_IFC && ev->tag == 0) {
            gpib_lineexec_external_ifc(ctx);
            GPIB_TRACE(ctx, GPIB_TRC_STALE_DROP, 0, 0, 0xFEEDu);
        } else {
            ctx->dropped_stale_events++;
        }
        return;
    }
    switch (ev->type) {
    case (uint8_t)GPIB_PEVT_ATN_COMMAND:
        if (a->stop_cause == (uint8_t)GPIB_TERM_NONE) {
            /* P1 (R12): data phase ends here; the command byte is captured
             * for the owner and never enters the RX payload. */
            a->stop_cause = (uint8_t)GPIB_TERM_PHASE_INTERRUPTED;
            a->command_valid = true;
            a->command_byte = ev->data;
        }
        break;
    case (uint8_t)GPIB_PEVT_IFC:
        gpib_lineexec_external_ifc(ctx);
        if (a->stop_cause == (uint8_t)GPIB_TERM_NONE) {
            a->stop_cause = (uint8_t)GPIB_TERM_IFC;
        }
        break;
    case (uint8_t)GPIB_PEVT_DEADLINE:
        if (a->stop_cause == (uint8_t)GPIB_TERM_NONE) {
            a->stop_cause = (uint8_t)GPIB_TERM_TIMEOUT;
        }
        break;
    case (uint8_t)GPIB_PEVT_EOI:
        if (a->stop_cause == (uint8_t)GPIB_TERM_NONE &&
            a->kind == (uint8_t)GPIB_ACTION_RX_BLOCK) {
            a->stop_cause = (uint8_t)GPIB_TERM_COMPLETED;
            a->eoi_terminated = true;
        }
        break;
    default:
        break;
    }
}

/**
 * @brief Advance the current action one step (event, deadline, FSM, or byte-pump).
 * @param ctx Instance context.
 * @return true while the action is still active.
 */
#if GPIB_CFG_DIAG_LEVEL >= 2
static bool executor_round(struct gpib_context *ctx) {
#else
bool gpib_executor_step(struct gpib_context *ctx) {
#endif
    struct gpib_action *a = &ctx->action;
    const struct gpib_port *port = ctx->port;

    bool can_sample = true;
    if (gpib_line_mode(ctx)) {
        can_sample = gpib_executor_pump_events(ctx, GPIB_CFG_PROCESS_BUDGET);
    } else {
        /* Byte ports interleave one queued fact and one transfer. */
        gpib_port_event_t ev;
        if (port->poll_event(port->user, &ev)) consume_event(ctx, &ev);
    }
    if (a->state == (uint8_t)GPIB_ACTION_QUIESCED)
        return false; /* HISTORY_LOST already resolved the action */
    /* Instance stop latch has priority over new execution (MBX-01). */
    if (ctx->stop_request.active &&
        (ctx->stop_request.txn_slot == a->txn_slot ||
         ctx->stop_request.txn_slot == STOP_TARGET_ALL ||
         ctx->stop_request.cause != (uint8_t)GPIB_TERM_CANCELED) &&
        a->stop_cause == (uint8_t)GPIB_TERM_NONE) {
        a->stop_cause = ctx->stop_request.cause;
    }
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    /* User IFC preempts the old exchange before the first IFC drive.
     * RESET owns its own pulse and waits for it to finish. */
    if (gpib_line_mode(ctx) && ctx->ifc_request &&
        ctx->line.seq != (uint8_t)GPIB_LSEQ_RESET_IFC &&
        a->stop_cause == (uint8_t)GPIB_TERM_NONE)
        a->stop_cause = (uint8_t)GPIB_TERM_IFC;
#endif
    /* Structural deadline (REQ-025): an expired deadline ends the action
     * even when the owner services it late; success is never fabricated
     * from a missed check (PROGRESS_CONTRACT --6). Numeric norms stay [O]. */
    if (a->stop_cause == (uint8_t)GPIB_TERM_NONE && a->deadline_us != 0 &&
        gpib_deadline_due(port->now_us(port->user), a->deadline_us)) {
        a->stop_cause = (uint8_t)GPIB_TERM_TIMEOUT;
        GPIB_TRACE(ctx, GPIB_TRC_DEADLINE_EXPIRE, a->generation, 0,
            (uint32_t)a->committed);
    }

#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    /* TCT can arrive while a standby controller is already waiting
     * for another *PCB. Retire that unused buffer without dropping ATN.
     * CADS still needs its last AH cycle before taking control. */
    if (gpib_action_busy(ctx) && ctx->line.ctrl.main == GPIB_C_CACS &&
        (ctx->txn[a->txn_slot].kind == GPIB_REQ_DEV_TX ||
         ctx->txn[a->txn_slot].kind == GPIB_REQ_DEV_RX) &&
        (a->state == GPIB_ACTION_PUBLISHED || ctx->line.seq == GPIB_LSEQ_DEV_WAIT)) {
        if (a->stop_cause == GPIB_TERM_NONE)
            a->stop_cause = GPIB_TERM_PHASE_INTERRUPTED;
        MON_CAPTURE(ctx, (gpib_term_reason_t)a->stop_cause, GPIB_FAULT_NONE, -1);
        ctx->line.seq = GPIB_LSEQ_IDLE;
        action_quiesce(ctx);
        return false;
    }
#endif
#if GPIB_CFG_DIAG_LEVEL > 0
    if (a->stop_cause != GPIB_TERM_NONE && gpib_action_busy(ctx))
        MON_CAPTURE(ctx, (gpib_term_reason_t)a->stop_cause, GPIB_FAULT_NONE, -1);
#endif
    if (!can_sample && a->stop_cause == GPIB_TERM_NONE)
        return gpib_action_busy(ctx);
    if (a->state == (uint8_t)GPIB_ACTION_PUBLISHED) {
        if (a->stop_cause != (uint8_t)GPIB_TERM_NONE) {
            /* Stop won before acceptance. A published buffer never owned the lines.
             * Keep the background command or poll handshake intact. */
            if (a->stop_cause != GPIB_TERM_CANCELED &&
                a->stop_cause != GPIB_TERM_TIMEOUT) {
                ctx->line.seq = (uint8_t)GPIB_LSEQ_IDLE;
                gpib_lineexec_release(ctx);
            }
            action_quiesce(ctx);
            return false;
        }
        if (gpib_line_mode(ctx)) {
            gpib_lineexec_begin(ctx);
        }
        a->state = (uint8_t)GPIB_ACTION_ACTIVE;
        GPIB_TRACE(ctx, GPIB_TRC_ACCEPT, a->generation, 0, 0);
        return true;
    }
    if (a->state != (uint8_t)GPIB_ACTION_ACTIVE) {
        return false;
    }
    if (a->stop_cause != (uint8_t)GPIB_TERM_NONE) {
        /* C3 (partial): an aborted byte cycle is UNPROVEN on the wire --
         * the acceptor may have latched the byte when we dropped DAV. */
        if (gpib_lineexec_byte_pending(ctx)) {
            a->last_byte_uncertain = true;
        }
        a->state = (uint8_t)GPIB_ACTION_STOP_REQUESTED;
        stop_quiesce(ctx);
        return false;
    }
    if (gpib_line_mode(ctx)) {
        gpib_lineexec_step(ctx);
        return a->state == (uint8_t)GPIB_ACTION_ACTIVE;
    }
    /* Bounded byte step of the host model; `committed` counts only bytes
     * with completed (simulated) handshake, never observed-only data. */
    uint8_t *buf = (uint8_t *)(uintptr_t)a->data + a->committed;
    size_t cap = a->len - a->committed;
    gpib_dir_t dir = (a->kind == (uint8_t)GPIB_ACTION_TX_BLOCK) ? GPIB_DIR_TX
                                                                : GPIB_DIR_RX;
    size_t moved = port->transfer(port->user, dir, buf, cap);
    if (moved > cap) {
        moved = cap;
    }
    a->committed += moved;
    if (a->limit != 0 && a->committed >= a->limit) {
        a->stop_cause = (uint8_t)GPIB_TERM_COMPLETED;
        a->state = (uint8_t)GPIB_ACTION_STOP_REQUESTED;
        GPIB_TRACE(ctx, GPIB_TRC_COMPLETE, a->generation, 0,
            (uint32_t)a->committed);
        action_quiesce(ctx);
        return false;
    }
    return true;
}

#if GPIB_CFG_DIAG_LEVEL >= 2
bool gpib_executor_step(struct gpib_context *ctx) {
    bool active = executor_round(ctx);
    if (ctx->resources.mailbox != ctx->action.state) gpib_res_mailbox(ctx);
    gpib_monitor_tick(ctx);
    return active;
}
#endif

static void gpib_txn_after_block_terminal(struct gpib_context *ctx,
    uint16_t slot);

void gpib_executor_account(struct gpib_context *ctx) {
    struct gpib_action *a = &ctx->action;
    struct gpib_block_record *b = &ctx->block[a->block_slot];
    if (a->state != (uint8_t)GPIB_ACTION_QUIESCED) {
        return;
    }
    gpib_term_reason_t cause = (gpib_term_reason_t)a->stop_cause;
    if (cause == GPIB_TERM_NONE) {
        cause = GPIB_TERM_COMPLETED; /* defensive: quiesced implies a cause */
    }
    a->state = (uint8_t)GPIB_ACTION_RESULT_ACCOUNTED;
    RES(gpib_res_mailbox(ctx));
    /* C2 (final audit): the stop latch is CONSUMED once its target
     * action reached its single terminal record. It used to stay armed
     * forever: the cancelled slot was excluded from dispatch for its
     * whole lifetime and every later cancel silently did nothing. */
    if (ctx->stop_request.active &&
        ctx->stop_request.txn_slot == a->txn_slot) {
        ctx->stop_request.active = false;
    }
    GPIB_TRACE(ctx, GPIB_TRC_ACCOUNT, a->block_slot, a->generation,
        (uint32_t)cause);
    if (b->quarantined) {
        return; /* no safe result exists; block stays pinned (LED-04) */
    }
    /* ACTION_QUIESCED proven synchronously in this host model: */
    b->state = BLOCK_ACCOUNTABLE;
    b->result.status = GPIB_OK;
    b->result.reason = (uint8_t)cause;
    if (cause == GPIB_TERM_COMPLETED) {
        if (a->eoi_terminated) {
            b->result.end_cause = GPIB_END_EOI;
        } else if (a->char_terminated) {
            b->result.end_cause = GPIB_END_CHAR;
        } else {
            b->result.end_cause = GPIB_END_LENGTH;
        }
    } else {
        b->result.end_cause = GPIB_END_NONE;
    }
    b->result.bytes_confirmed = a->committed;
    b->result.last_byte_uncertain =
        (cause == GPIB_TERM_FAULT) || a->last_byte_uncertain;
    if (ctx->txn[a->txn_slot].kind == GPIB_REQ_SPOLL) {
        /* The staged byte IS the status byte of the serial poll.
         * AUD-16: the sequencer captured it into the block-OWNED
         * payload (the view stays valid until THIS block's ACK even if
         * the txn slot is reused); mirror it into the txn record for
         * the transaction-level aggregation. */
        ctx->txn[a->txn_slot].poll_byte = b->internal_payload;
    } else if (ctx->txn[a->txn_slot].kind == GPIB_REQ_PPOLL) {
        b->internal_payload = ctx->txn[a->txn_slot].poll_byte;
    }
    b->state = BLOCK_RESULT_READY;
    RES(gpib_res_ready(ctx, a->block_slot, false));
    ctx->txn[a->txn_slot].blocks_terminal++;
    ctx->txn[a->txn_slot].stream_bytes += a->committed;
    if (ctx->txn[a->txn_slot].kind == GPIB_REQ_ALLSPOLL ||
        ctx->txn[a->txn_slot].kind == GPIB_REQ_FINDRQS) {
        struct gpib_txn_record *tr = &ctx->txn[a->txn_slot];
        size_t n = tr->poll.index;
        tr->stream_bytes = n;
        b->result.bytes_confirmed = n;
        if (tr->kind == GPIB_REQ_FINDRQS) {
            bool found = cause == GPIB_TERM_COMPLETED && n &&
                         (tr->poll.results[n-1] & 0x40u);
            *tr->poll.find_out = found ? n-1 : SIZE_MAX;
            if (!found && cause == GPIB_TERM_COMPLETED)
                b->result.status = GPIB_NOT_FOUND;
        }
    }
    gpib_txn_after_block_terminal(ctx, a->txn_slot);
}

static void gpib_txn_after_block_terminal(struct gpib_context *ctx,
    uint16_t slot) {
    struct gpib_txn_record *t = &ctx->txn[slot];
    if (t->state != TXN_OPEN && t->state != TXN_FINISHING) {
        return;
    }
    /* Single scan over correlated terminal records; state check matters
     * because free slots carry zeroed correlation fields. */
    gpib_term_reason_t cause = GPIB_TERM_NONE;
    gpib_end_cause_t end = GPIB_END_NONE;
    for (int i = 0; i < GPIB_CFG_MAX_BLOCKS; i++) {
        struct gpib_block_record *b = &ctx->block[i];
        if (b->state != BLOCK_RESULT_READY || b->txn_slot != slot ||
            b->txn_generation != t->generation) {
            continue;
        }
        if (b->result.reason != GPIB_TERM_COMPLETED &&
            b->result.reason != GPIB_TERM_NOT_STARTED && cause == GPIB_TERM_NONE) {
            cause = (gpib_term_reason_t)b->result.reason;
        }
        if (b->result.end_cause == GPIB_END_EOI) {
            end = GPIB_END_EOI;
        }
        if (b->result.end_cause == GPIB_END_CHAR) {
            end = GPIB_END_CHAR;
        }
    }
    bool all_known_terminal = (t->blocks_terminal == t->block_count);
    if (cause == GPIB_TERM_NONE && t->kind == GPIB_REQ_READ) {
        /* READ streams close on the declared count, on EOI or on the
         * 16.2.6 stop character; a drained block queue without any of
         * those is controlled backpressure, not completion (REQ-026/035). */
        if (end == GPIB_END_EOI || end == GPIB_END_CHAR) {
            cause = GPIB_TERM_COMPLETED; /* end stays as matched */
        } else if (all_known_terminal && t->rx.limit != 0 &&
                   t->stream_bytes >= t->rx.limit) {
            cause = GPIB_TERM_COMPLETED;
            end = GPIB_END_LENGTH;
        } else {
            if (all_known_terminal)
                GPIB_TRACE(ctx, GPIB_TRC_RX_NEED_BUFFER, slot, 0, t->generation);
            return; /* stay open: stream continues or backpressure pause */
        }
    } else if (cause == GPIB_TERM_NONE) {
        /* WRITE/WRITE_MANY/DEV_TX/DEV_RX: auto-close once every accepted
         * block is terminal (stream end semantics [P], OPEN-23); the end
         * cause inherits EOI from the terminal blocks if any. */
        if (!all_known_terminal) {
            return;
        }
        cause = GPIB_TERM_COMPLETED;
        if (end != GPIB_END_CHAR) end = GPIB_END_LENGTH;
        for (int i = 0; i < GPIB_CFG_MAX_BLOCKS; i++) {
            struct gpib_block_record *b = &ctx->block[i];
            if (b->state == BLOCK_RESULT_READY && b->txn_slot == slot &&
                b->txn_generation == t->generation &&
                b->result.end_cause == GPIB_END_EOI) {
                end = GPIB_END_EOI;
                break;
            }
        }
    }
    /* AUD-03: a TERMINAL READ releases the stream-session ownership in
     * the same transition -- a length-completed stream used to leave
     * rx_session_open forever and the scheduler starved every later
     * transaction (the next WRITE was accepted but never dispatched). */
    if (t->kind == GPIB_REQ_READ && ctx->line.rx_session_open &&
        ctx->line.rx_session_slot == slot &&
        ctx->line.rx_session_gen == t->generation) {
        ctx->line.rx_session_open = false;
    }
    t->state = TXN_FINISHING;
    gpib_ledger_terminalize_txn_blocks(ctx, slot);
    gpib_status_t status = GPIB_OK;
    if (t->kind == GPIB_REQ_FINDRQS && cause == GPIB_TERM_COMPLETED &&
        *t->poll.find_out == SIZE_MAX) status = GPIB_NOT_FOUND;
    gpib_ledger_try_publish_txn(ctx, slot, status, cause, end);
}
