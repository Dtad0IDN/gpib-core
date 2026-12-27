#ifndef GPIB_H
#define GPIB_H

#include <stdbool.h>
#include <stddef.h>

#include "gpib_cfg.h"
#include "gpib_proto.h"
#include "gpib_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/**
 * @file gpib.h
 * @brief Public semantic API of the portable level-3 GPIB core.
 *
 * Semantic names only: the final C ABI, struct layouts and numeric codes
 * remain open ([O] OPEN-05/26). All functions are non-blocking, never
 * allocate, and run on the single protocol-owner context (REQ-021).
 *
 * THREAD/ISR CONTRACT (D02, independent audit): gpib_emergency_stop is
 * NOT ISR-safe to call concurrently with gpib_process -- it writes
 * multi-field state (stop latch, lifecycle, trace) without atomics, and
 * the port contract G1 requires one total order over all core calls.
 * From an ISR only the PORT layer is legal: port->emergency_inhibit
 * (electric release) plus pushing a port event into the port's own
 * queue; the owner thread observes both through gpib_process. Any other
 * integration must externally serialize all core entry points.
 */

/* Opaque instance context; the typed storage object for static placement is
 * defined by gpib_storage.h ([P] per configuration.md --7). */
typedef struct gpib_context gpib_context_t;

struct gpib_port; /* level-2 adapter contract, see gpib_port.h */

/** Immutable instance parameters (REQ-003). */
typedef struct gpib_init_params {
    bool system_controller;     /**< immutable, true unsupported in Device builds */
    gpib_address_t own_address; /**< own address form (Device listen/talk) */
    const struct gpib_port *port; /**< NULL selects the host null port */
    bool pp_capable; /**< enable PP1 capability. PPC/PPE arm the responder,
                          false = PP0: never answers a parallel poll */
} gpib_init_params_t;

/** One externally submitted operation request. */
typedef struct gpib_request {
    gpib_request_kind_t kind;
    gpib_address_t address;         /* single remote address */
    const gpib_address_t *listeners; /* WRITE_MANY or section 16 list */
    size_t listener_count;
    const void *tx_data;            /* first zero-copy TX block (borrowed) */
    size_t tx_len;                  /* zero-length blocks: policy [O] OPEN-23 */
    void *rx_data;                  /* first zero-copy RX block (borrowed) */
    size_t rx_cap;
    size_t rx_min_bytes;            /* stream target for READ (REQ-035) */
    uint64_t deadline_us;           /* absolute us, 0 disables, horizon < 2^63 us */
    const uint8_t *cmd_list;        /* SEND COMMAND: ATN command bytes */
    size_t cmd_len;
    size_t *find_out;               /* FINDRQS: result index output */
    gpib_stop_cond_t stop_cond;     /* RECEIVE stop condition (16.2.6) */
    uint8_t stop_dab;               /* GPIB_STOP_DAB: the match byte */
    gpib_send_term_t send_term;     /* SEND / SEND_DATA_BYTES only */
} gpib_request_t;

/** Instance status snapshot for diagnostics. */
typedef struct gpib_status_info {
    gpib_lifecycle_t lifecycle;
    bool fault_latched;
    uint64_t instance_epoch;
    gpib_busy_reason_t last_busy_reason;
    size_t open_transactions;
    size_t accepted_blocks;
    size_t unacked_results;
    bool srq_active;  /**< last sampled level, initially false */
    bool srq_pending; /**< assertion observed since last successful take */
    gpib_address_t own_address; /**< current address, including SETADD changes */
    bool remote; /**< disable programmable local controls in REMS/RWLS */
    bool lockout; /**< local return inhibited in LWLS/RWLS */
} gpib_status_info_t;

/** Fixed zombie/fault diagnostic (RECOVERY_CONTRACT --4). */
typedef struct gpib_fault_snapshot {
    uint64_t instance_epoch;
    gpib_lifecycle_t lifecycle;
    bool fault_latched;
    gpib_fault_code_t fault_code;
    uint64_t first_fault_us;
    uint64_t last_update_us;
    uint16_t active_action_id;      /**< action generation */
    gpib_action_state_t action_state;
    gpib_action_kind_t action_kind;
    gpib_term_reason_t stop_reason;
    bool action_quiesced;
    bool executor_quiesced;
    size_t accepted_blocks;    /**< all slots still held, including quarantine */
    size_t unacked_blocks;     /**< subset ready for block ACK, excludes txn results */
    size_t quarantined_blocks; /**< subset pinned without safe ACK */
    uint64_t srq_events; /* queued SRQ facts only, not sampled levels */
    uint64_t dropped_stale_events;
    uint64_t device_events_dropped; /**< Lost raw command bytes. */
    bool command_valid;   /**< ATN command captured by P1 yield */
    uint8_t command_byte; /**< never part of RX payload */
    bool snapshot_valid;
    uint64_t df_events_dropped; /**< Lost RL/DC/DT events, separate from raw bytes. */
} gpib_fault_snapshot_t;

/** Binary trace ring statistics. */
typedef struct gpib_trace_info {
    size_t count;     /**< valid records currently in the ring */
    uint64_t dropped; /**< records lost to ring overflow */
} gpib_trace_info_t;

/** Device-function events derived from the interface functions
 * (DCAS/DTAS/RL state changes), delivered one-shot and loss-counted. */
typedef enum gpib_df_event_kind {
    GPIB_DF_CLEAR = 0,   /**< DCAS entered; origin byte in `origin` */
    GPIB_DF_TRIGGER,     /**< DTAS entered */
    GPIB_DF_REMOTE_STATE /**< RL state changed; state in `rl_state` */
} gpib_df_event_kind_t;

typedef struct gpib_df_event {
    gpib_df_event_kind_t kind;
    uint8_t origin;        /**< DCL (0x14) or SDC (0x04) for CLEAR */
    gpib_rl_state_t rl_state; /**< new RL state for REMOTE_STATE */
} gpib_df_event_t;

/* --- lifecycle ----------------------------------------------------------- */

/**
 * Initialize the instance: validates configuration, assigns identity,
 * performs no protocol exchange (LIF-01). Repeated init on a live instance
 * is rejected. @return GPIB_OK, or INVALID_ARGUMENT/UNSUPPORTED_ADDRESSING/
 * RESOURCE_EXHAUSTED on refusal (nothing is captured).
 */
gpib_status_t gpib_init(gpib_context_t *ctx, const gpib_init_params_t *params);

/**
 * Explicit INITIALIZED -> RUNNING transition; no auto-start after init.
 * On a failed bounded port arm the instance stays INITIALIZED (LIF-02).
 */
gpib_status_t gpib_start(gpib_context_t *ctx);

/** Asynchronous shutdown request; idempotent in STOPPING (LIF-06). */
gpib_status_t gpib_request_shutdown(gpib_context_t *ctx);

/** Bounded owner-side advance of internal work (PROGRESS_CONTRACT). */
gpib_status_t gpib_process(gpib_context_t *ctx);

/**
 * Non-blocking teardown; BUSY_RESOURCES until the ledger is drained and the
 * port is provably detached (REQ-076, R16). Finish any active composite
 * protocol or disconnect clients and detach the API before deinit.
 */
gpib_status_t gpib_deinit(gpib_context_t *ctx);

/**
 * Emergency stop: idempotent electrical inhibit of own outputs plus latched
 * fault; never an implicit IFC/DCL; results report uncertainty (REQ-041/042,
 * RECOVERY_CONTRACT --3). Bounded, allocation-free. NOT ISR-safe: see the
 * thread/ISR contract at the top of this file -- from an ISR only
 * port->emergency_inhibit plus a port event are legal.
 */
gpib_status_t gpib_emergency_stop(gpib_context_t *ctx);

/** Fixed diagnostic snapshot; allowed in any live lifecycle state. */
gpib_status_t gpib_get_fault_snapshot(gpib_context_t *ctx,
    gpib_fault_snapshot_t *out);

/* --- operations ----------------------------------------------------------- */

/**
 * Accept a request: atomically reserves the transaction terminal record plus
 * the slot of every block offered now; rejection transfers no ownership
 * (REQ-032/033, TXN-01). Remote-addressed operations are Controller-only
 * (REQ-017). txn_out and first_block_out must be distinct.
 *
 * IEEE 488.2 section 16, Controller line ports. Zero-initialize req.
 * SEND_SETUP and SEND require listeners/listener_count. SEND and
 * SEND_DATA_BYTES take tx_data/tx_len and send_term. Only SEND_DATA_BYTES
 * permits zero bytes (NL_END or NULL). Counts exclude an appended NL.
 * WRITE and WRITE_MANY retain their original last-byte EOI policy.
 * RECEIVE_SETUP and RECEIVE use address. RECEIVE and RECEIVE_RESPONSE
 * take rx_data/rx_cap and stop_cond. The selected character alone stops
 * a character-based receive. A full buffer also stops the operation.
 * Follow a completed SETUP with the matching address-free data operation.
 * Submit one request per part. Borrowed buffers and listener lists must
 * remain valid and unchanged until completion.
 * DEVICE_CLEAR, ENABLE_LOCAL, ENABLE_REMOTE and TRIGGER take a listener
 * list or zero listeners for the unaddressed form. SET_RWLS requires a
 * list. SEND_LLO takes none. LOCAL, REMOTE, RWLS and LLO require SC.
 * See docs/IEEE488_2_16_RU.md for the sequences and examples.
 */
gpib_status_t gpib_submit(gpib_context_t *ctx, const gpib_request_t *req,
    gpib_handle_t *txn_out, gpib_handle_t *first_block_out);

/** Append one more stream block to an open transaction (TXN_OPEN row). */
gpib_status_t gpib_submit_block(gpib_context_t *ctx, gpib_handle_t txn,
    const void *data, size_t len, gpib_handle_t *block_out);

/**
 * Serial poll of one device (SPE, MTA(addr), read STB, SPD, UNT). The
 * status byte lands in gpib_result_t.stb of both records on completion;
 * the RQS bit (0x40) reflects the device's service request state.
 * Controller-only, asynchronous like every operation.
 */
gpib_status_t gpib_serial_poll(gpib_context_t *ctx, uint8_t address,
    gpib_handle_t *txn_out, gpib_handle_t *block_out);

/**
 * Device role: queue a buffer to be SENT once an external controller
 * addresses this device as talker (MTA(own) and ATN released). EOI is
 * asserted with the last byte. Queuing a buffer does not restart an
 * ongoing command or serial poll handshake. Device-role builds only.
 */
gpib_status_t gpib_device_supply(gpib_context_t *ctx, const void *data,
    size_t len, gpib_handle_t *txn_out, gpib_handle_t *block_out);

/**
 * Device role: provide a buffer to be FILLED once an external controller
 * addresses this device as listener (MLA(own) and data flows). Completes
 * on EOI or when the buffer is full. On interruption use only the
 * bytes_confirmed prefix. A new buffer starts at offset zero and
 * waits for the previous DAV cycle to end. Device-role builds only.
 */
gpib_status_t gpib_device_sink(gpib_context_t *ctx, void *buf, size_t cap,
    gpib_handle_t *txn_out, gpib_handle_t *block_out);

/**
 * Controller: pass bus control to the controller at `address`
 * (MTA(address), TCT). A transfer to another controller leaves CIC
 * (CACS -> CTRS -> CIDS). A fully addressed self (TADS) retains CIC.
 * A stop during CTRS relinquishes CIC with last_byte_uncertain set.
 * Controller-role builds only.
 */
gpib_status_t gpib_pass_control(gpib_context_t *ctx, uint8_t address,
    gpib_handle_t *txn_out, gpib_handle_t *block_out);

/**
 * Controller: the SEND COMMAND control sequence (488.2 --16.2.1) --- send an
 * arbitrary list of 7-bit ATN-true command bytes (DIO8 FALSE). This is the
 * building block for DEVICE CLEAR (DCL/SDC), TRIGGER (GET), SEND LLO and
 * any non-standard sequence. TCT outside local TADS relinquishes CIC
 * even if no recipient takes over. Any remaining command bytes are
 * skipped and the result is GPIB_TERM_PHASE_INTERRUPTED.
 */
gpib_status_t gpib_send_commands(gpib_context_t *ctx, const uint8_t *cmds,
    size_t n, gpib_handle_t *txn_out, gpib_handle_t *block_out);

/** Request ATN without sending a command byte. Line-mode CIC only,
 * in standby as an addressed listener, outside an open READ stream.
 * GPIB_OK means queued. Process and ACK both results as usual. Success
 * requires CACS after T9. A changed role at dispatch interrupts the
 * request. No fallback to asynchronous takeover. Once tcs is raised,
 * cancel/timeout retires the request but the interface finishes tcs.
 * Commands after a receive already perform this takeover automatically. */
gpib_status_t gpib_take_control_sync(gpib_context_t *ctx,
    gpib_handle_t *txn_out, gpib_handle_t *block_out);

/**
 * Controller (system controller, C2): the SEND IFC control sequence
 * (488.2 --16.2.8) --- pulse the IFC line for the T8 hold (>100 --s). All
 * talkers/listeners are unaddressed and control returns to this
 * controller. This only queues a request. Continue calling gpib_process
 * until the pulse has been driven and the T8 hold has elapsed.
 * In line mode this preempts an ongoing byte exchange (GPIB_TERM_IFC).
 */
gpib_status_t gpib_interface_clear(gpib_context_t *ctx);

/**
 * Controller (system controller, C3): ENABLE REMOTE (REN TRUE, 488.2
 * --16.2.11.2) or ENABLE LOCAL CONTROLS-all (REN FALSE, --16.2.10.2).
 * Persistent line state, not an operation; the REN stability window of
 * the REN driver group (T8) is honored by the FSM.
 */
gpib_status_t gpib_remote_enable(gpib_context_t *ctx, bool enable);

/**
 * Controller: the ALLSPOLL protocol (488.2 --17.3, mandatory) --- serial
 * poll every SR1-capable device in `addrs` with ONE armed SPE pass:
 * UNL, MLA(controller), SPE, then per address MTA(addr) + one STB read,
 * finally SPD, UNT. Results land in `results[i]` (application-owned,
 * one byte per address; RQS in bit 6). Asynchronous like every
 * operation; the address list and results are borrowed until the
 * transaction is ACKed.
 */
gpib_status_t gpib_allspoll(gpib_context_t *ctx, const uint8_t *addrs,
    size_t n, uint8_t *results, gpib_handle_t *txn_out,
    gpib_handle_t *block_out);

/**
 * Controller: the FINDRQS protocol (488.2 --17.2, optional) --- serial poll
 * the address list in order until a device answers with RQS (bit 6) set;
 * return that address and its STB. Results land in `results[i]` for the
 * addresses actually polled (unpolled entries are untouched); on success
 * `*found` receives the index into `addrs` of the requesting device, and
 * the transaction result bytes_confirmed counts the polls performed. If
 * no device requests, the action still completes; `*found` is then
 * SIZE_MAX and the transaction result status is GPIB_NOT_FOUND.
 * Call after observing SRQ. Sampling it again could miss a pulse.
 */
gpib_status_t gpib_findrqs(gpib_context_t *ctx, const uint8_t *addrs,
    size_t n, uint8_t *results, size_t *found, gpib_handle_t *txn_out,
    gpib_handle_t *block_out);

/**
 * Controller: the RESET protocol (488.2 --17.1, mandatory), three levels
 * in order: bus initialization (ENABLE REMOTE all + SEND IFC), message
 * exchange initialization (DEVICE CLEAR all = DCL), device initialization
 * (SEND "*RST<PMT>" to every supplied address). The operation is
 * queued. REN and IFC are requested only after dispatch in line mode.
 * System controller required.
 */
gpib_status_t gpib_system_reset(gpib_context_t *ctx, const uint8_t *addrs,
    size_t n, gpib_handle_t *txn_out, gpib_handle_t *block_out);

/**
 * Controller: PERFORM PARALLEL POLL (488.2 §16.15) - assert ATN and EOI
 * (IDY) for the T6 settling, then read the PPR byte from the DIO lines
 * and release. The PPR byte is returned in the transaction result's stb
 * field. Configured devices (PP1 with matching sense) drive their lines.
 */
gpib_status_t gpib_parallel_poll(gpib_context_t *ctx,
    gpib_handle_t *txn_out, gpib_handle_t *block_out);

/**
 * Controller: CONFIGURE PARALLEL POLL for one device (488.2 §16.16) -
 * address the device as listener, send PPC then PPE(sense, line).
 * The controller includes its own secondary address when configured.
 * For an LE target use gpib_send_commands with SAD after MLA(addr).
 */
gpib_status_t gpib_ppoll_configure(gpib_context_t *ctx, uint8_t addr,
    uint8_t sense, uint8_t dio_line, gpib_handle_t *txn_out,
    gpib_handle_t *block_out);

/**
 * Controller: UNCONFIGURE PARALLEL POLL (488.2 §16.17) - send PPU.
 */
gpib_status_t gpib_ppoll_unconfigure(gpib_context_t *ctx,
    gpib_handle_t *txn_out, gpib_handle_t *block_out);

/**
 * Controller: FINDLSTN (488.2 §17.6.5, optional) - per candidate
 * address: UNL + MLA(addr) with ATN, then ATN released for at least
 * 1.5 ms, then the wired-OR NDAC level is sampled: an addressed
 * listener's acceptor holds NDAC (present); nobody addressed leaves
 * every acceptor in AIDS with passive lines (absent). NO data byte is
 * ever transferred: the controller never drives DIO during the sweep,
 * so a talker with a pending response on the bus cannot collide with
 * it. Results: `results[i]` = true if a listener was found at
 * addrs[i].
 *
 * For extended discovery submit GPIB_REQ_FINDLSTN_EXT using tx_data
 * for primary bytes, tx_len for their count and rx_data for aligned
 * uint32_t masks (bit 31 primary, bits 0..30 secondary). rx_cap is bytes.
 * For RESET, ALLSPOLL and FINDRQS pass listeners/listener_count instead
 * of tx_data/tx_len for lists of gpib_address_t. Use a line port.
 */
gpib_status_t gpib_findlstn(gpib_context_t *ctx, const uint8_t *addrs,
    size_t n, bool *results, gpib_handle_t *txn_out,
    gpib_handle_t *block_out);

/**
 * Legacy low-level request: asserts rsv only. For 17.5 use the RQC
 * event and *PCB support in gpib_protocols.h. RQS alone never grants CIC.
 */
gpib_status_t gpib_request_control(gpib_context_t *ctx);

/**
 * Controller (CIC side of REQUESTCTL, poll part only): serial poll the
 * address list to find the first requester (RQS set). Returns the found
 * index in `*found`, (size_t)-1 if nobody requests; the STBs land in
 * the results buffer. BLOCKING composite: pumps the instance until the
 * internal FINDRQS completes. NO TCT is issued. txn_out/block_out are
 * not populated. To check ESR.RQC and hand off to this candidate, use
 * GPIB_REQUESTCTL in gpib_protocols.h. This helper is capped at 16.
 */
gpib_status_t gpib_requestctl_pass(gpib_context_t *ctx, const uint8_t *addrs,
    size_t n, size_t *found, gpib_handle_t *txn_out,
    gpib_handle_t *block_out);

/**
 * Local asynchronous cancel of one request; does not stop the instance
 * (LIF-05). Unknown -> NOT_FOUND, terminal -> ALREADY_TERMINAL.
 */
gpib_status_t gpib_request_cancel(gpib_context_t *ctx, gpib_handle_t txn);

/* POLICY (audit NV: DF-event overflow): the device-function event ring
 * (remote/local transitions, clear/trigger) is a DIAGNOSTIC channel.
 * Overflow latches a fault (GPIB_FAULT_DF_EVENT_LOST, visible in
 * gpib_query_status) but does NOT stop the instance: these events do
 * not affect bus correctness, and halting the protocol over a lost
 * diagnostic would trade a recoverable condition for a bus hang. The
 * APPLICATION polls the fault latch and decides.
 *
 * POLICY (audit NV: TX block boundaries): each TX block (the first via
 * submit, the rest via submit_block) is a COMPLETE message: the core
 * sends its own SEND SETUP, the bytes, and END (EOI on the last byte).
 * A submit_block therefore starts a NEW bus message, never appends to
 * the previous one; RX blocks are the opposite (one RECEIVE per
 * response message, F05 stream sessions). */

/**
 * Own-address configuration; unsupported forms are rejected without touching
 * the active configuration (ADDR-06). A device in a handshake, addressed
 * or polling returns BUSY_RESOURCES. Apply persistent changes in the owner,
 * supplying the saved value at the next gpib_init. See IEEE488_2_4_5_RU.md.
 */
gpib_status_t gpib_set_address(gpib_context_t *ctx, gpib_address_t address);

/**
 * Address-range contract shared by every submit path: primary 0..30 (31 is
 * the reserved UNL/UNT encoding), secondary 0..30 when present (SAD(31)
 * = 0x7F is not an MSA per 488.1). Pure
 * function -- safe to call before building address lists (ADDR-07).
 */
bool gpib_address_supported(const gpib_address_t *a);

/**
 * Device PP1 individual status (F04): the application-side fact sampled
 * at each parallel poll (IDY). With ist == the configured sense the
 * assigned PPR line is driven TRUE, otherwise passive false (488.1
 * Table 25). Requires pp_capable at init; PP0 -> GPIB_UNSUPPORTED.
 */
gpib_status_t gpib_pp_set_ist(gpib_context_t *ctx, bool ist);

/* --- results -------------------------------------------------------------- */

/**
 * Read a terminal result without taking ownership (peek does not return
 * buffers, REQ-065 / resource_contract --3).
 */
gpib_status_t gpib_result_peek(gpib_context_t *ctx, gpib_handle_t handle,
    gpib_result_t *out);

/**
 * Owner-side ACK: releases exactly one record. A transaction ACK never
 * touches block records or block memory (FIX-01, REQ-070).
 */
gpib_status_t gpib_result_ack(gpib_context_t *ctx, gpib_handle_t handle);

/**
 * Read-only view of a confirmed RX prefix while the block is RESULT_READY
 * and not yet ACKed (REQ-065 [P], FIX-03): peek does not return ownership;
 * after ACK the borrowed view expires while the application's own pointer
 * stays valid. TX blocks do not expose a view.
 */
gpib_status_t gpib_result_view(gpib_context_t *ctx, gpib_handle_t block,
    const uint8_t **data, size_t *len);

/**
 * Explicit recovery attempt. Allowed only in RUNNING with a provably closed
 * old action and no latched fault; STOPPING/DRAINING refuse (RECOVERY_CONTRACT
 * --3). Local policy content remains [O].
 */
gpib_status_t gpib_recover(gpib_context_t *ctx);

/**
 * Pop the oldest observed raw device command byte (DCL/SDC/GET/GTL/LLO
 * candidates), FIFO; interpretation is the application's until the
 * normative baseline (REQ-016 structural, OPEN-01/02).
 * @return GPIB_OK and the byte, or GPIB_NO_RESULT when empty.
 */
gpib_status_t gpib_poll_device_event(gpib_context_t *ctx, uint8_t *cmd_byte);

/**
 * Pop the oldest device-FUNCTION event: DCAS clear (with DCL/SDC origin),
 * DTAS trigger, or an RL remote/local state change. One-shot per accepted
 * byte / transition. Overflow sets GPIB_FAULT_DF_EVENT_LOST and
 * increments df_events_dropped. While a triggered operation runs the
 * application must consume and ignore further triggers (488.1 2.11.5).
 */
gpib_status_t gpib_poll_df_event(gpib_context_t *ctx, gpib_df_event_t *ev);

/**
 * Local request to return to local (rtl, --2.8): one-shot pulse consumed
 * by the next RL step; ignored under local lockout. Device role.
 */
gpib_status_t gpib_device_local(gpib_context_t *ctx);

/**
 * Device role: set the status byte (without B6; the core ORs the RQS bit
 * from the SR function during the serial-poll SPAS send). Use
 * gpib_4882_publish for the synchronized 488.2 status model.
 */
gpib_status_t gpib_device_set_stb(gpib_context_t *ctx, uint8_t stb);

/**
 * Device role: request/release service (rsv local message of the SR
 * function); asserts the SRQ line while the request stands and the poll
 * has not yet read us out. Selects direct 488.1 control of rsv.
 */
gpib_status_t gpib_device_service_request(gpib_context_t *ctx, bool rsv);

gpib_status_t gpib_query_status(gpib_context_t *ctx, gpib_status_info_t *out);

/* Owner only. GPIB_OK consumes the pending SRQ notification, GPIB_NO_RESULT
 * means none. Assertions coalesce. No bus I/O, no serial poll, no change
 * to srq_active. Queue GPIB_PEVT_SRQ for pulses shorter than a sample.
 * Includes protocol traffic (e.g. SETADD), not a count of devices. */
gpib_status_t gpib_take_srq(gpib_context_t *ctx);

/* --- binary trace --------------------------------------------------------- */

gpib_status_t gpib_trace_query(gpib_context_t *ctx, gpib_trace_info_t *out);

/** Copy up to @p cap records oldest-first into @p events; non-consuming. */
gpib_status_t gpib_trace_dump(gpib_context_t *ctx, gpib_trace_event_t *events,
    size_t cap, size_t *n);

#ifdef __cplusplus
}
#endif

#endif /* GPIB_H */
