/**
 * @file gpib_storage.h
 * @brief Static context layout: transaction ledger, block records,
 * action state, and all persistent sequencer/FSM state.
 *
 * The GPIB_CONTEXT_STORAGE_DEFINE macro creates a correctly-sized
 * static storage object for placement-new initialization. The storage
 * fingerprint validates that the caller and the library agree on the
 * compiled configuration.
 */
#ifndef GPIB_STORAGE_H
#define GPIB_STORAGE_H

/* Compile-time typed storage header ([P], configuration.md --7). It reveals
 * the context representation to the placement site, while the regular API in
 * gpib.h stays opaque. Not part of the stable source API (OPEN-05/26).
 *
 * Rationale: a plain _Alignas'd byte array cast to a struct pointer does not
 * create an object of the effective struct type under C11, so the placement
 * site uses this typed storage object instead.
 *
 * Include this header exactly at the place that owns the instance memory. */

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include "gpib/gpib_cfg.h"
#include "gpib/gpib_diag.h"
#include "gpib/gpib_port.h"
#include "gpib/gpib_proto.h"
#include "gpib/gpib_types.h"

enum {
    /* MTA + SAD + UNL + listener pairs + selected command, or
     * SPD + MTA + SAD + UNL + listener pairs after an interrupted poll. */
    GPIB_SETUP_BYTES = GPIB_CFG_MAX_LISTENERS < 2
                           ? 6 : 4 + 2 * GPIB_CFG_MAX_LISTENERS
};

/* Layout fingerprint: detects storage compiled with a different profile than
 * the core library (configuration.md --7 [D]). Multiplicative hash over all
 * layout-affecting knobs. Bump the seed on storage layout changes,
 * including changes that do not alter sizeof(struct gpib_context). */
#define GPIB_STORAGE_FINGERPRINT \
    (0x4750494Du ^ ((uint32_t)GPIB_CFG_MESSAGE_BYTES * 0x7F4A7C15u) ^ \
     ((uint32_t)GPIB_CFG_ERROR_DEPTH * 0x27D4EB2Du) ^ ((uint32_t)GPIB_CFG_SCPI_QUERIES << 30) ^ \
     ((uint32_t)(GPIB_CFG_DIAG_LEVEL) * 0x85EBCA69u) ^ ((uint32_t)(GPIB_CFG_ROLE) * 0x9E3779B9u) ^ \
     ((uint32_t)(GPIB_CFG_MAX_OPERATIONS) * 0x85EBCA6Bu) ^ \
     ((uint32_t)(GPIB_CFG_MAX_BLOCKS) * 0xC2B2AE35u) ^ \
     ((uint32_t)(GPIB_CFG_TRACE_EVENTS) * 0x27D4EB2Fu) ^ \
     ((uint32_t)(GPIB_CFG_DEVICE_EVENTS) * 0x165667B1u) ^ \
     ((uint32_t)(GPIB_CFG_MAX_CMDS) * 0x9E3779B1u) ^ \
     ((uint32_t)(GPIB_CFG_MAX_LISTENERS) * 0x85EBCA6Du) ^ \
     ((uint32_t)(GPIB_CFG_DF_EVENTS) * 0x27D4EB31u) ^ \
     ((uint32_t)(GPIB_CFG_PROCESS_BUDGET) * 0x165667B5u) ^ \
     0x54584E03u ^ /* transaction layout revision */ \
     ((uint32_t)sizeof(struct gpib_context)))

typedef enum gpib_txn_state {
    TXN_UNRESERVED = 0,
    TXN_RESERVED,
    TXN_OPEN,
    TXN_FINISHING,
    TXN_RESULT_READY,
    TXN_RECORD_RELEASED /* slot reusable; generation already bumped */
} gpib_txn_state_t;

typedef enum gpib_block_state {
    BLOCK_APP_OWNED = 0, /* free slot */
    BLOCK_CORE_QUEUED,
    BLOCK_EXECUTOR_IN_USE,
    BLOCK_WAIT_QUIESCENCE,
    BLOCK_ACCOUNTABLE,
    BLOCK_RESULT_READY
} gpib_block_state_t;

typedef struct gpib_txn_record {
    gpib_txn_state_t state;
    uint32_t generation; /* H6: 32-bit, bumped on ACK */
    gpib_request_kind_t kind;
    /* R17-01: FIFO order survives block slot reuse and sequence wrap. */
    uint32_t next_block_seq;
    uint64_t deadline_us; /* absolute logical deadline, 0 = none */
    size_t block_count;
    size_t blocks_terminal;
    size_t stream_bytes; /* cross-block confirmed byte accumulation */
    gpib_address_t address;
    bool retired; /* R17-02: generation exhausted; slot retired */

    /* Tagged by kind while OPEN/FINISHING. Only the ledger switches to
     * result, after all blocks are terminal. Block views never point here. */
    union {
        struct { /* WRITE_MANY and section 16 listener / send requests */
            const gpib_address_t *listeners; /* borrowed */
            size_t count;
            uint8_t term;
        } multi;
        struct { /* READ / RECEIVE / RECEIVE_RESPONSE / DEV_RX */
            size_t limit; /* READ target, zero means no length target */
            uint8_t stop_cond;
            uint8_t stop_dab;
        } rx;
        struct { /* CMDS: the caller's command list can be stack-local */
            size_t len;
            uint8_t bytes[GPIB_CFG_MAX_CMDS];
        } cmd;
        struct { /* ALLSPOLL / FINDRQS */
            const uint8_t *addrs;
            size_t count;
            size_t index;
            uint8_t *results;
            const gpib_address_t *extended;
            size_t *find_out;
        } poll;
        struct { /* RESET: list and message are live together */
            const uint8_t *addrs;
            size_t count;
            size_t index;
            const gpib_address_t *extended;
        } reset;
        struct { /* FINDLSTN */
            const uint8_t *addrs;
            void *results; /* bool[] or uint32_t[] */
            uint8_t mode, sad;
            size_t count;
            size_t index;
        } probe;
        uint8_t poll_byte; /* SPOLL STB or PPOLL PPR */
        gpib_result_t result; /* TXN_RESULT_READY through transaction ACK */
    };
} gpib_txn_record_t;

/* Private representation. Only gpib_result_peek expands the byte codes
 * to public enums. The block owns the actual poll byte through its ACK. */
typedef struct gpib_block_result {
    size_t bytes_confirmed;
    uint8_t status;    /* gpib_status_t */
    uint8_t reason;    /* gpib_term_reason_t */
    uint8_t end_cause; /* gpib_end_cause_t */
    bool last_byte_uncertain;
} gpib_block_result_t;

typedef struct gpib_block_record {
    /* Independent identities: an old block may outlive its transaction. */
    uint32_t generation;
    uint32_t txn_generation;
    const uint8_t *data; /* RX view is valid until this block's ACK */
    uint16_t txn_slot;
    uint8_t state; /* gpib_block_state_t */
    bool is_rx;
    bool quarantined; /* pinned after loss of mandatory history */
    bool retired;     /* exhausted generation, never reused */
    uint8_t internal_payload; /* SPOLL/PPOLL byte, zero for other results */

    /* QUEUED: FIFO tag and capacity. The executor snapshots the length.
     * Only after quiescence (or cancellation before dispatch) may a
     * terminal result replace the queue metadata. */
    union {
        struct {
            size_t len;
            uint32_t txn_seq;
        } queued;
        gpib_block_result_t result; /* read only in BLOCK_RESULT_READY */
    };
} gpib_block_record_t;

/* Mailbox host model (MAILBOX_IRQ_CONTRACT --2): exactly one action slot per
 * instance, at most one ACTIVE. Descriptor fields are immutable after
 * publish. */
struct gpib_action {
    uint8_t state; /* gpib_action_state_t */
    uint8_t kind;  /* gpib_action_kind_t */
    uint16_t generation; /* bumped per publish, starts at 1. DELIBERATELY
                          * 16-bit (N12-01 audit): it pairs with the
                          * 16-bit port event tag (F20 port contract);
                          * the HANDLE/ledger identity path is the full
                          * 32-bit generation. */
    uint16_t block_slot;
    uint32_t block_generation; /* H6 */
    uint16_t txn_slot;
    const uint8_t *data;
    size_t len;      /* buffer capacity */
    size_t limit;    /* completion target (per-block) */
    size_t committed;
    uint64_t deadline_us; /* copied from the transaction descriptor */
    uint8_t stop_cause; /* gpib_term_reason_t latch on the action */
    bool eoi_terminated; /* RX stream ended by EOI, not by length */
    bool char_terminated; /* RX ended by the 16.2.6 stop character */
    bool last_byte_uncertain; /* REQ-040: in-flight byte at interruption */
    bool command_valid;
    uint8_t command_byte; /* ATN command byte, never part of RX payload */
};

struct gpib_context {
    uint32_t storage_fingerprint; /* stamped by GPIB_CONTEXT_STORAGE_DEFINE */
    gpib_lifecycle_t lifecycle;
    bool fault_latched;   /* independent latched flag, not a lifecycle value */
    gpib_fault_code_t fault_code;
    uint64_t first_fault_us;
    uint64_t last_update_us;
    gpib_busy_reason_t last_busy_reason;
    uint64_t epoch;       /* identity from the external epoch manager (R14) */
    bool system_controller;
    gpib_address_t own_address;
    const struct gpib_port *port;
    struct gpib_4882 *device_module; /* optional integrated Module E endpoint */
    /* Instance stop latch: monotonic level, cause, optional target txn.
     * txn_slot == 0xFFFF means "instance-global" (shutdown/IFC/emergency). */
    struct {
        bool active;
        uint8_t cause; /* gpib_term_reason_t */
        uint16_t txn_slot;
    } stop_request;
    struct gpib_action action;
    uint64_t srq_events;
    uint64_t dropped_stale_events;
    size_t quarantined_blocks;
    /* Line-level protocol engine state (active when the port provides the
     * line slice). Sequencer: IDLE -> CMD (ATN phase, address/command
     * bytes via SH as CACS) -> DATA_TX (SH as TACS) / DATA_RX (AH) ->
     * LISTEN_CMDS (external ATN stole the bus: capture command bytes). */
    struct {
        bool protocol_busy; /* caller-owned composite controls submission */
        uint8_t seq;      /* gpib_lseq_t */
        bool ctrl_tct_pulse;   /* TCT accepted this step (receiver side) */
        bool send_tct;         /* controller is sending TCT (sender side) */
        bool ifc_rose; /* do not expire T8 on the snapshot before this edge */
        bool srq_pending; /* sticky assertion from snapshot or IRQ */
        bool empty_wait;  /* qualifying passive handshake lines in SDYS */
        bool poll_cleanup; /* controller SPE offered, SPD not yet accepted */
        gpib_sh_t sh;
        gpib_ah_t ah;
        gpib_addr_engine_t addr;
        gpib_talker_t tk;   /* device role: talker FSM (own address) */
        gpib_listener_t ln; /* device role: listener FSM (own address) */
        gpib_controller_t ctrl; /* controller function groups */
        /* SEND with controller SAD and all listener SADs, or SPOLL
         * with both SADs (six bytes), or a raw command stream. */
        uint8_t cmds[GPIB_CFG_MAX_CMDS < GPIB_SETUP_BYTES
                         ? GPIB_SETUP_BYTES : GPIB_CFG_MAX_CMDS];
        size_t n_cmds;
        size_t cmd_pos;
        uint8_t post[4];  /* command epilogue (serial poll: SPD, UNT) */
        size_t n_post;
        size_t post_pos;
        size_t tx_pos;    /* next data byte index within the action */
        size_t rx_captured;
        bool rx_eoi;
        uint8_t rx_holdoff; /* mandatory !rdy rounds after a capture */
        bool stop_char_hit; /* the 16.2.6 stop-character was received */
        bool we_drive_atn;
        bool srq_seen;    /* last observed SRQ line level */
        uint8_t last_cmd;
        bool last_cmd_valid;
        /* System controller line state (C2/C3): merged INTO every line
         * drive of the sequencer --- never driven as a standalone request
         * (that would clobber DAV/ATN of an active transfer). */
    bool sc_ifc;
    bool sc_ifc_last; /* IFC value sent by the most recent drive call */
    bool rx_stop_hold; /* F13: a completed RECEIVE holds NRFD/NDAC TRUE
                        * (488.2 16.2.6 stop state) until the next
                        * control sequence; materialized by poll_idle. */
    bool rx_session_open; /* F05: an OPEN READ stream between blocks --
                           * block boundary is NOT stream end: the
                           * addressing stays latched, the acceptor holds
                           * NRFD (backpressure), and the next block
                           * resumes DATA_RX with NO new prologue. */
    uint16_t rx_session_slot; /* C5: the session belongs to EXACTLY this
                               * transaction (slot + generation): another
                               * READ (or a cancelled one) must never
                               * resume a stranger's stream. */
    uint32_t rx_session_gen; /* N12-01: MUST match the 32-bit txn
                              * generation width -- a 16-bit copy used
                              * to truncate past 65 535 and the
                              * scheduler disowned its own stream
                              * (permanent stall, rev12 probe). */
    bool pp_drove_dio; /* device PP1 (F04): WE own the DIO drivers this
                        * round for the PPR answer -- release when the
                        * PPAS window closes. */
    bool tcs_guard_invalid; /* restart T10/T7 on the next valid sample */
    bool tcs; /* local synchronous take-control request, CSBS through CSWS */
    bool sample_valid; /* fresh line sample for SETADD */
    uint64_t probe_settle_deadline; /* FINDLSTN 17.6.5: end of the
                                     * >= 1.5 ms ATN-false window */
    bool sc_ren;
    bool last_nrfd, last_ndac; /* preserve our own drive for REN-only requests */
    bool cic_once; /* has EVER held CIC (power-on IFC or TCT) */
    uint32_t idy_rounds; /* AUD-14 runaway cap (time is the real bound) */
    /* IDY and an SH byte cannot be active simultaneously. */
    union {
        uint64_t idy_start_us; /* physical IDY start, T6 */
        uint64_t empty_since_us;
    };
    } line;
/* Device service-event ring: raw command bytes, oldest-dropped policy
  * with a loss counter; interpretation is the application's until the
     * normative baseline arrives (REQ-016, OPEN-01/02). */
    uint8_t dev_evt[GPIB_CFG_DEVICE_EVENTS];
    size_t dev_evt_head;
    size_t dev_evt_count;
    uint64_t dev_evt_dropped;
    /* Device-function events (DCAS/DTAS/RL) and the rtl pulse. */
    struct {
        uint8_t kind;       /* gpib_df_event_kind_t */
        uint8_t origin;
        uint8_t rl_state;   /* gpib_rl_state_t */
    } df_evt[GPIB_CFG_DF_EVENTS];
    size_t df_evt_head;
    size_t df_evt_count;
    uint64_t df_evt_dropped;
    bool rtl_pulse;
    gpib_rl_t rl;
    gpib_dc_t dc;
    gpib_dt_t dt;
    /* Device SR/STB: serial-poll answer bytes and the service request. */
    gpib_sr_t sr;
    uint8_t device_stb; /* STB without B6; core ORs RQS during SPAS */
    bool device_rsv;
    /* Set-rsv synchronizer (488.2 Fig. 11-5). DIRECT keeps the raw
     * 488.1 interface independent of the optional status module. */
    uint8_t sr_mode;
    /* Device PP1 (488.1 2.9): the parallel poll responder of THIS core
     * (F04) -- configured remotely via PPC/PPE, answering on IDY. */
    gpib_pp_t pp;
    bool pp_ist; /* individual status: application-owned input */
    /* R6-04: the requestctl_pass composite stages FINDRQS poll results
     * HERE, not on the caller's stack -- a wedged port may keep the
     * action running past the composite's return, and instance memory
     * (unlike a dead frame) stays valid for that entire lifetime. */
    uint8_t requestctl_results[16];
    bool spas_tx_active; /* one STB send in flight (dev_wait SPAS path) */
    /* System controller line requests (C2/C3): IFC pulse timing uses the
     * T8 hold of the ctrl FSM IFENG group; REN persists until changed. */
    bool ifc_request;
    bool ren_request;
    /* Scratch drive request of the line sequencer (avoids shadowing). */
    gpib_line_drive_t req;
    gpib_txn_record_t txn[GPIB_CFG_MAX_OPERATIONS];
    gpib_block_record_t block[GPIB_CFG_MAX_BLOCKS];
#if GPIB_CFG_TRACE_EVENTS > 0
    /* Binary trace ring (errors_and_diagnostics --5): oldest records are
     * dropped on overflow and counted, never coalesced or reordered. */
    /* Keep the public dump format. Separate the fields by alignment so
     * each entry costs 18 bytes before padding at the array boundaries.
     * The owner publishes all three parts before advancing trace_head. */
    struct {
        uint64_t ts_us[GPIB_CFG_TRACE_EVENTS];
        uint32_t c[GPIB_CFG_TRACE_EVENTS];
        struct {
            uint16_t kind;
            uint16_t a;
            uint16_t b;
        } tag[GPIB_CFG_TRACE_EVENTS];
    } trace;
    size_t trace_head;   /* next write position */
    size_t trace_count;  /* valid records in the ring */
    uint64_t trace_dropped;
    uint32_t diag_exclude;
    bool diag_sample_failed;
    struct {
        gpib_diag_report_t first;
        uint64_t sample_us, process_us, process_gap_us, progress_us;
        uint32_t serial;
        uint8_t lines, drive, dio;
        bool sampled, processed;
#if GPIB_CFG_DIAG_LEVEL >= 2
        uint64_t threshold;
        size_t committed, cmd, post;
        uint8_t phase, sh, ah, ctrl, action_state;
        bool stalled;
#endif
#if GPIB_CFG_DIAG_LEVEL >= 3
        uint64_t since[GPIB_FSM_COUNT];
        uint8_t current[GPIB_FSM_COUNT], previous[GPIB_FSM_COUNT], why[GPIB_FSM_COUNT];
#endif
    } monitor;
#if GPIB_CFG_DIAG_LEVEL >= 2
    struct {
        gpib_diag_counts_t counts;
        uint64_t txn_since[GPIB_CFG_MAX_OPERATIONS], block_since[GPIB_CFG_MAX_BLOCKS];
        uint64_t mailbox_since, detach_since;
        /* Descriptor unions no longer exist at RESULT_READY. Retain only
         * address ranges (never payloads) until the corresponding ACK. */
        struct gpib_diag_range {
            uintptr_t address;
            size_t length;
        } refs[GPIB_CFG_MAX_OPERATIONS][3];
        size_t capacity[GPIB_CFG_MAX_BLOCKS];
        uint8_t request[GPIB_CFG_MAX_BLOCKS], mailbox;
        bool txn_warn[GPIB_CFG_MAX_OPERATIONS], block_warn[GPIB_CFG_MAX_BLOCKS];
        bool mailbox_warn, detach_pending, detach_warn;
    } resources;
#endif
#if GPIB_CFG_DIAG_LEVEL >= 3
    bool diag_fsm_valid;
    uint64_t diag_fsm;
#endif
#if GPIB_CFG_DIAG_LEVEL >= 4
    bool diag_bus_valid;
    uint16_t diag_bus;
#endif
#endif
};

/* Define static storage for one core instance at the placement site. */
#define GPIB_CONTEXT_STORAGE_DEFINE(name) \
    static struct gpib_context name = { .storage_fingerprint = GPIB_STORAGE_FINGERPRINT }

#endif /* GPIB_STORAGE_H */
