/* Project settings. Edit this file or pass -D overrides to ALL translation
 * units. Clean rebuild after changes. Keep the two selectors symbolic. */
#ifndef GPIB_CONFIG_H
#define GPIB_CONFIG_H

#define GPIB_ROLE_CONTROLLER 0
#define GPIB_ROLE_DEVICE     1
#define GPIB_PROFILE_STANDARD  1
#define GPIB_PROFILE_COMPACT   2
#define GPIB_PROFILE_H743      3

/* 1. Select the compiled role and memory profile here. System Controller
 * and the primary/secondary address remain runtime gpib_init parameters. */
#ifndef GPIB_CFG_ROLE
#define GPIB_CFG_ROLE GPIB_ROLE_CONTROLLER
#endif
#ifndef GPIB_CFG_PROFILE
#define GPIB_CFG_PROFILE GPIB_PROFILE_STANDARD
#endif
#if GPIB_CFG_ROLE != GPIB_ROLE_CONTROLLER && GPIB_CFG_ROLE != GPIB_ROLE_DEVICE
#error "Unknown GPIB role"
#endif

/* 2. Profile defaults: diagnostics, trace entries, bytes per message,
 * error FIFO slots. COMPACT keeps the controller pool sizes unchanged. */
#if GPIB_CFG_PROFILE == GPIB_PROFILE_STANDARD
#define GPIB_DEFAULT_LEVEL 2
#define GPIB_DEFAULT_TRACE 32
#define GPIB_DEFAULT_MESSAGE 1024u
#define GPIB_DEFAULT_ERRORS 8
#elif GPIB_CFG_PROFILE == GPIB_PROFILE_COMPACT
#define GPIB_DEFAULT_LEVEL 0
#define GPIB_DEFAULT_TRACE 8
#define GPIB_DEFAULT_MESSAGE 1024u
#define GPIB_DEFAULT_ERRORS 4
#elif GPIB_CFG_PROFILE == GPIB_PROFILE_H743
#define GPIB_DEFAULT_LEVEL 3
#define GPIB_DEFAULT_TRACE 8192
#define GPIB_DEFAULT_MESSAGE 16384u
#define GPIB_DEFAULT_ERRORS 32
#else
#error "Unknown GPIB profile"
#endif

/* Controller application API. Pool storage belongs to gpib_api_t only.
 * Zero disables the layer. DEVICE always omits it, including matrix builds. */
#ifndef GPIB_CFG_API
#define GPIB_CFG_API (GPIB_CFG_PROFILE != GPIB_PROFILE_COMPACT)
#endif
#if GPIB_CFG_API != 0 && GPIB_CFG_API != 1
#error "GPIB_CFG_API must be 0 or 1"
#endif
#define GPIB_API_ENABLED (GPIB_CFG_API && GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER)
#if GPIB_API_ENABLED
#ifndef GPIB_CFG_API_CLIENTS
#define GPIB_CFG_API_CLIENTS (GPIB_CFG_PROFILE == GPIB_PROFILE_H743 ? 8 : 2)
#endif
#ifndef GPIB_CFG_API_SESSIONS
#define GPIB_CFG_API_SESSIONS (GPIB_CFG_PROFILE == GPIB_PROFILE_H743 ? 32 : 4)
#endif
#ifndef GPIB_CFG_API_REQUESTS
#define GPIB_CFG_API_REQUESTS (GPIB_CFG_PROFILE == GPIB_PROFILE_H743 ? 64 : 8)
#endif
#ifndef GPIB_CFG_API_EVENTS
#define GPIB_CFG_API_EVENTS 8 /* per client */
#endif
#ifndef GPIB_CFG_API_DATA_BYTES
#define GPIB_CFG_API_DATA_BYTES (GPIB_CFG_PROFILE == GPIB_PROFILE_H743 ? 1024 : 256)
#endif
#if GPIB_CFG_API_CLIENTS < 1 || GPIB_CFG_API_CLIENTS > 255 || \
    GPIB_CFG_API_SESSIONS < 1 || GPIB_CFG_API_SESSIONS > 255 || \
    GPIB_CFG_API_REQUESTS < 1 || GPIB_CFG_API_REQUESTS > 255 || \
    GPIB_CFG_API_EVENTS < 1 || GPIB_CFG_API_EVENTS > 255 || \
    GPIB_CFG_API_DATA_BYTES < 1 || GPIB_CFG_API_DATA_BYTES > 65535
#error "API pool capacities must be 1..255 and buffer size 1..65535"
#endif
#endif

/* 3. Module E. Optional SCPI query surface is independent of logging. */
#ifndef GPIB_CFG_SCPI_QUERIES
#define GPIB_CFG_SCPI_QUERIES 0
#endif
#ifndef GPIB_CFG_ERROR_DEPTH
#define GPIB_CFG_ERROR_DEPTH GPIB_DEFAULT_ERRORS
#endif
#if GPIB_CFG_SCPI_QUERIES != 0 && GPIB_CFG_SCPI_QUERIES != 1
#error "GPIB_CFG_SCPI_QUERIES must be 0 or 1"
#endif
#if GPIB_CFG_ERROR_DEPTH < 1 || GPIB_CFG_ERROR_DEPTH > 255
#error "GPIB_CFG_ERROR_DEPTH must be in 1..255"
#endif
#ifdef GPIB_CFG_4882_4K
#if defined(GPIB_CFG_MESSAGE_BYTES) && GPIB_CFG_MESSAGE_BYTES != 4096
#error "Conflicting message sizes"
#endif
#ifndef GPIB_CFG_MESSAGE_BYTES
#define GPIB_CFG_MESSAGE_BYTES 4096u
#endif
#endif
#ifndef GPIB_CFG_MESSAGE_BYTES
#define GPIB_CFG_MESSAGE_BYTES GPIB_DEFAULT_MESSAGE
#endif
#if GPIB_CFG_MESSAGE_BYTES < 1024 || GPIB_CFG_MESSAGE_BYTES > 65534
#error "Message size must be in 1024..65534 (resume_at needs one extra position)"
#endif
#define GPIB_4882_BUFFER_SIZE GPIB_CFG_MESSAGE_BYTES
#define GPIB_4882_INPUT_LIMIT GPIB_4882_BUFFER_SIZE

/* 4. Pools, queues, diagnostics and timing overrides. */
/* Transaction terminal records and block ledger slots. Exhaustion rejects
 * new work non-blockingly without taking ownership (REQ-034). */
#ifndef GPIB_CFG_MAX_OPERATIONS
#define GPIB_CFG_MAX_OPERATIONS 4
#endif

#ifndef GPIB_CFG_MAX_BLOCKS
#define GPIB_CFG_MAX_BLOCKS 8
#endif

/* Bounded work per gpib_process call: executor steps (B_work of
 * PROGRESS_CONTRACT --3; numeric policy [O]). */
#ifndef GPIB_CFG_PROCESS_BUDGET
#define GPIB_CFG_PROCESS_BUDGET 8
#endif

/* Maximum listeners per WRITE_MANY prologue and maximum ATN command bytes
 * per SEND COMMAND: operations exceeding these are REJECTED before any
 * side effect (never silently truncated). The sequencer prologue buffer
 * is sized accordingly (12 >= 1 UNL + 10 MLA + 1 MTA). */
#ifndef GPIB_CFG_MAX_LISTENERS
#define GPIB_CFG_MAX_LISTENERS 10
#endif
#ifndef GPIB_CFG_MAX_CMDS
#define GPIB_CFG_MAX_CMDS 12
#endif

/* Binary trace ring capacity (REQ-055/058); 0 disables tracing at compile
 * time. Overflow drops the OLDEST records and counts them. */
/* Levels 0 off, 1 errors, 2 basic, 3 FSM, 4 lines, 5 include DIO. */
#ifndef GPIB_CFG_DIAG_LEVEL
#define GPIB_CFG_DIAG_LEVEL GPIB_DEFAULT_LEVEL
#endif
#if GPIB_CFG_DIAG_LEVEL < 0 || GPIB_CFG_DIAG_LEVEL > 5
#error "GPIB_CFG_DIAG_LEVEL must be in 0..5"
#endif
#if GPIB_CFG_DIAG_LEVEL == 0
#undef GPIB_CFG_TRACE_EVENTS
#define GPIB_CFG_TRACE_EVENTS 0
#endif
#ifndef GPIB_CFG_TRACE_EVENTS
#define GPIB_CFG_TRACE_EVENTS GPIB_DEFAULT_TRACE
#endif
#if GPIB_CFG_TRACE_EVENTS < 0 || GPIB_CFG_TRACE_EVENTS > 65535
#error "Trace capacity must be in 0..65535"
#elif GPIB_CFG_TRACE_EVENTS == 0
#undef GPIB_CFG_DIAG_LEVEL
#define GPIB_CFG_DIAG_LEVEL 0
#endif

/* Advisory only. 0 disables the warning, never the transaction deadline. */
#ifndef GPIB_CFG_ACK_WARN_US
#define GPIB_CFG_ACK_WARN_US 1000000u
#endif
#ifndef GPIB_CFG_QUEUE_WARN_US
#define GPIB_CFG_QUEUE_WARN_US 100000u
#endif
#ifndef GPIB_CFG_MAILBOX_WARN_US
#define GPIB_CFG_MAILBOX_WARN_US 10000u
#endif

#ifndef GPIB_CFG_STALL_US
#define GPIB_CFG_STALL_US 10000u
#endif

/* Device service-event ring: raw observed command bytes (DCL/SDC/GET/GTL/
 * LLO candidates) surfaced to the application, unclassified until the
 * normative baseline (OPEN-01/02). */
#ifndef GPIB_CFG_DEVICE_EVENTS
#define GPIB_CFG_DEVICE_EVENTS 4
#endif

#ifndef GPIB_CFG_DF_EVENTS
#define GPIB_CFG_DF_EVENTS 8
#endif
#if GPIB_CFG_MAX_OPERATIONS < 1 || GPIB_CFG_MAX_OPERATIONS > 65535 || \
    GPIB_CFG_MAX_BLOCKS < 1 || GPIB_CFG_MAX_BLOCKS > 65535
#error "Ledger capacity must fit a nonempty 16-bit slot pool"
#endif
#if GPIB_CFG_DEVICE_EVENTS < 1 || GPIB_CFG_DF_EVENTS < 1 || GPIB_CFG_PROCESS_BUDGET < 1
#error "Event queues and process budget must be positive"
#endif

/* IEEE 488.1-1987 3.8, Table 39. With floor(time / 1 us), N elapsed
 * ticks guarantee more than N-1 us. Use the general 2 us T1 and T6
 * limits. Faster three-state profiles require separate qualification. */
#ifndef GPIB_CFG_T1_SOURCE_US
#define GPIB_CFG_T1_SOURCE_US 3u
#endif
#if GPIB_CFG_T1_SOURCE_US < 3 || GPIB_CFG_T1_SOURCE_US > 0xffffffffu
#error "T1 requires 3..UINT32_MAX ticks on a 1 us clock"
#endif
/* Legacy FINDLSTN knob retained for source compatibility. FINDLSTN
 * samples NDAC without a DAB. It does not use this interval. */
#ifndef GPIB_CFG_PROBE_TIMEOUT_US
#define GPIB_CFG_PROBE_TIMEOUT_US 50u
#endif
/* Section 15.2(6) implementation policy, not an IEEE timing constant.
 * Require both handshake lines passive across this window before DAV.
 * A slow listener holding either line is handled by deadline_us instead. */
#ifndef GPIB_CFG_NO_ACCEPTOR_US
#define GPIB_CFG_NO_ACCEPTOR_US 50u
#endif
#if GPIB_CFG_NO_ACCEPTOR_US < 1 || GPIB_CFG_NO_ACCEPTOR_US > 0xffffffffu
#error "NO_ACCEPTOR requires 1..UINT32_MAX ticks on a 1 us clock"
#endif
/* PARALLEL POLL IDY settle (T6): a TIME bound per Table 39 (>= 2 us),
 * measured from the physical IDY start on the port clock (AUD-14). A
 * second core instance sharing the bus gets a real processing slice
 * inside the window; a frozen clock stalls the poll instead of
 * fabricating a result. */
#ifndef GPIB_CFG_T6_SETTLE_US
#define GPIB_CFG_T6_SETTLE_US 12u
#endif
#if GPIB_CFG_T6_SETTLE_US < 3 || GPIB_CFG_T6_SETTLE_US > 0xffffffffu
#error "T6 requires 3..UINT32_MAX ticks on a 1 us clock"
#endif
/* IFC pulse length and REN low-time (T8 family): the standard demands
 * STRICTLY MORE than 100 us (488.1 3.8 / 488.2 16.2.11, NAT4882 sre),
 * so require 101 ticks or more. A port with oscillator tolerance or
 * additional output latency should increase this margin.
 * The initial REN interval starts at gpib_start. A port must ensure
 * REN is physically released by then or extend the interval itself. */
#ifndef GPIB_CFG_T8_STRICT_US
#define GPIB_CFG_T8_STRICT_US 101u
#endif
#if GPIB_CFG_T8_STRICT_US <= 100 || GPIB_CFG_T8_STRICT_US > 0xffffffffu
#error "T8 requires 101..UINT32_MAX ticks on a 1 us clock"
#endif

/* FINDLSTN settle window (488.2 17.6.5): with ATN FALSE the controller
 * waits at least 1.5 ms before sampling NDAC. Simulated microseconds
 * (one bus round = one us in the host model); real ports re-anchor to
 * their own clock. Compile-time conformant floor (rev14 T14-02): a
 * build with a shorter window is NOT a 488.2 FINDLSTN -- refuse it
 * unless this guard is deliberately edited for a mutation lab. */
#ifndef GPIB_CFG_FINDLSTN_SETTLE_US
#define GPIB_CFG_FINDLSTN_SETTLE_US 1500u
#endif
#if GPIB_CFG_FINDLSTN_SETTLE_US < 1500u
#error "GPIB_CFG_FINDLSTN_SETTLE_US < 1500 us violates 488.2 17.6.5"
#endif

#endif /* GPIB_CONFIG_H */
