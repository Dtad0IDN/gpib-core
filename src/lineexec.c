/**
 * @file lineexec.c
 * @brief Line-level sequencer: CMD/DATA_TX/DATA_RX/EPILOGUE/POLL_ADDR/PPOLL_IDY/FINDLSTN_PROBE phases, the drive composer, external IFC reset, device PP1 integration.
 */
#include <string.h>

#include "gpib_internal.h"

/* Line-level engine: the core's real byte executor for line-capable ports
 * (MAILBOX/executor contracts on top of the SH/AH/decoder modules from
 * gpib_proto.h). One step = one bounded bus exchange:
 *   read snapshot -> step FSMs -> apply drive requests.
 * The mailbox action layer (PUBLISHED/ACTIVE/QUIESCED/accounting) is kept;
 * only the byte transport changes (byte-pump transfer() vs SH/AH on lines).
 *
 * Controller sequencing ([P] pending the full C-function tables):
 *   CMD phase:  ATN asserted by us, command prologue via SH as CACS
 *               (UNL, MLA targets / MTA source).
 *   DATA_TX:    ATN released, data bytes via SH as TACS, EOI on last byte.
 *   DATA_RX:    ATN released, bytes via AH with our own lads; EOI ends the
 *               stream (end cause EOI), block length ends the block
 *               (end cause LENGTH; stream logic continues).
 *   LISTEN_CMDS: an external controller stole the bus (ATN we do not
 *               drive): keep handshaking command bytes via AH and route
 *               them to the device service channel; the interrupted data
 *               action has already been terminalized with the confirmed
 *               prefix (P1 YIELD semantics). */


#define LNX_T3_US 1u   /* implementation dependent, > 0 */
/* Listener capacity is the published config knob: the submit layer
 * rejects larger lists, so the sequencer never truncates. */
#if GPIB_CFG_MAX_LISTENERS < 1
#error "GPIB_CFG_MAX_LISTENERS must be at least 1"
#endif
#if GPIB_CFG_MAX_CMDS < 1
#error "GPIB_CFG_MAX_CMDS must be at least 1"
#endif

bool gpib_line_mode(const struct gpib_context *ctx) {
    return ctx->port != NULL && ctx->port->read_lines != NULL;
}

/* Reset the source handshake for a fresh byte sequence with the Annex B
 * empty-bus error check armed. Every sequencer phase MUST go through
 * this: a bare gpib_sh_init() leaves the guard off and the empty-bus
 * probe/handshake silently misjudges an absent acceptor. */
static void sh_reset(struct gpib_context *ctx) {
    ctx->line.empty_wait = false;
    gpib_sh_init(&ctx->line.sh);
    ctx->line.sh.require_dac_low = true;
    MON_EDGE(ctx, SH, line.sh.state, GPIB_WHY_RESET);
}

static void reset_ah(struct gpib_context *ctx) {
    gpib_ah_init(&ctx->line.ah);
    MON_EDGE(ctx, AH, line.ah.state, GPIB_WHY_RESET);
}

static void reset_ifc_handshake(struct gpib_context *ctx) {
    ctx->line.poll_cleanup = false;
    ctx->line.empty_wait = false;
    gpib_sh_init(&ctx->line.sh);
    ctx->line.sh.require_dac_low = true;
    gpib_ah_init(&ctx->line.ah);
    MON_EDGE(ctx, SH, line.sh.state, GPIB_WHY_IFC);
    MON_EDGE(ctx, AH, line.ah.state, GPIB_WHY_IFC);
}

/* R7-01: THE drive composer. Every port->drive() from this sequencer
 * flows through here: the persistent SC lines (REN level, the IFC pulse
 * window) are merged into EVERY request -- an exchange-scoped release
 * (phase boundary, stop-state, cancel) must never electrically drop
 * them, or a real port translates the one-round glitch into a physical
 * REN edge and devices fall REMOTE->LOCAL. Electrical release of ALL
 * outputs belongs to the PORT layer only (emergency_inhibit /
 * safe_detached), never to an exchange-scoped drive. */
/**
 * @brief The single drive composer: merges persistent SC lines into every request.
 * @param ctx Instance context.
 * @param req Line drive request (modified in place).
 * @note R7-01: every sequencer drive MUST flow through here;
 *       REN/IFC/SRQ persist across exchange-scoped releases.
 */
void gpib_lineexec_drive_out(struct gpib_context *ctx,
    gpib_line_drive_t *req) {
    /* Even a stop-path release normally merges SRQ and SC levels. After
     * emergency_inhibit no transient assertion is permitted during drain. */
    if (ctx->lifecycle == GPIB_LC_STOPPING && ctx->stop_request.active &&
        ctx->stop_request.cause == GPIB_TERM_FAULT) {
        memset(req, 0, sizeof(*req));
        ctx->port->drive(ctx->port->user, req);
        MON_DRIVE(ctx, req);
        return;
    }
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    /* AUD-07: drive() carries the FULL state of all outputs. The
     * persistent SR service request must ride EVERY exchange-scoped
     * drive exactly like REN/IFC: a phase-local zero used to drop SRQ
     * on the wire while SR stayed in SRQS -- a lost service request. */
    req->ren = ctx->line.sc_ren;
    req->ifc = ctx->line.sc_ifc;
    bool rise = req->ifc && !ctx->line.sc_ifc_last;
    ctx->line.sc_ifc_last = req->ifc;
    ctx->line.last_nrfd = req->nrfd;
    ctx->line.last_ndac = req->ndac;
    req->srq = (ctx->sr.state == GPIB_SR_SRQS);
#else
    /* PERF (weak-MCU device build): a device never drives REN or IFC
     * (C2/C3 are SC-only); SRQ is the only persistent line it owns.
     * Skip the two SC reads and their stores. */
    req->srq = (ctx->sr.state == GPIB_SR_SRQS);
#endif
    if (gpib_aad_active(ctx)) req->srq = ctx->device_module->aad.rsv;
    ctx->port->drive(ctx->port->user, req);
    MON_DRIVE(ctx, req);
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    if (rise) {
        gpib_controller_t *c = &ctx->line.ctrl;
        c->ifc_start_us = ctx->port->now_us(ctx->port->user);
        c->ifc_deadline = c->ifc_start_us + c->ifc_dur_us;
        ctx->line.ifc_rose = true;
    }
#endif
}

static void apply_release(struct gpib_context *ctx) {
    gpib_line_drive_t req;
    memset(&req, 0, sizeof(req)); /* transfer lines deasserted; the SC
                                   * pair survives via the composer */
    gpib_lineexec_drive_out(ctx, &req);
    ctx->port->drive_data(ctx->port->user, NULL);
}

static bool controller_atn(const struct gpib_context *ctx) {
    gpib_c_state_t state = ctx->line.ctrl.main;
    if (ctx->line.tcs) return state == GPIB_C_CSWS;
    return state == GPIB_C_CACS || state == GPIB_C_CTRS ||
           state == GPIB_C_CSWS || state == GPIB_C_CAWS ||
           state == GPIB_C_CPWS || state == GPIB_C_CPPS ||
           ctx->line.we_drive_atn;
}

/* AUD-10 (488.2 16.2.1): the release at the END of a command action
 * (SEND COMMAND, epilogues) must NOT open an ATN=0 gap before the idle
 * drive re-asserts: ATN stays until the next sequence changes it. Data
 * phases call apply_release() (ATN legitimately falls for the DABs). */
static void apply_release_hold_atn(struct gpib_context *ctx) {
    gpib_line_drive_t req;
    memset(&req, 0, sizeof(req));
    if (controller_atn(ctx)) {
        req.atn = true;
    }
    gpib_lineexec_drive_out(ctx, &req);
    ctx->port->drive_data(ctx->port->user, NULL);
}

void gpib_lineexec_detach(struct gpib_context *ctx) {
    /* The OFF-BUS detach (Rev7 §R7-01 / Rev8 §T8-01): the one place the
     * sequencer releases EVERYTHING electrically, SC lines included --
     * this instance is leaving the bus, so REN/ATN must drop. Called
     * at the STOPPING->DRAINING boundary or immediately on fatal history
     * loss, never as an ordinary exchange release. Deliberately NOT routed through
     * drive_out: the composer's job is to PERSIST SC lines, the detach's
     * job is the opposite. Byte-pump ports have no electrical lines --
     * the drive callbacks are optional there. */
    gpib_line_drive_t req;
    memset(&req, 0, sizeof(req));
    if (ctx->port->drive != NULL) {
        ctx->port->drive(ctx->port->user, &req);
        MON_DRIVE(ctx, &req);
    }
    if (ctx->port->drive_data != NULL) {
        ctx->port->drive_data(ctx->port->user, NULL);
    }
}

void gpib_lineexec_release(struct gpib_context *ctx) {
    if (!gpib_line_mode(ctx)) {
        return;
    }
    ctx->line.we_drive_atn = false;
    apply_release(ctx);
}

/* Drain an interrupted DAV cycle without touching either payload.
 * Keep NRFD asserted and NDAC released until the sender lowers DAV.
 * A replacement buffer must see a new handshake before its first byte. */
void gpib_lineexec_drain_rx(struct gpib_context *ctx) {
    gpib_line_drive_t req = { .nrfd = true };
    ctx->line.ah.state = GPIB_AH_AWNS;
    MON_EDGE(ctx, AH, line.ah.state, GPIB_WHY_RX_DRAIN);
    ctx->line.rx_stop_hold = true;
    ctx->line.we_drive_atn = false;
    gpib_lineexec_drive_out(ctx, &req);
}

/* AUD-10: command-action end keeps ATN (16.2.1). */
void gpib_lineexec_release_hold_atn(struct gpib_context *ctx) {
    if (!gpib_line_mode(ctx)) {
        return;
    }
    apply_release_hold_atn(ctx);
}

/* Keep each address contiguous. Raw SEND COMMAND remains under the
 * caller's control. All structured addresses were checked at submission. */
static size_t address_cmd(uint8_t *dst, const gpib_address_t *addr, bool talk) {
    dst[0] = talk ? gpib_mk_mta(addr->primary) : gpib_mk_mla(addr->primary);
    if (!addr->secondary_present) {
        return 1;
    }
    dst[1] = gpib_mk_sad(addr->secondary);
    return 2;
}

/* Stage one address at a time. Even a full bus needs no bigger buffer. */
static void reset_setup(struct gpib_context *ctx, struct gpib_txn_record *tr) {
    uint8_t *c = ctx->line.cmds;
    size_t i = tr->reset.index++;
    size_t n = 0;
    if (!i) {
        n = address_cmd(c, &ctx->own_address, true);
        c[n++] = GPIB_UNL_BYTE;
    }
    if (tr->reset.extended)
        n += address_cmd(c+n, &tr->reset.extended[i], false);
    else
        c[n++] = gpib_mk_mla(tr->reset.addrs[i]);
    ctx->line.n_cmds = n;
    ctx->line.cmd_pos = 0;
    sh_reset(ctx);
}

static bool section_rx(gpib_request_kind_t k) {
    return k == GPIB_REQ_RECEIVE || k == GPIB_REQ_RECEIVE_RESPONSE;
}

static bool command_only(gpib_request_kind_t k) {
    return k == GPIB_REQ_CMDS || k == GPIB_REQ_TCT ||
           k == GPIB_REQ_SEND_SETUP || k == GPIB_REQ_RECEIVE_SETUP ||
           (k >= GPIB_REQ_DEVICE_CLEAR && k <= GPIB_REQ_TRIGGER);
}

static bool ren_only(const struct gpib_txn_record *tr) {
    return (tr->kind == GPIB_REQ_ENABLE_REMOTE ||
            tr->kind == GPIB_REQ_ENABLE_LOCAL) && !tr->multi.count;
}

bool gpib_lineexec_can_sync(const struct gpib_context *ctx) {
    /* Only a listener with a stopped handshake. Do not invent a
     * sink for a byte interrupted in ACRS or ACDS. */
    return ctx->line.ctrl.main == GPIB_C_CSBS && ctx->line.addr.lads &&
           (ctx->line.ah.state == GPIB_AH_AWNS ||
            ctx->line.ah.state == GPIB_AH_ANRS);
}

void gpib_lineexec_begin(struct gpib_context *ctx) {
    struct gpib_action *a = &ctx->action;
    struct gpib_txn_record *tr = &ctx->txn[a->txn_slot];
    uint8_t *c = ctx->line.cmds;
    size_t n = 0;
    /* A queued takeover may have lost its listener role or already
     * reached CACS through an earlier command. Leave the lines alone. */
    if (tr->kind == GPIB_REQ_TAKE_CONTROL_SYNC && !gpib_lineexec_can_sync(ctx)) {
        ctx->line.seq = GPIB_LSEQ_TAKE_CONTROL;
        a->stop_cause = GPIB_TERM_PHASE_INTERRUPTED;
        return;
    }
    if (ren_only(tr)) {
        ctx->line.n_cmds = 0;
        ctx->line.seq = (uint8_t)GPIB_LSEQ_WAIT_REN;
        return;
    }
    ctx->line.rx_stop_hold = false;
    ctx->line.rx_captured = 0;
    ctx->line.rx_eoi = false;
    ctx->line.rx_holdoff = 0;
    ctx->line.stop_char_hit = false;
    ctx->line.send_tct = false;
    if (tr->kind == GPIB_REQ_DEV_TX || tr->kind == GPIB_REQ_DEV_RX) {
        /* Installing a buffer is not an interface transition. An AH
         * command or the AWNS tail of the previous sink may still be
         * live, and a serial poll owns SH until it ends. */
        ctx->line.n_post = 0;
        ctx->line.seq = (uint8_t)GPIB_LSEQ_DEV_WAIT;
        ctx->line.we_drive_atn = false;
        return;
    }
    ctx->spas_tx_active = false; /* D01: a fresh action never inherits
                                    a phantom STB from an interrupted
                                    poll */
    if (tr->kind == GPIB_REQ_READ && ctx->line.rx_session_open &&
        ctx->line.rx_session_slot == (uint16_t)a->txn_slot &&
        ctx->line.rx_session_gen ==
            ctx->txn[a->txn_slot].generation) {
        /* F05 + C5: continuation of THIS transaction's OPEN stream (the
         * slot+generation binding is mandatory: another READ -- or a
         * cancelled and reused slot -- must run a fresh RECEIVE SETUP,
         * never resume a stranger's stream). The remote talker is
         * still addressed (TACS) and our listener state is latched. */
        ctx->line.n_post = 0;
        ctx->line.n_cmds = 0;
        ctx->line.cmd_pos = 0;
        ctx->line.seq = (uint8_t)GPIB_LSEQ_DATA_RX;
        ctx->line.we_drive_atn = false;
        ctx->line.rx_session_open = false; /* re-armed at block finish */
        return;
    }

    sh_reset(ctx);
    if (tr->kind == GPIB_REQ_SEND_DATA_BYTES ||
        tr->kind == GPIB_REQ_RECEIVE_RESPONSE) {
        /* No setup here. Check the actual T/L role at dispatch, even if
         * a queued command or IFC changed it since submission. */
        ctx->line.n_post = ctx->line.n_cmds = ctx->line.tx_pos = 0;
        ctx->line.seq = (uint8_t)GPIB_LSEQ_DATA_START;
        ctx->line.we_drive_atn = false;
        if (section_rx(tr->kind) ? !ctx->line.addr.lads :
            (!ctx->line.addr.tads || ctx->line.tk.sp == GPIB_T_SPMS)) {
            a->stop_cause = GPIB_TERM_PHASE_INTERRUPTED;
        }
        if (controller_atn(ctx)) reset_ah(ctx);
        return;
    }
    /* A new command after a receive must finish the previous AH
     * cycle first. Data continuations and REN-only actions returned
     * above. RESET has its own IFC sequence. */
    ctx->line.tcs = tr->kind != GPIB_REQ_RESET && gpib_lineexec_can_sync(ctx);
    if (tr->kind == GPIB_REQ_TAKE_CONTROL_SYNC) {
        ctx->line.seq = GPIB_LSEQ_TAKE_CONTROL;
        return;
    }
    if (!ctx->line.tcs) reset_ah(ctx);
    ctx->line.n_post = 0;
    ctx->line.post_pos = 0;
    /* A canceled/timed-out poll can leave every instrument in SPMS.
     * Recover on the next structured data setup under ATN, never by
     * driving after cancellation or rewriting a raw command stream.
     * These setups have room for SPD in the selected-command budget. */
    if (ctx->line.poll_cleanup &&
        (tr->kind == GPIB_REQ_WRITE || tr->kind == GPIB_REQ_WRITE_MANY ||
         tr->kind == GPIB_REQ_SEND || tr->kind == GPIB_REQ_SEND_SETUP ||
         tr->kind == GPIB_REQ_READ || tr->kind == GPIB_REQ_RECEIVE ||
         tr->kind == GPIB_REQ_RECEIVE_SETUP || tr->kind == GPIB_REQ_TCT))
        c[n++] = GPIB_SPD_BYTE;
    if (tr->kind == GPIB_REQ_TCT) {
        /* Pass control: address the target controller as talker, then TCT.
         * No data phase: the action completes when the prologue is sent. */
        n += address_cmd(c + n, &tr->address, true);
        c[n++] = GPIB_TCT_BYTE;
        ctx->line.n_cmds = n;
        ctx->line.cmd_pos = 0;
        ctx->line.seq = (uint8_t)GPIB_LSEQ_CMD;
        ctx->line.we_drive_atn = true;
        /* No CIDS -> CADS forcing here: CIC authority comes ONLY from the
         * controller FSM (power-on IFC for the SC, TCT reception for
         * others). The dispatcher gates on CIC before publishing. */
        return;
    }
    if (tr->kind == GPIB_REQ_PPOLL) {
        /* PERFORM PARALLEL POLL (16.15): ATN true + EOI true (IDY),
         * wait T6, read PPR lines, release. No command prologue. */
        ctx->line.n_post = 0;
        ctx->line.n_cmds = 0;
        ctx->line.cmd_pos = 0;
        ctx->line.idy_rounds = 0;
        ctx->line.seq = (uint8_t)GPIB_LSEQ_PPOLL_IDY;
        ctx->line.we_drive_atn = true;
        return;
    }
    if (tr->kind == GPIB_REQ_FINDLSTN || tr->kind == GPIB_REQ_FINDLSTN_EXT) {
        /* FINDLSTN (17.6): probe each candidate by MLA(addr) then
         * observing NDAC. No prologue; the sequencer runs probes. */
        ctx->line.n_post = 0;
        ctx->line.n_cmds = 0;
        ctx->line.seq = (uint8_t)GPIB_LSEQ_FINDLSTN_PROBE;
        ctx->line.we_drive_atn = true;
        ctx->line.cmd_pos = 0;
        return;
    }
    if (tr->kind == GPIB_REQ_CMDS) {
        /* SEND COMMAND (488.2 16.2.1): the user's ATN byte list is the
         * whole prologue; no data phase. */
        for (size_t i = 0; i < tr->cmd.len && n < sizeof(ctx->line.cmds);
             i++) {
            c[n++] = tr->cmd.bytes[i]; /* DIO8 already masked in submit */
        }
        ctx->line.n_cmds = n;
        ctx->line.cmd_pos = 0;
        ctx->line.seq = (uint8_t)GPIB_LSEQ_CMD;
        ctx->line.we_drive_atn = true;
        /* No CIC self-promotion: see the TCT branch above. */
        return;
    }
    if (tr->kind == GPIB_REQ_ALLSPOLL || tr->kind == GPIB_REQ_FINDRQS) {
        /* ALLSPOLL (17.3) / FINDRQS (17.2): UNL, MLA(controller), SPE
         * armed once; per address MTA + one STB read (FINDRQS stops at
         * the first RQS); epilogue SPD, UNT. */
        c[n++] = GPIB_UNL_BYTE; /* UNL */
        n += address_cmd(c + n, &ctx->own_address, false);
        c[n++] = GPIB_SPE_BYTE; /* SPE */
        ctx->line.post[0] = GPIB_SPD_BYTE; /* SPD */
        ctx->line.post[1] = GPIB_UNT_BYTE; /* UNT */
        ctx->line.n_post = 2;
        /* After the prologue, the sequencer enters POLL_ADDR (not data). */
    } else if (tr->kind == GPIB_REQ_RESET) {
        /* RESET (17.1): one DCL, then one multicast SEND. */
        c[n++] = 0x14u; /* DCL */
    } else if (tr->kind == GPIB_REQ_SPOLL) {
        /* READ STATUS BYTE (488.2 16.2.18): UNL, MLA(controller), SPE,
         * MTA(device)[, SAD]; epilogue SPD, UNT. AUD-12: the secondary
         * address form -- an extended-address device is polled through
         * its full MTA+SAD pair (16.2.18 "if the device is addressed
         * by an extended address, the controller sends the secondary
         * address as well"). */
        c[n++] = GPIB_UNL_BYTE; /* UNL */
        n += address_cmd(c + n, &ctx->own_address, false);
        c[n++] = GPIB_SPE_BYTE; /* SPE: serial poll enable */
        n += address_cmd(c + n, &tr->address, true);
        ctx->line.post[0] = GPIB_SPD_BYTE; /* SPD: serial poll disable */
        ctx->line.post[1] = GPIB_UNT_BYTE; /* UNT */
        ctx->line.n_post = 2;
    } else {
        if (tr->kind == GPIB_REQ_READ || tr->kind == GPIB_REQ_RECEIVE ||
            tr->kind == GPIB_REQ_RECEIVE_SETUP) {
            /* RECEIVE SETUP (488.2 16.2.5): UNL, MLA(controller), MTA.
             * LE: append SAD(secondary) after MTA for secondary addressing. */
            c[n++] = GPIB_UNL_BYTE; /* UNL */
            n += address_cmd(c + n, &ctx->own_address, false);
            n += address_cmd(c + n, &tr->address, true);
        } else {
            /* SEND SETUP is shared by SEND and selected commands.
             * An omitted optional list never implies UNL. */
            bool one = tr->kind == GPIB_REQ_WRITE;
            size_t count = one ? 1u : tr->multi.count;
            const gpib_address_t *list = one ? &tr->address : tr->multi.listeners;
            if (count) {
                n += address_cmd(c + n, &ctx->own_address, true);
                c[n++] = GPIB_UNL_BYTE;
                for (size_t i = 0; i < count; ++i)
                    n += address_cmd(c + n, &list[i], false);
            }
            if (tr->kind == GPIB_REQ_DEVICE_CLEAR)
                c[n++] = count ? 0x04u : 0x14u; /* SDC / DCL */
            if (tr->kind == GPIB_REQ_ENABLE_LOCAL && count)
                c[n++] = 0x01u; /* GTL */
            if (tr->kind == GPIB_REQ_SET_RWLS || tr->kind == GPIB_REQ_SEND_LLO)
                c[n++] = 0x11u; /* LLO */
            if (tr->kind == GPIB_REQ_TRIGGER)
                c[n++] = 0x08u; /* GET */
        }
    }
    ctx->line.n_cmds = n;
    ctx->line.cmd_pos = 0;
    ctx->line.tx_pos = 0;
    if (tr->kind == GPIB_REQ_ENABLE_REMOTE ||
        tr->kind == GPIB_REQ_SEND_LLO || tr->kind == GPIB_REQ_SET_RWLS) {
        ctx->line.seq = (uint8_t)GPIB_LSEQ_WAIT_REN;
        ctx->line.we_drive_atn = false;
        return;
    }
    if (tr->kind == GPIB_REQ_RESET) {
        ctx->ren_request = true;
        ctx->line.seq = (uint8_t)GPIB_LSEQ_RESET_REN;
        ctx->line.we_drive_atn = false;
        return;
    } else {
        ctx->line.seq = (uint8_t)GPIB_LSEQ_CMD;
    }
    ctx->line.we_drive_atn = true;
}

/* Only count uncertainty attributable to the current action. During
 * DEV_WAIT the command AH and serial poll SH belong to the interface.
 * SWNS already has common DAC. ACDS has captured but not committed. */
bool gpib_lineexec_byte_pending(const struct gpib_context *ctx) {
    if (ctx->action.state != (uint8_t)GPIB_ACTION_ACTIVE ||
        ctx->line.seq == GPIB_LSEQ_DEV_WAIT || ctx->line.seq == GPIB_LSEQ_IDLE)
        return false;
    if (ctx->line.seq == GPIB_LSEQ_DATA_RX)
        return ctx->line.rx_captured > ctx->action.committed;
    return ctx->line.sh.state == GPIB_SH_STRS || ctx->line.sh.in_flight;
}

static void finish_action(struct gpib_context *ctx, gpib_term_reason_t cause,
    bool eoi) {
    struct gpib_action *a = &ctx->action;
    if (cause != GPIB_TERM_COMPLETED)
        MON_CAPTURE(ctx, cause, GPIB_FAULT_NONE, -1);
    a->stop_cause = (uint8_t)cause;
    a->eoi_terminated = eoi;
    if (cause != GPIB_TERM_COMPLETED && gpib_lineexec_byte_pending(ctx))
        a->last_byte_uncertain = true;
    a->state = (uint8_t)GPIB_ACTION_QUIESCED;
    ctx->line.seq = (uint8_t)GPIB_LSEQ_IDLE;
    /* F05: a READ block that filled its capacity WITHOUT the stream end
     * (no EOI, no stop character) is a BLOCK boundary, not a RECEIVE
     * end: keep the session -- the addressing stays latched in the
     * remote T/L functions and the acceptor holds NRFD (backpressure,
     * REQ-026/035). The next block resumes DATA_RX with no prologue;
     * 488.2 16.2.5 allows exactly one RECEIVE per response message. */
    bool session_kept = false;
    bool stop_state = false;
    if (cause == GPIB_TERM_COMPLETED &&
        ctx->txn[a->txn_slot].kind == GPIB_REQ_READ &&
        !a->eoi_terminated && !a->char_terminated &&
        gpib_line_mode(ctx)) {
        /* The stream binding can disappear during accounting (count
         * reached), cancel or timeout. Keep the AWNS tail independently
         * until DAV falls, even if the owner already ACKed this block. */
        ctx->line.rx_stop_hold = true;
        ctx->line.rx_session_open = true;
        ctx->line.rx_session_slot = (uint16_t)a->txn_slot;
        ctx->line.rx_session_gen = ctx->txn[a->txn_slot].generation;
        session_kept = true;
        /* no release: the idle drive holds NRFD/NDAC via the flag */
    } else if (cause == GPIB_TERM_COMPLETED &&
               (section_rx(ctx->txn[a->txn_slot].kind) ||
                ctx->txn[a->txn_slot].kind == GPIB_REQ_READ ||
                ctx->txn[a->txn_slot].kind == GPIB_REQ_DEV_RX) &&
               gpib_line_mode(ctx)) {
        /* R6-02/R9 (found by the oracle's DIO-conflict invariant): the
         * terminal RECEIVE enters the stop state through the ACCEPTOR'S
         * OWN cycle -- the AWNS round emits the NDAC accept PULSE the
         * source needs (NRFD held), the next round asserts the ANRS
         * hold, and poll_idle sustains it. Driving the hold from HERE
         * used to clobber the accept pulse in the same round: the
         * source never saw its last byte accepted and kept its DIO
         * drivers forever (a real talker hangs in SWNS on hardware).
         * A03: the same AWNS tail applies to the DEVICE sink -- an
         * addressed listener must keep NRFD=true/NDAC released until
         * the external talker drops DAV (488.1 2.4.3.5); the generic
         * release revoked the accept pulse immediately. */
        stop_state = true;
        ctx->line.rx_stop_hold = true;
        ctx->line.we_drive_atn = false;
        /* no release, no immediate drive: the AH's final AWNS/ANRS
         * drive provides the continuity; the idle drive takes over. */
    }
    if (cause == GPIB_TERM_PHASE_INTERRUPTED &&
        ctx->txn[a->txn_slot].kind == GPIB_REQ_DEV_RX &&
        ctx->line.ah.state == GPIB_AH_AWNS) {
        gpib_lineexec_drain_rx(ctx);
        stop_state = true;
    }
    if (!session_kept && !stop_state && !ren_only(&ctx->txn[a->txn_slot])) {
        bool poll_fault = cause == GPIB_TERM_FAULT &&
                          ctx->line.ctrl.main == GPIB_C_CPWS;
        if ((cause == GPIB_TERM_COMPLETED || cause == GPIB_TERM_NO_ACCEPTOR ||
             poll_fault) && ctx->line.we_drive_atn &&
            gpib_line_mode(ctx) &&
            ctx->line.ctrl.main != GPIB_C_CIDS) {
            /* AUD-10: a command-action completing with the bus held:
             * ATN must NOT gap to zero before the idle drive. */
            gpib_lineexec_release_hold_atn(ctx);
        } else {
            gpib_lineexec_release(ctx);
        }
    }
    /* F13 (488.2 16.2.6): a TERMINAL RECEIVE leaves the acceptor in the
     * stop state -- NRFD and NDAC held TRUE (electrically LOW) until the
     * next control sequence takes the bus (ATN) or a new action begins.
     * poll_idle's idle drive materializes the hold on the wire. */
    if (cause == GPIB_TERM_COMPLETED &&
        ctx->txn[a->txn_slot].kind == GPIB_REQ_READ && !session_kept) {
        ctx->line.rx_stop_hold = true;
    }
    if (!session_kept) {
        ctx->line.rx_session_open = false; /* any terminal path closes it */
    }
}
/* The same ACDS event drives both functions. Snapshot the opposite
 * primary pair first so results cannot depend on the order of the calls. */
static void address_step(struct gpib_context *ctx, bool atn, bool ifc,
    const gpib_ifcmd_t *cmd) {
    gpib_t_in_t ti = { 0 };
    gpib_l_in_t li = { 0 };
    gpib_t_out_t to;
    gpib_l_out_t lo;
    ti.atn = li.atn = atn;
    ti.ifc = li.ifc = ifc;
    ti.lpas = ctx->line.ln.sec == GPIB_L_LPAS;
    li.tpas = ctx->line.tk.sec == GPIB_T_TPAS;
    if (cmd != NULL) {
        ti.cmd_valid = li.cmd_valid = true;
        ti.cmd = li.cmd = *cmd;
    }
    gpib_talker_step(&ctx->line.tk, &ti, &to);
    if (!ctx->device_module || ctx->device_module->aad.phase != AA_DISABLED)
        gpib_listener_step(&ctx->line.ln, &li, &lo);
    MON_ADDRESS(ctx, ifc ? GPIB_WHY_IFC : cmd ? GPIB_WHY_COMMAND + cmd->cls :
        atn ? GPIB_WHY_ATN_ON : GPIB_WHY_ATN_OFF);
    ctx->line.addr.tads = ctx->line.tk.state != GPIB_T_TIDS;
    ctx->line.addr.lads = ctx->line.ln.state != GPIB_L_LIDS;
}

static void address_atn(struct gpib_context *ctx) {
    /* ATN returns active functions to TADS/LADS before the first ACDS.
     * Otherwise e.g. a one-byte UNT or UNL is silently lost. */
    if (ctx->line.tk.state == GPIB_T_TACS ||
        ctx->line.tk.state == GPIB_T_SPAS ||
        ctx->line.ln.state == GPIB_L_LACS) {
        address_step(ctx, true, false, NULL);
    }
}

static void feed_self_addressing(struct gpib_context *ctx, uint8_t raw) {
    gpib_ifcmd_t cmd = gpib_decode_atn_byte(raw);
    if (cmd.cls == GPIB_CMD_SPD) ctx->line.poll_cleanup = false;
    address_atn(ctx);
    address_step(ctx, true, false, &cmd);
}

static gpib_request_kind_t tr_kind(struct gpib_context *ctx) {
    return ctx->txn[ctx->action.txn_slot].kind;
}

/* SH-driven phase (CMD prologue or DATA_TX). */
static void sh_phase(struct gpib_context *ctx, const gpib_line_snap_t *snap,
    bool cacs_role, const uint8_t *bytes, size_t len, size_t *pos,
    bool eoi_last) {
    struct gpib_action *a = &ctx->action;
    gpib_sh_in_t in;
    gpib_sh_out_t out;
    gpib_line_drive_t req;
    memset(&in, 0, sizeof(in));
    in.atn = snap->atn;
    /* T7 and T9 apply before even presenting the first DIO byte.
     * CTRS can only finish the byte already offered in CACS. */
    if (cacs_role && ctx->line.ctrl.main != GPIB_C_CACS &&
        ctx->line.ctrl.main != GPIB_C_CTRS) {
        memset(&req, 0, sizeof(req));
        req.atn = true;
        gpib_lineexec_drive_out(ctx, &req);
        return;
    }
    /* A previous talker can still own DIO after an interrupted read.
     * Present ATN alone and let the port observe it before sourcing the
     * first command. Physical t2/T7 timing remains a port obligation. */
    if (cacs_role && !snap->atn && ctx->line.sh.state == GPIB_SH_SIDS) {
        memset(&req, 0, sizeof(req));
        req.atn = true;
        gpib_lineexec_drive_out(ctx, &req);
        return;
    }
    in.cacs = cacs_role;
    in.tacs = !cacs_role && !snap->atn;
    in.nba = (ctx->line.sh.state == GPIB_SH_SGNS) && (*pos < len);
    in.rfd = !snap->nrfd;
    in.dac = !snap->ndac;
    in.now_us = snap->now_us;
    in.t1_us = GPIB_CFG_T1_SOURCE_US;
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    /* 15.2(6). With no acceptor, both RFD and DAC stay true. This is
     * only an error BEFORE DAV, never the DAC of an accepted byte.
     * Restart after any non-passive sample. Respect T1 independently. */
    const gpib_sh_t *sh = &ctx->line.sh;
    if (ctx->line.ctrl.main != GPIB_C_CIDS && sh->state == GPIB_SH_SDYS &&
        in.rfd && in.dac && !snap->dav && snap->atn == cacs_role) {
        if (!ctx->line.empty_wait) {
            ctx->line.empty_wait = true;
            ctx->line.empty_since_us = snap->now_us;
        } else if (snap->now_us - ctx->line.empty_since_us >= GPIB_CFG_NO_ACCEPTOR_US &&
                   snap->now_us - sh->t1_start_us >= sh->t1_deadline_us) {
            MON_CAPTURE(ctx, GPIB_TERM_NO_ACCEPTOR, GPIB_FAULT_NONE, -1);
            sh_reset(ctx);
            finish_action(ctx, GPIB_TERM_NO_ACCEPTOR, false);
            return;
        }
    } else {
        ctx->line.empty_wait = false;
    }
#endif
    gpib_sh_step(&ctx->line.sh, &in, &out);
    MON_EDGE(ctx, SH, line.sh.state, gpib_monitor_sh(ctx));
    /* The local equivalent of ACDS for our own TCT is a valid TCT
     * on DIO with DAV asserted. This also covers raw SEND COMMAND. */
    ctx->line.send_tct = cacs_role && out.dav_requested && *pos < len &&
                         bytes[*pos] == GPIB_TCT_BYTE;
    /* One listener may have latched SPE before collective DAC. */
    if (cacs_role && out.dav_requested && *pos < len && bytes[*pos] == GPIB_SPE_BYTE &&
        (tr_kind(ctx) == GPIB_REQ_SPOLL || tr_kind(ctx) == GPIB_REQ_ALLSPOLL ||
         tr_kind(ctx) == GPIB_REQ_FINDRQS))
        ctx->line.poll_cleanup = true;
    if (out.byte_accepted) {
        (*pos)++;
        if (cacs_role) {
            feed_self_addressing(ctx, bytes[*pos - 1u]);
        } else {
            a->committed = *pos > a->len ? a->len : *pos; /* exclude generated NL */
        }
    }
    memset(&req, 0, sizeof(req));
    req.dav = out.dav_requested;
    req.atn = cacs_role; /* we hold ATN through the command phase */
    req.eoi = eoi_last && !cacs_role && (*pos + 1u == len) &&
              (ctx->line.sh.state == GPIB_SH_SGNS ||
               ctx->line.sh.state == GPIB_SH_SDYS ||
               ctx->line.sh.state == GPIB_SH_STRS);
    req.ifc = ctx->line.sc_ifc; /* SC lines merged into every drive */
    req.ren = ctx->line.sc_ren;
    gpib_lineexec_drive_out(ctx, &req);
    if (ctx->line.sh.state == GPIB_SH_SGNS && *pos < len) {
        /* Only NL+END extends the wire length beyond the caller's span. */
        static const uint8_t nl = 0x0Au;
        const uint8_t *value = !cacs_role && *pos == a->len ? &nl : &bytes[*pos];
        ctx->port->drive_data(ctx->port->user, value);
    }
    /* Phase completion. */
    if (ctx->line.seq == (uint8_t)GPIB_LSEQ_CMD) {
        if (ctx->line.ctrl.main == GPIB_C_CTRS && out.byte_accepted) {
            /* The new controller owns ATN. Never send a trailing raw
             * byte after relinquishing control. */
            ctx->line.we_drive_atn = false;
            finish_action(ctx, *pos == len ? GPIB_TERM_COMPLETED :
                          GPIB_TERM_PHASE_INTERRUPTED, false);
            return;
        }
        if (command_only(tr_kind(ctx))) {
            if (ctx->line.cmd_pos == ctx->line.n_cmds &&
                ctx->line.sh.state == GPIB_SH_SWNS) {
                /* SEND COMMAND: the ATN byte list is done. */
                finish_action(ctx, GPIB_TERM_COMPLETED, false);
            }
            return;
        }
        if (ctx->line.cmd_pos == ctx->line.n_cmds &&
            ctx->line.sh.state == GPIB_SH_SWNS) {
            struct gpib_txn_record *tr2 = &ctx->txn[a->txn_slot];
            if (tr_kind(ctx) == GPIB_REQ_RESET) {
                static const uint8_t rst[] = "*RST\n";
                reset_setup(ctx, tr2);
                a->data = rst;
                a->len = a->limit = sizeof(rst) - 1u;
                a->committed = 0;
                ctx->line.seq = (uint8_t)GPIB_LSEQ_DATA_TX_PENDING;
                return;
            }
            /* Prologue done: release ATN NOW so the first data step does
             * not mistake our own ATN for an external steal, then switch
             * to the data phase. */
            ctx->line.seq = (tr_kind(ctx) == GPIB_REQ_ALLSPOLL ||
                             tr_kind(ctx) == GPIB_REQ_FINDRQS)
                                ? (uint8_t)GPIB_LSEQ_POLL_ADDR
                                : (a->kind == (uint8_t)GPIB_ACTION_RX_BLOCK)
                                      ? (uint8_t)GPIB_LSEQ_DATA_RX
                                      : (uint8_t)GPIB_LSEQ_DATA_TX;
            /* SPE and the first MTA are one command sequence. Release
             * DIO, but keep ATN through that boundary. */
            ctx->line.we_drive_atn = ctx->line.seq == (uint8_t)GPIB_LSEQ_POLL_ADDR;
            if (ctx->line.we_drive_atn) {
                apply_release_hold_atn(ctx);
            } else {
                apply_release(ctx);
            }
            sh_reset(ctx);
            ctx->line.tx_pos = 0;
            if (ctx->line.seq == (uint8_t)GPIB_LSEQ_POLL_ADDR) {
                /* ALLSPOLL/FINDRQS: the per-address MTA reuses cmd_pos as
                 * its own cursor --- restart it for the first address. */
                ctx->line.cmd_pos = 0;
                ctx->line.we_drive_atn = true;
            }
        }
        return;
    }
    if (ctx->line.seq == (uint8_t)GPIB_LSEQ_EPILOGUE) {
        if (ctx->line.post_pos == ctx->line.n_post &&
            ctx->line.sh.state == GPIB_SH_SWNS) {
            finish_action(ctx, GPIB_TERM_COMPLETED, false);
        }
        return;
    }
    if (ctx->line.sh.state == GPIB_SH_SWNS && *pos >= len &&
        ctx->line.seq == (uint8_t)GPIB_LSEQ_DATA_TX) {
        finish_action(ctx, GPIB_TERM_COMPLETED, false);
    }
}

static void df_step(struct gpib_context *ctx, const gpib_line_snap_t *snap,
    const gpib_ifcmd_t *accepted);

/* Use one PP sample per exchange in both command observers. Only an
 * ACDS event supplies a command. IDY itself requires no DAV or address. */
static void pp_sample(struct gpib_context *ctx, const gpib_line_snap_t *snap,
    const gpib_ifcmd_t *accepted) {
    if (!ctx->pp.capable || (!accepted && !(snap->atn && snap->eoi) &&
                             ctx->pp.state != GPIB_PP_PPAS)) {
        return;
    }
    gpib_pp_in_t in = { .atn = snap->atn, .eoi = snap->eoi,
        .ist = ctx->pp_ist, .lads = ctx->line.ln.state == GPIB_L_LADS };
    gpib_pp_out_t out;
    if (accepted) {
        in.cmd_valid = true;
        in.cmd = *accepted;
    }
    gpib_pp_step(&ctx->pp, &in, &out);
    MON_EDGE(ctx, PP, pp.state, ctx->pp.state == GPIB_PP_PPAS ? GPIB_WHY_IDY :
        accepted ? GPIB_WHY_COMMAND + accepted->cls : GPIB_WHY_IDY_END);
    MON_EDGE(ctx, PP_CFG, pp.cfg, GPIB_WHY_COMMAND + in.cmd.cls);
    if (out.drive_level && !gpib_aad_active(ctx)) {
        uint8_t mask = (uint8_t)(1u << out.drive_line);
        ctx->port->drive_data(ctx->port->user, &mask);
        ctx->line.pp_drove_dio = true;
    } else if (ctx->line.pp_drove_dio) {
        ctx->port->drive_data(ctx->port->user, NULL);
        ctx->line.pp_drove_dio = false;
    }
}

/* AH-driven phase (DATA_RX or LISTEN_CMDS). */
static void ah_phase(struct gpib_context *ctx, const gpib_line_snap_t *snap,
    bool listen_cmds) {
    struct gpib_action *a = &ctx->action;
    gpib_ah_in_t in;
    gpib_ah_out_t out;
    gpib_line_drive_t req;
    memset(&req, 0, sizeof(req)); /* T03: EVERY drive call must carry
                                   * fully-defined fields -- the early
                                   * STB-ack below fires before the main
                                   * fill and used to read uninitialized
                                   * bools (UB, build-dependent). */
    memset(&in, 0, sizeof(in));
    in.atn = snap->atn;
    in.dav = snap->dav;
    in.lads = ctx->line.addr.lads;
    in.lacs = ctx->line.addr.lads;
    if (!listen_cmds && ctx->line.n_post > 0) {
        /* Serial poll data phase: the controller listens via its local
         * listen request (ltn semantics) without an explicit MLA. */
        in.lads = true;
        in.lacs = true;
    }
    if (listen_cmds) {
        in.rdy = false; /* command bytes accept via T3 */
    } else {
        /* Consumer readiness: the mandatory !rdy accept window after each
         * capture, then ready while buffer room remains. */
        if (ctx->line.rx_holdoff > 0) {
            in.rdy = false;
        } else {
            in.rdy = ctx->line.rx_captured < a->len;
        }
    }
    in.now_us = snap->now_us;
    in.t3_us = LNX_T3_US;
    gpib_ah_step(&ctx->line.ah, &in, &out);
    MON_EDGE(ctx, AH, line.ah.state, gpib_monitor_ah(ctx, in.atn));
    if (listen_cmds && !out.byte_valid) {
        pp_sample(ctx, snap, NULL);
        df_step(ctx, snap, NULL);
    }
    if (out.byte_valid) {
        if (listen_cmds) {
            /* External controller's command byte: route to the service
             * channel and self-addressing; never part of any payload. */
            gpib_ifcmd_t cmd = gpib_decode_atn_byte(snap->dio);
            address_step(ctx, true, snap->ifc, &cmd);
            pp_sample(ctx, snap, &cmd);
            df_step(ctx, snap, &cmd);
            ctx->line.last_cmd = snap->dio;
            ctx->line.last_cmd_valid = true;
            ctx->dev_evt[ctx->dev_evt_head] = snap->dio;
            ctx->dev_evt_head =
                (ctx->dev_evt_head + 1u) % GPIB_CFG_DEVICE_EVENTS;
            if (ctx->dev_evt_count < GPIB_CFG_DEVICE_EVENTS) {
                ctx->dev_evt_count++;
                RES(gpib_res_events(ctx));
            } else {
                ctx->dev_evt_dropped++;
                RES(gpib_res_drop(ctx, false));
            }
            GPIB_TRACE(ctx, GPIB_TRC_DEVICE_CMD, 0, 0, snap->dio);
        } else {
            if (ctx->line.rx_captured >= a->len) {
                finish_action(ctx, GPIB_TERM_FAULT, false);
                return;
            }
            ((uint8_t *)(uintptr_t)a->data)[ctx->line.rx_captured] = snap->dio;
            ctx->line.rx_captured++;
            ctx->line.rx_holdoff = 2; /* mandatory !rdy accept window */
            if (snap->eoi && (!section_rx(tr_kind(ctx)) ||
                ctx->txn[a->txn_slot].rx.stop_cond == GPIB_STOP_EOI)) {
                ctx->line.rx_eoi = true;
            }
            /* RECEIVE stop-character (488.2 16.2.6.2-4): the stop byte is
             * part of the received data; matching ends the message. */
            if (!listen_cmds && !ctx->line.stop_char_hit) {
                struct gpib_txn_record *trx = &ctx->txn[a->txn_slot];
                uint8_t sc = 0;
                bool armed = (section_rx(trx->kind) || trx->kind == GPIB_REQ_READ ||
                              trx->kind == GPIB_REQ_DEV_RX);
                if (armed) {
                    switch ((gpib_stop_cond_t)trx->rx.stop_cond) {
                    case GPIB_STOP_NL:
                        sc = 0x0Au;
                        break;
                    case GPIB_STOP_COMMA:
                        sc = 0x2Cu;
                        break;
                    case GPIB_STOP_SEMICOLON:
                        sc = 0x3Bu;
                        break;
                    case GPIB_STOP_DAB:
                        sc = trx->rx.stop_dab; /* arbitrary byte match */
                        break;
                    default:
                        sc = 0; /* EOI-only mode */
                        break;
                    }
                    if (sc != 0 && snap->dio == sc) {
                        ctx->line.stop_char_hit = true;
                    } else if (sc == 0 && trx->rx.stop_cond ==
                               (uint8_t)GPIB_STOP_DAB &&
                               snap->dio == trx->rx.stop_dab) {
                        ctx->line.stop_char_hit = true;
                    }
                }
            }
        }
    }
    if (!listen_cmds && out.accepted_event) {
        a->committed = ctx->line.rx_captured;
        if (ctx->line.rx_holdoff > 0) {
            ctx->line.rx_holdoff--;
        }
        /* R9 (oracle DIO-conflict invariant): the acceptor's OWN drive
         * for THIS round is the AWNS accept PULSE (NRFD held, NDAC
         * released) -- it MUST reach the wire before any terminal path
         * returns: the source of the just-accepted byte is waiting for
         * exactly this NDAC release; skipping it left the source stuck
         * in SWNS holding its DIO drivers forever. */
        {
            gpib_line_drive_t pulse;
            memset(&pulse, 0, sizeof(pulse));
            pulse.nrfd = !out.rfd_true;
            pulse.ndac = !out.dac_true;
            gpib_lineexec_drive_out(ctx, &pulse);
        }
        if (ctx->line.rx_eoi) {
            gpib_request_kind_t k = tr_kind(ctx);
            if (k == GPIB_REQ_SPOLL || k == GPIB_REQ_ALLSPOLL ||
                k == GPIB_REQ_FINDRQS) {
                /* 488.2 16.2.18: "handshake one DAB (STB & RQS), store
                 * it, ignore EOI" -- a device MAY assert EOI with its
                 * status byte; the poll must NOT treat it as END. The
                 * epilogue (SPD/UNT) still runs (found by the T04
                 * independent oracle: the mock never EOI'd its STB, so
                 * this path was invisible to the FSM-shared tests). */
                ctx->line.rx_eoi = false;
            } else {
                finish_action(ctx, GPIB_TERM_COMPLETED, true);
                return;
            }
        }
        if (ctx->line.stop_char_hit) {
            struct gpib_txn_record *trx = &ctx->txn[a->txn_slot];
            if (trx->kind == GPIB_REQ_ALLSPOLL ||
                trx->kind == GPIB_REQ_FINDRQS) {
                /* Poll passes carry STBs, not messages: a stray match must
                 * not terminate the pass. */
                ctx->line.stop_char_hit = false;
            } else {
                a->char_terminated = true;
                finish_action(ctx, GPIB_TERM_COMPLETED, false);
                return;
            }
        }
        if (a->committed >= a->limit) {
            gpib_request_kind_t k = tr_kind(ctx);
            if (k == GPIB_REQ_ALLSPOLL || k == GPIB_REQ_FINDRQS) {
                /* Publish only after AH acceptance. index is always the
                 * confirmed prefix, even if SPD or UNT is interrupted. */
                struct gpib_txn_record *tr = &ctx->txn[a->txn_slot];
                uint8_t stb = a->data[0];
                tr->poll.results[tr->poll.index++] = stb;
                bool found = k == GPIB_REQ_FINDRQS && (stb & 0x40u);
                ctx->line.seq = (uint8_t)((found || tr->poll.index == tr->poll.count)
                                    ? GPIB_LSEQ_EPILOGUE : GPIB_LSEQ_POLL_ADDR);
                ctx->line.cmd_pos = ctx->line.post_pos = 0;
                ctx->line.tcs = gpib_lineexec_can_sync(ctx);
                ctx->line.we_drive_atn = true;
                sh_reset(ctx);
                return;
            }
            if (ctx->line.n_post > 0) {
                /* Serial poll: the STB is in; acknowledge it to the source
                 * (release NDAC) BEFORE the epilogue re-asserts ATN --- the
                 * instrument's SH must see DAC to finish its byte. */
                {
                    req.nrfd = !out.rfd_true;
                    req.ndac = !out.dac_true;
                    gpib_lineexec_drive_out(ctx, &req);
                }
                ctx->line.seq = (uint8_t)GPIB_LSEQ_EPILOGUE;
                ctx->line.post_pos = 0;
                ctx->line.tcs = gpib_lineexec_can_sync(ctx);
                ctx->line.we_drive_atn = true;
                sh_reset(ctx);
                return;
            }
            finish_action(ctx, GPIB_TERM_COMPLETED, false);
            return;
        }
    } else if (!listen_cmds && ctx->line.rx_holdoff > 0) {
        ctx->line.rx_holdoff--;
    }
    if (listen_cmds && !snap->atn) {
        /* The external controller released ATN: bus is ours again. */
        ctx->line.seq = (uint8_t)GPIB_LSEQ_IDLE;
        reset_ah(ctx);
        apply_release(ctx);
        return;
    }
    memset(&req, 0, sizeof(req));
    req.nrfd = !out.rfd_true;
    req.ndac = !out.dac_true;
    req.ifc = ctx->line.sc_ifc;
    req.ren = ctx->line.sc_ren;
    gpib_lineexec_drive_out(ctx, &req);
}

/* Push one device-function event (DCAS/DTAS/RL change). Overflow is a
 * mandatory-delivery VIOLATION (RL/DC/DT extract 4.5: never silently
 * drop): latch a fault, keep counting for the snapshot evidence. */
static void df_push(struct gpib_context *ctx, gpib_df_event_kind_t kind,
    uint8_t origin, uint8_t rl_state, uint64_t now_us) {
    ctx->df_evt[ctx->df_evt_head].kind = (uint8_t)kind;
    ctx->df_evt[ctx->df_evt_head].origin = origin;
    ctx->df_evt[ctx->df_evt_head].rl_state = rl_state;
    ctx->df_evt_head = (ctx->df_evt_head + 1u) % GPIB_CFG_DF_EVENTS;
    if (ctx->df_evt_count < GPIB_CFG_DF_EVENTS) {
        ctx->df_evt_count++;
        RES(gpib_res_events(ctx));
        return;
    }
    ctx->df_evt_dropped++;
    RES(gpib_res_drop(ctx, true));
    if (!ctx->fault_latched) {
        MON_CAPTURE(ctx, GPIB_TERM_FAULT, GPIB_FAULT_DF_EVENT_LOST, -1);
        ctx->fault_latched = true;
        ctx->fault_code = GPIB_FAULT_DF_EVENT_LOST;
        ctx->first_fault_us = now_us;
        ctx->last_update_us = now_us;
    }
}

/* Consume rtl exactly once per sample. Only the accepting path has
 * both the current ACDS event and the address state for this byte. */
static void df_step(struct gpib_context *ctx, const gpib_line_snap_t *snap,
    const gpib_ifcmd_t *accepted) {
    const gpib_listener_t *ln = &ctx->line.ln;
    bool lads = ln->state == GPIB_L_LADS;
    bool cmd_valid = snap->atn && accepted != NULL;
    gpib_ifcmd_t cmd = { 0 };
    if (cmd_valid) {
        cmd = *accepted;
    }
    gpib_rl_in_t rin;
    gpib_rl_out_t rout;
    gpib_dc_in_t din;
    gpib_dc_out_t dout;
    gpib_dt_in_t tin;
    gpib_dt_out_t tout;

    memset(&rin, 0, sizeof(rin));
    rin.ren = snap->ren;
    rin.rtl = ctx->rtl_pulse;
    rin.lads = lads;
    rin.cmd_valid = cmd_valid;
    rin.cmd = cmd;
    /* Fig. 10: LADS persists across GTL and other listeners' addresses.
     * Test the current event separately. For LE, LPAS survives SCG,
     * so its value is unchanged by the SAD that we just accepted. */
    if (cmd_valid && cmd.cls == GPIB_CMD_MLA &&
        (ln->secondary_capable || cmd.arg != ln->own_primary)) {
        rin.cmd.cls = GPIB_CMD_UNDEFINED;
    } else if (cmd_valid && cmd.cls == GPIB_CMD_SECONDARY &&
               ln->secondary_capable && ln->sec == GPIB_L_LPAS &&
               cmd.arg == ln->own_secondary) {
        rin.cmd.cls = GPIB_CMD_MLA;
    }
    ctx->rtl_pulse = false; /* one-shot consumption */
    gpib_rl_step(&ctx->rl, &rin, &rout);
    MON_EDGE(ctx, RL, rl.state, !rin.ren ? GPIB_WHY_REN_RELEASE :
        rin.cmd_valid && (rin.cmd.cls == GPIB_CMD_LLO || rin.cmd.cls == GPIB_CMD_GTL ||
        rin.cmd.cls == GPIB_CMD_MLA) ? GPIB_WHY_COMMAND + rin.cmd.cls : GPIB_WHY_RTL);
    if (rout.changed) {
        df_push(ctx, GPIB_DF_REMOTE_STATE, 0, (uint8_t)rout.entered,
            snap->now_us);
    }

    /* byte_valid marks entry only. While T3 is pending the same
     * command remains in ACDS. Keep DCAS/DTAS without a second event. */
    if (!cmd_valid && snap->atn && ctx->line.ah.state == GPIB_AH_ACDS) {
        return;
    }
    memset(&din, 0, sizeof(din));
    din.acds = cmd_valid;
    din.dcl = cmd_valid && cmd.cls == GPIB_CMD_DCL;
    din.sdc = cmd_valid && cmd.cls == GPIB_CMD_SDC;
    din.lads = lads;
    gpib_dc_step(&ctx->dc, &din, &dout);
    MON_EDGE(ctx, DC, dc.state, dout.clear_pulse ? GPIB_WHY_COMMAND + cmd.cls : GPIB_WHY_ACDS_END);
    if (dout.clear_pulse) {
        if (ctx->device_module) gpib_auto_clear(ctx, false);
        df_push(ctx, GPIB_DF_CLEAR,
            din.dcl ? 0x14u : 0x04u, 0, snap->now_us);
    }

    memset(&tin, 0, sizeof(tin));
    tin.get = cmd_valid && cmd.cls == GPIB_CMD_GET;
    tin.lads = lads;
    tin.acds = cmd_valid;
    gpib_dt_step(&ctx->dt, &tin, &tout);
    MON_EDGE(ctx, DT, dt.state, ctx->dt.state == GPIB_DT_DTAS ?
        GPIB_WHY_COMMAND + GPIB_CMD_GET : GPIB_WHY_ACDS_END);
    if (tout.trigger_pulse) {
        /* The owner delivers GET to Module E. Retire queued bytes now,
         * before the next MTA can use the interrupted response. */
        if (ctx->device_module && ctx->device_module->resp_len &&
            !gpib_aad_active(ctx) && !gpib_4882_holdoff(ctx->device_module))
            gpib_discard_responses(ctx);
        df_push(ctx, GPIB_DF_TRIGGER, 0, 0, snap->now_us);
    }
}

static void restart_hold(gpib_controller_t *c, uint64_t start) {
    c->main_start_us = start;
    c->main_deadline = start + c->main_dur_us;
}

/* Controller function groups: stepped once per bus exchange with the
 * observed facts; TCT reception pulses CIDS -> CADS on a controller-role
 * core whose talker is addressed ([P] wiring of the C FSM). An active
 * controller with nothing dispatched holds ATN (its bus, per CACS). */
static void ctrl_fsm_step(struct gpib_context *ctx,
    const gpib_line_snap_t *snap) {
    gpib_c_in_t in;
    gpib_c_out_t out;
    memset(&in, 0, sizeof(in));
    /* Table 37 note 6: when seizing with IFC, continue to wait in
     * CADS until our own IFC is removed, even if ATN already fell. */
    in.atn = snap->atn || (ctx->line.ctrl.main == GPIB_C_CADS &&
                           (ctx->line.sc_ifc || snap->ifc));
    in.ifc = snap->ifc;
    in.srq = snap->srq;
    in.tads = ctx->line.addr.tads;
    in.tcs = ctx->line.tcs;
    in.anrs = ctx->line.ah.state == GPIB_AH_ANRS && !snap->dav;
    in.sdys = ctx->line.sh.state == GPIB_SH_SDYS;
    in.strs = ctx->line.sh.state == GPIB_SH_STRS;
    in.send_tct = ctx->line.send_tct && in.strs;
    in.now_us = snap->now_us;
    in.t6_us = GPIB_CFG_T6_SETTLE_US;
    in.t7_us = 2u;
    in.t8_us = GPIB_CFG_T8_STRICT_US; /* strictly > 100 us (F14) */
    /* A 1 MHz counter can round an interval up by almost 1 us.
     * Reserve three ticks for the 1.5 us open-collector holds. */
    in.t9_us = 3u;
    in.t10_us = 3u;
    /* F02: local control requests derived from the SEQUENCER PHASE, so
     * the C model tracks the wire the sequencer already drives.
     * gts: a data phase released ATN (CACS -> CSBS standby).
     * tca: non-listener takeover. Never race tcs with this path.
     * rpp: the parallel poll IDY window (CACS -> CPWS -> CPPS). */
    in.gts = (ctx->line.seq == (uint8_t)GPIB_LSEQ_DATA_TX ||
              ctx->line.seq == (uint8_t)GPIB_LSEQ_DATA_RX ||
              ctx->line.seq == (uint8_t)GPIB_LSEQ_FINDLSTN_PROBE) &&
             !ctx->line.we_drive_atn;
    /* A phase may request takeover one exchange before ATN is
     * driven. Anchor T7 to the observed assertion. */
    in.tca = !in.tcs && ctx->line.we_drive_atn && snap->atn;
    in.rpp = ctx->line.seq == (uint8_t)GPIB_LSEQ_PPOLL_IDY &&
             ctx->line.idy_rounds != 0;
#if GPIB_CFG_ROLE == GPIB_ROLE_CONTROLLER
    in.tct_received = ctx->line.ctrl_tct_pulse;
#endif
    ctx->line.ctrl_tct_pulse = false;
    /* System controller authority (C1) is static; the IFC/REN driver
     * groups take their local requests from the API surfaces. */
    in.rsc = ctx->system_controller;
    /* drive() may have advanced the clock since snap. Do not compare
     * an older sample with the new IFC edge as if time had wrapped. */
    in.sic = ctx->ifc_request || ctx->line.ifc_rose ||
             (ctx->line.sc_ifc && !ctx->line.sc_ifc_last);
    ctx->line.ifc_rose = false;
    /* 16.2.8: defer REN edges until our IFC pulse is off the bus. */
    in.sre = (in.sic || ctx->line.sc_ifc || ctx->line.sc_ifc_last)
                 ? ctx->line.sc_ren : ctx->ren_request;
    /* A quick off/on request can arrive before the first physical
     * REN release. Start the SRNS interval on released readback. */
    if (!ctx->line.sc_ren && snap->ren) in.sre = false;
    gpib_controller_t *c = &ctx->line.ctrl;
    gpib_c_state_t before = c->main;
    gpib_controller_step(c, &in, &out);
    MON_EDGE(ctx, C, line.ctrl.main, gpib_monitor_c(ctx, &in));
    MON_EDGE(ctx, C_SC, line.ctrl.sc, in.rsc ? GPIB_WHY_SYSTEM_ON : GPIB_WHY_SYSTEM_OFF);
    MON_EDGE(ctx, C_SRQ, line.ctrl.srq, in.srq ? GPIB_WHY_SRQ_ON : GPIB_WHY_SRQ_OFF);
    MON_EDGE(ctx, C_IFC, line.ctrl.ifc, !in.rsc ? GPIB_WHY_SYSTEM_OFF :
        in.sic ? GPIB_WHY_SIC : ctx->monitor.current[GPIB_FSM_C_IFC] == GPIB_C_SIAS ?
        GPIB_WHY_T8 : GPIB_WHY_SYSTEM_ON);
    MON_EDGE(ctx, C_REN, line.ctrl.ren, !in.rsc ? GPIB_WHY_SYSTEM_OFF :
        in.sre ? GPIB_WHY_T8 : GPIB_WHY_SRE_OFF);
    if ((before == GPIB_C_CPWS || before == GPIB_C_CPPS) &&
        c->main == GPIB_C_CAWS) {
        /* IDY has just been released. T9 excludes the release latency. */
        restart_hold(c, ctx->port->now_us(ctx->port->user));
    }
    if (out.lost_cic) {
        ctx->line.tcs = false;
        ctx->line.tcs_guard_invalid = false;
        ctx->line.we_drive_atn = false;
        ctx->line.send_tct = false;
    }
    if (out.cic) {
        ctx->line.cic_once = true; /* ever held CIC: TCT-away is sticky */
    }
    if (out.ifc_assert && !ctx->line.sc_ifc) {
        /* Our SC pulse also idles our own T/L/SP. It does not abort
         * the controller action that requested the pulse. */
        reset_ifc_handshake(ctx);
        ctx->line.rx_session_open = false;
        ctx->line.rx_stop_hold = false;
        address_step(ctx, false, true, NULL);
    }
    if (ctx->line.ctrl.ifc == GPIB_C_SIAS) {
        /* One-shot pulse request: consumed once the driver group entered
         * SIAS; the mandatory T8 hold is the FSM's own timer. */
        ctx->ifc_request = false;
    }
    /* Publish the SC line state for the sequencer's drive calls to OR in;
     * the CIC ATN-hold also merges here when idle. */
    ctx->line.sc_ifc = out.ifc_assert;
    ctx->line.sc_ren = out.ren_assert;
}

/* Forward: the idle poll reuses the device observation step. */
static void dev_wait_step(struct gpib_context *ctx,
    const gpib_line_snap_t *snap);

static bool external_ifc_reset(struct gpib_context *ctx,
    const gpib_line_snap_t *snap);

/* SR service request evaluation (F18): runs on EVERY bus round -- idle
 * observation, command phases and active data exchanges alike. rsv is
 * synchronized by the 488.2 status model or set directly by the owner;
 * SPAS comes from the talker pair. One call per round, never more. */
static void sr_round_eval(struct gpib_context *ctx) {
    if (gpib_aad_active(ctx)) return; /* preserve the normal request latch */
    gpib_sr_in_t sin;
    gpib_sr_out_t sout;
    sin.rsv = ctx->device_rsv;
    /* A controller in standby cannot be the target of its own poll. */
    sin.spas = ctx->line.ctrl.main == GPIB_C_CIDS && ctx->line.tk.state == GPIB_T_SPAS;
    gpib_sr_step(&ctx->sr, &sin, &sout);
    MON_EDGE(ctx, SR, sr.state, sout.rqs ? GPIB_WHY_SERIAL_POLL :
        sin.rsv ? GPIB_WHY_RSV : GPIB_WHY_REQUEST_CLEARED);
    /* 488.2 11.3.3: entering APRS consumes the request. RQS is held
     * by SR itself throughout SPAS. A second reason waits for APRS exit
     * with rsv LOW, otherwise the 488.1 machine cannot leave APRS. */
    if (ctx->sr_mode == GPIB_RSV_SRAS && sout.rqs) {
        ctx->sr_mode = GPIB_RSV_SRIS;
        ctx->device_rsv = false;
    } else if (ctx->sr_mode == GPIB_RSV_SRWS && !sout.rqs) {
        ctx->sr_mode = GPIB_RSV_SRAS;
        ctx->device_rsv = true;
    }
}

/* Shared by active requests and idle completion after cancel/timeout.
 * No payload, txn or block may be accessed here. AH alone decides the
 * AWNS -> ANRS boundary. The C state drives ATN on this same sample. */
static void sync_step(struct gpib_context *ctx, const gpib_line_snap_t *snap) {
    gpib_controller_t *c = &ctx->line.ctrl;
    gpib_c_state_t before = c->main;
    gpib_ah_in_t in = { .atn = snap->atn, .dav = snap->dav,
        .lads = true, .tcs = true, .now_us = snap->now_us };
    gpib_ah_out_t ah;
    gpib_ah_step(&ctx->line.ah, &in, &ah);
    MON_EDGE(ctx, AH, line.ah.state, gpib_monitor_ah(ctx, in.atn));
    /* A late DAV or missing ATN readback must never shorten a guard. */
    bool invalid = (before == GPIB_C_CSHS && snap->dav) ||
                   (before == GPIB_C_CSWS && !snap->atn);
    if (invalid || ctx->line.tcs_guard_invalid)
        restart_hold(c, snap->now_us);
    ctx->line.tcs_guard_invalid = invalid;
    ctrl_fsm_step(ctx, snap);
    if (c->main == GPIB_C_CAWS) {
        ctx->line.tcs = false;
        reset_ah(ctx);
    }
    gpib_line_drive_t req = { .atn = controller_atn(ctx),
        .nrfd = ctx->line.tcs && !ah.rfd_true,
        .ndac = ctx->line.tcs && !ah.dac_true };
    gpib_lineexec_drive_out(ctx, &req);
    /* Neither scheduling nor drive callback latency counts as
     * settling time after the actual transition. */
    if (before != c->main && (c->main == GPIB_C_CSHS ||
        c->main == GPIB_C_CSWS || c->main == GPIB_C_CAWS))
        restart_hold(c, ctx->port->now_us(ctx->port->user));
}

static void observe_srq(struct gpib_context *ctx, bool asserted) {
    if (asserted && !ctx->line.srq_seen) ctx->line.srq_pending = true;
    ctx->line.srq_seen = asserted;
}

void gpib_lineexec_poll_idle(struct gpib_context *ctx) {
    gpib_line_snap_t snap;
    if (!ctx->port->read_lines(ctx->port->user, &snap)) {
        GPIB_DIAG_SAMPLE(ctx, NULL);
        return;
    }
    GPIB_DIAG_SAMPLE(ctx, &snap);
    ctx->line.sample_valid = true;
    observe_srq(ctx, snap.srq);
    /* F01: an idle device restarts its interface functions on an
     * external IFC too; the round continues in the reset state (AH in
     * AIDS drives passive lines, exactly the post-IFC wire picture). */
    (void)external_ifc_reset(ctx, &snap);
    if (ctx->line.tcs) {
        address_step(ctx, snap.atn, snap.ifc, NULL);
        sr_round_eval(ctx);
        df_step(ctx, &snap, NULL);
        sync_step(ctx, &snap);
        return;
    }
    if (ctx->line.seq == (uint8_t)GPIB_LSEQ_IDLE ||
        ctx->line.seq == (uint8_t)GPIB_LSEQ_DEV_WAIT) {
        /* Idle device observation: handshake ATN command bytes (service
         * channel continuity) even with no pending exchange action. */
        dev_wait_step(ctx, &snap);
    }
    ctrl_fsm_step(ctx, &snap);
}

/* Device role: wait for the external controller. ATN command bytes are
 * handshaken via AH (T3), decoded and fed into the addressing engine and
 * the device T/L FSMs; device commands go to the service channel. When
 * ATN releases and our talker/listener is addressed, the pending action
 * enters the regular DATA_TX/DATA_RX phases. */
static void dev_wait_step(struct gpib_context *ctx,
    const gpib_line_snap_t *snap) {
    struct gpib_action *a = &ctx->action;
    gpib_ah_in_t in;
    gpib_ah_out_t out;
    gpib_line_drive_t req;
    memset(&in, 0, sizeof(in));
    /* Resolve SPAS before sampling rsv. A request appearing during a
     * negative poll must wait for the next poll (2.7.3, Fig. 9). */
    if (snap->atn) {
        /* ATN terminates a device receive hold BEFORE the command
         * branch returns. Otherwise an unlistened DEV_RX sink still
         * asserts NDAC in FINDLSTN and blocks the next data phase. */
        if (ctx->line.ctrl.main == GPIB_C_CIDS) {
            ctx->line.rx_stop_hold = false;
            ctx->line.rx_session_open = false;
        }
        address_atn(ctx);
    } else {
        address_step(ctx, false, snap->ifc, NULL);
    }
    sr_round_eval(ctx);
    if (ctx->spas_tx_active && snap->atn) {
        /* D01 (final audit): an ATN steal aborts any in-flight STB --
         * the SPAS answer branch below returns before the talker can
         * leave on its own (its SH feed hardwires atn=false), so the
         * cancel MUST run ahead of the command-listening branch or the
         * latch survives the steal and injects the stale STB into the
         * next data supply. */
        ctx->spas_tx_active = false;
        apply_release(ctx); /* DAV must fall before the STB leaves DIO. */
        sh_reset(ctx);
    }
    in.atn = snap->atn;
    in.dav = snap->dav;
    in.lads = ctx->line.addr.lads;
    in.lacs = in.lads;
    in.rdy = true; /* idle device: always ready for interface commands */
    in.now_us = snap->now_us;
    in.t3_us = LNX_T3_US;
    if (snap->atn) {
        gpib_ah_step(&ctx->line.ah, &in, &out);
        MON_EDGE(ctx, AH, line.ah.state, gpib_monitor_ah(ctx, in.atn));
        if (!out.byte_valid) {
            pp_sample(ctx, snap, NULL);
            df_step(ctx, snap, NULL);
        }
        if (out.byte_valid) {
            gpib_ifcmd_t cmd = gpib_decode_atn_byte(snap->dio);
            address_step(ctx, true, snap->ifc, &cmd);
            pp_sample(ctx, snap, &cmd);
            if (cmd.cls != GPIB_CMD_MLA && cmd.cls != GPIB_CMD_MTA &&
                cmd.cls != GPIB_CMD_UNL && cmd.cls != GPIB_CMD_UNT &&
                cmd.cls != GPIB_CMD_SECONDARY &&
                cmd.cls != GPIB_CMD_UNDEFINED) {
                /* Device command (GTL/SDC/PPC/GET/TCT/LLO/DCL/PPU/SPE/SPD):
                 * service channel + trace. */
                ctx->dev_evt[ctx->dev_evt_head] = snap->dio;
                ctx->dev_evt_head =
                    (ctx->dev_evt_head + 1u) % GPIB_CFG_DEVICE_EVENTS;
                if (ctx->dev_evt_count < GPIB_CFG_DEVICE_EVENTS) {
                    ctx->dev_evt_count++;
                    RES(gpib_res_events(ctx));
                } else {
                    ctx->dev_evt_dropped++;
                    RES(gpib_res_drop(ctx, false));
                }
                GPIB_TRACE(ctx, GPIB_TRC_DEVICE_CMD, 0, 0, snap->dio);
            }
            if (cmd.cls == GPIB_CMD_TCT &&
                (ctx->line.tk.state == GPIB_T_TADS ||
                 ctx->line.tk.state == GPIB_T_TACS)) {
                /* Another controller passes control to us: legitimate
                 * ONLY when OUR talker was addressed (MTA(own) preceded
                 * TCT) -- a stray 0x09 must not hand us the bus (F16). */
                ctx->line.ctrl_tct_pulse = true;
            }
            df_step(ctx, snap, &cmd);
        }
        memset(&req, 0, sizeof(req));
        req.nrfd = !out.rfd_true;
        req.ndac = !out.dac_true;
        req.srq = (ctx->sr.state == GPIB_SR_SRQS);
        req.ifc = ctx->line.sc_ifc;
        req.ren = ctx->line.sc_ren;
        /* A CIC controller HOLDS ATN even while accepting commands (its
         * own ATN reads back TRUE on the wired-OR bus - without this the
         * drive would oscillate between the command and idle branches).
         * we_drive_atn keeps the hold through a takeover march (the
         * stop-path ATN assert walking CSBS->CAWS->CACS, N11-04). */
        if (controller_atn(ctx)) {
            req.atn = true;
        }
        gpib_lineexec_drive_out(ctx, &req);
        return;
    }
    /* 488.2 5.1.2: an unaddressed device must leave command AH on
     * ATN release, even without a submitted action. Do this before
     * the SPAS and DEV_TX shortcuts. Do not disturb a CIC receive. */
    if (!in.lads && ctx->line.ctrl.main == GPIB_C_CIDS) {
        gpib_ah_step(&ctx->line.ah, &in, &out);
        MON_EDGE(ctx, AH, line.ah.state, gpib_monitor_ah(ctx, in.atn));
    }
    /* Release PPR before any early return into RX, TX or SPAS. */
    pp_sample(ctx, snap, NULL);
    df_step(ctx, snap, NULL);
    /* Integrated device input. Sample at ACDS, act once at AWNS.
     * Drive the comparison result in the very same NDAC release. */
    if (ctx->device_module && ctx->line.ctrl.main == GPIB_C_CIDS &&
        in.lacs) {
        gpib_4882_t *m = ctx->device_module;
        in.rdy = ctx->line.ah.state != GPIB_AH_ACDS &&
                 !gpib_4882_holdoff(m);
        gpib_ah_step(&ctx->line.ah, &in, &out);
        MON_EDGE(ctx, AH, line.ah.state, gpib_monitor_ah(ctx, in.atn));
        if (out.byte_valid) {
            m->aad.dab = snap->dio;
            m->aad.end = snap->eoi;
        }
        if (out.accepted_event) gpib_auto_dab(ctx);
        memset(&req, 0, sizeof(req));
        req.nrfd = !out.rfd_true;
        req.ndac = !out.dac_true;
        gpib_lineexec_drive_out(ctx, &req);
        return;
    }
    if (gpib_aad_active(ctx)) {
        apply_release(ctx);
        return;
    }
    /* Serial poll answer: when the talker is in SPAS (SPE armed us) the
     * next byte we source is the STB with RQS --- before any user supply. */
    if (ctx->line.ctrl.main == GPIB_C_CIDS && !snap->atn && ctx->line.tk.state == GPIB_T_SPAS &&
        !ctx->spas_tx_active) {
        ctx->spas_tx_active = true;
        sh_reset(ctx);
    }
    if (ctx->spas_tx_active &&
        (ctx->line.ctrl.main != GPIB_C_CIDS || ctx->line.tk.state != GPIB_T_SPAS || snap->atn)) {
        /* D01 (final audit): the poll was INTERRUPTED mid-STB (ATN steal,
         * IFC, UNT or takeover -- the talker left SPAS without the byte
         * being accepted, or ATN is asserted and the SPAS branch below
         * would keep stepping the SH with a hardwired atn=false, so the
         * talker can never leave on its own). The old code kept the
         * latch alive: the stale STB was later injected as the FIRST
         * byte of the next data supply (a controller that times out a
         * hung poll and then reads data got 0x62 'D' 'A' 'T' 'A' '!'
         * instead of "DATA!"), and with no repeat poll the TX action
         * could never start. Cancel the phantom: drop the latch and the
         * DIO drivers. */
        ctx->spas_tx_active = false;
        apply_release(ctx); /* DAV must fall before the STB leaves DIO. */
        sh_reset(ctx);
    }
    if (ctx->spas_tx_active) {
        gpib_sh_in_t sin;
        gpib_sh_out_t sout;
        uint8_t stb = (uint8_t)(ctx->device_stb |
            ((ctx->sr.state == GPIB_SR_APRS) ? 0x40u : 0x00u));
        memset(&sin, 0, sizeof(sin));
        sin.atn = false;
        sin.spas = true;
        sin.nba = (ctx->line.sh.state == GPIB_SH_SGNS);
        sin.rfd = !snap->nrfd;
        sin.dac = !snap->ndac;
        sin.now_us = snap->now_us;
        sin.t1_us = GPIB_CFG_T1_SOURCE_US;
        gpib_sh_step(&ctx->line.sh, &sin, &sout);
        MON_EDGE(ctx, SH, line.sh.state, gpib_monitor_sh(ctx));
        if (sout.byte_accepted) {
            ctx->spas_tx_active = false; /* allow a repeat while SPAS persists */
            if (ctx->sr_mode == GPIB_RSV_DIRECT && ctx->sr.state == GPIB_SR_APRS) {
                ctx->device_rsv = false; /* raw 488.1 application */
            }
        }
        {
            gpib_line_drive_t sreq;
            memset(&sreq, 0, sizeof(sreq));
            sreq.dav = sout.dav_requested;
            sreq.srq = (ctx->sr.state == GPIB_SR_SRQS);
            gpib_lineexec_drive_out(ctx, &sreq);
            if (ctx->line.sh.state == GPIB_SH_SGNS) {
                ctx->port->drive_data(ctx->port->user, &stb);
            }
            /* 2.13.3: keep STB and RQS valid through the DAV release,
             * then relinquish DIO before the next controller command. */
            if (sout.byte_accepted || ctx->line.sh.state == GPIB_SH_SIDS ||
                ctx->line.sh.state == GPIB_SH_SIWS) {
                ctx->port->drive_data(ctx->port->user, NULL);
            }
        }
        return;
    }
    bool talk_ready = (ctx->line.tk.state == GPIB_T_TADS ||
                       ctx->line.tk.state == GPIB_T_TACS);
    bool listen_ready = (ctx->line.ln.state == GPIB_L_LADS ||
                         ctx->line.ln.state == GPIB_L_LACS);
    if (a->state == (uint8_t)GPIB_ACTION_ACTIVE &&
        ctx->line.ctrl.main == GPIB_C_CIDS) {
        if (a->kind == (uint8_t)GPIB_ACTION_TX_BLOCK && talk_ready) {
            apply_release(ctx); /* release command NRFD/NDAC in this sample */
            ctx->line.seq = (uint8_t)GPIB_LSEQ_DATA_TX;
            sh_reset(ctx);
            ctx->line.tx_pos = 0;
            return;
        }
        if (a->kind == (uint8_t)GPIB_ACTION_RX_BLOCK && listen_ready) {
            ctx->line.seq = (uint8_t)GPIB_LSEQ_DATA_RX;
            return;
        }
    }
    /* Idle lines: unaddressed acceptor is passive; SRQ reflects SR. */
    memset(&req, 0, sizeof(req));
    req.srq = (ctx->sr.state == GPIB_SR_SRQS);
    req.ifc = ctx->line.sc_ifc;
    req.ren = ctx->line.sc_ren;
    if ((ctx->line.rx_stop_hold || ctx->line.rx_session_open) &&
        !snap->atn) {
        /* F13 (488.2 16.2.6): RECEIVE stop state -- hold NRFD/NDAC TRUE
         * until a control sequence (ATN) or a new action takes over.
         * F05: the same hold expresses READ backpressure between blocks
         * of an OPEN stream: the remote talker waits in SDYS while the
         * application stages the next buffer.
         * AUD-05 (488.1 2.4.3.5, AWNS): after the LAST accepted byte the
         * released NDAC must STAY released until the source drops DAV --
         * NRFD held (not ready) meanwhile. Only then the full stop-state
         * hold (both lines) begins. The accept pulse width is the
         * source's to observe, not ours to cut short. */
        if (ctx->line.ah.state == GPIB_AH_AWNS && !snap->dav) {
            in.rdy = false;
            gpib_ah_step(&ctx->line.ah, &in, &out);
            MON_EDGE(ctx, AH, line.ah.state, gpib_monitor_ah(ctx, in.atn));
        }
        req.nrfd = true;
        req.ndac = ctx->line.ah.state != GPIB_AH_AWNS;
    } else {
        ctx->line.rx_stop_hold = false; /* ATN took the bus: hold ends */
        ctx->line.rx_session_open = false; /* F05: ATN kills the session */
        if (!snap->atn &&
            (ctx->line.ln.state == GPIB_L_LADS ||
             ctx->line.ln.state == GPIB_L_LACS)) {
            /* AUD-08: an ADDRESSED listener with no RX buffer staged is
             * in ANRS (not ready) -- it must hold NRFD/NDAC TRUE: the
             * old passive idle let the CIC's DAV handshakes run away
             * and bytes were lost on the wire. The bus stalls until
             * the application supplies a sink (or is unaddressed). */
            req.nrfd = true;
            req.ndac = true;
        }
    }
    if (ctx->line.ctrl.main != GPIB_C_CIDS) {
        /* H1 (final audit): while the C model is ACTIVE (CACS/CTRS) the
         * idle drive holds ATN on the wire -- 16.2.1/16.2.9: ATN stays
         * asserted until another sequence changes it. The old
         * `action.state == EMPTY` gate released ATN right after every
         * action (model said CACS, wire said 0). After a data phase the
         * model sits in CSBS (gts) and no ATN is held -- correct for an
         * open RECEIVE session (F05). we_drive_atn extends the hold
         * through a takeover march (stop-path ATN assert, N11-04). */
        req.atn = controller_atn(ctx);
    }
    gpib_lineexec_drive_out(ctx, &req);
}

/* FINDLSTN probe sub-phases staged in ctx->line.cmd_pos (normative
 * 488.2 17.6.5: NO data byte is ever transferred). */
enum {
    FL_UNL = 0, /* unlisten the previous candidate */
    FL_MLA,     /* address the current candidate */
    FL_SAD,
    FL_SETTLE,  /* ATN released, wait >= 1.5 ms */
    FL_SAMPLE   /* read the NDAC level: asserted -> a listener exists */
};
enum { FL_PRIMARY, FL_GROUP, FL_INDIVIDUAL, FL_RESTORE };

static void probe_wait(struct gpib_context *ctx, uint64_t now) {
    ctx->line.cmd_pos = FL_SETTLE;
    ctx->line.probe_settle_deadline = now;
    ctx->line.we_drive_atn = false;
    apply_release(ctx);
}

/* A sampled pulse can disappear before the next call. A queued
 * untagged IFC has exactly the same effect on controller ownership. */
static void revoke_on_ifc(struct gpib_context *ctx) {
    if (!ctx->system_controller) {
        ctx->line.tcs = false;
        ctx->line.tcs_guard_invalid = false;
        ctx->line.ctrl.main = GPIB_C_CIDS;
        MON_EDGE(ctx, C, line.ctrl.main, GPIB_WHY_IFC);
        ctx->line.ctrl.main_hold = false;
        ctx->line.ctrl_tct_pulse = false;
        ctx->line.send_tct = false;
        ctx->line.we_drive_atn = false;
    }
}

/* External IFC idles the main T/L and poll states. The independent
 * TPAS/LPAS pairs, SR and PP have no IFC exit. Ignore our own pulse
 * here so it cannot abort the controller's current operation. */
static bool external_ifc_reset(struct gpib_context *ctx,
    const gpib_line_snap_t *snap) {
    /* Our own pulse -- driven NOW or in the PREVIOUS round: the released
     * line still reads TRUE for one exchange on the wired-OR bus, and
     * the C FSM lowers sc_ifc before the drive call catches up. */
    bool own_pulse = ctx->line.sc_ifc || ctx->line.sc_ifc_last;
    if (!snap->ifc || own_pulse) {
        return false;
    }
    gpib_lineexec_external_ifc(ctx);
    return true;
}

void gpib_lineexec_external_ifc(struct gpib_context *ctx) {
#if GPIB_CFG_DIAG_LEVEL > 0
    if (gpib_action_busy(ctx))
        MON_CAPTURE(ctx, GPIB_TERM_IFC, GPIB_FAULT_NONE, -1);
#endif
    /* Shared by a sampled IFC and a queued edge. Save the evidence
     * before resetting SH. An independent SR or PP is not reset. */
    if (gpib_lineexec_byte_pending(ctx))
        ctx->action.last_byte_uncertain = true;
    bool sourcing = ctx->line.sh.state == GPIB_SH_STRS;
    if (ctx->device_module) gpib_auto_clear(ctx, true);
    revoke_on_ifc(ctx);
    reset_ifc_handshake(ctx);
    address_step(ctx, false, true, NULL);
    /* M1/AUD-13: SR and PP are NOT touched by IFC (only pon is). */
    ctx->line.rx_session_open = false;
    ctx->line.rx_stop_hold = false;
    ctx->spas_tx_active = false;
    if (gpib_line_mode(ctx)) {
        /* Sampled and queued IFC take the same path. Do not disturb
         * a listener's handshake by emitting a source release there. */
        if (sourcing) apply_release(ctx);
        else ctx->port->drive_data(ctx->port->user, NULL);
    }
}

void gpib_lineexec_step(struct gpib_context *ctx) {
    struct gpib_action *a = &ctx->action;
    gpib_line_snap_t snap;
    if (!ctx->port->read_lines(ctx->port->user, &snap)) {
        GPIB_DIAG_SAMPLE(ctx, NULL);
        return; /* port could not sample: no progress this step */
    }
    GPIB_DIAG_SAMPLE(ctx, &snap);
    ctx->line.sample_valid = true;
    observe_srq(ctx, snap.srq);
    /* F01: external IFC has priority over every data/command logic: the
     * in-flight exchange is aborted with the IFC terminal cause (the
     * last byte fate is unproven) and the IFC-sensitive functions reset. The
     * own-pulse guard (including the trailing-edge round) lives INSIDE
     * external_ifc_reset: only its verdict may terminate the action. */
    if (external_ifc_reset(ctx, &snap) &&
        a->state == (uint8_t)GPIB_ACTION_ACTIVE) {
        /* IFC does not mask a simultaneous request. The controller's
         * SRQ monitor and the local SR both see this sample. */
        sr_round_eval(ctx);
        finish_action(ctx, GPIB_TERM_IFC, false);
        ctrl_fsm_step(ctx, &snap);
        return;
    }
    /* DEV_WAIT handles T/L and SR together, then feeds DF on the
     * current AH sample. LISTEN_CMDS also feeds DF only after AH. */
    if (ctx->line.seq != (uint8_t)GPIB_LSEQ_DEV_WAIT) {
        if (snap.atn) {
            address_atn(ctx);
        } else if ((ctx->line.seq == (uint8_t)GPIB_LSEQ_DATA_TX ||
                    ctx->line.seq == (uint8_t)GPIB_LSEQ_DATA_RX) &&
                   (ctx->line.tk.state == GPIB_T_TADS ||
                    ctx->line.ln.state == GPIB_L_LADS)) {
            address_step(ctx, false, false, NULL);
        }
        sr_round_eval(ctx);
        if (ctx->line.seq != (uint8_t)GPIB_LSEQ_LISTEN_CMDS) {
            df_step(ctx, &snap, NULL); /* observe REN even during data */
        }
    }
    /* Stop latch / deadline already latched a cause: end at this boundary. */
    if (a->state == (uint8_t)GPIB_ACTION_ACTIVE &&
        a->stop_cause != (uint8_t)GPIB_TERM_NONE &&
        ctx->line.seq != (uint8_t)GPIB_LSEQ_IDLE) {
        gpib_term_reason_t cause = (gpib_term_reason_t)a->stop_cause;
        finish_action(ctx, cause, false);
        return;
    }
    if (ctx->line.tcs) {
        sync_step(ctx, &snap);
        return;
    }
    switch (ctx->line.seq) {
    case GPIB_LSEQ_TAKE_CONTROL:
        apply_release_hold_atn(ctx);
        if (ctx->line.ctrl.main == GPIB_C_CACS && snap.atn) {
            ctx->line.we_drive_atn = true;
            finish_action(ctx, GPIB_TERM_COMPLETED, false);
        }
        break;
    case (uint8_t)GPIB_LSEQ_DATA_START: {
        /* Drop our own ATN before looking for an external takeover.
         * Preserve the accept pulse of a preceding receive fragment. */
        bool rx = section_rx(tr_kind(ctx));
        gpib_line_drive_t req = { .nrfd = rx,
            .ndac = rx && (ctx->line.ah.state != GPIB_AH_AWNS || !snap.dav) };
        gpib_lineexec_drive_out(ctx, &req);
        ctx->line.seq = (uint8_t)(rx ? GPIB_LSEQ_DATA_RX : GPIB_LSEQ_DATA_TX);
        break;
    }
    case (uint8_t)GPIB_LSEQ_WAIT_REN: {
        bool enable = tr_kind(ctx) != GPIB_REQ_ENABLE_LOCAL;
        ctx->ren_request = enable;
        gpib_line_drive_t req = { .atn = controller_atn(ctx) };
        /* A wired-OR sample includes the peer's outputs. Replay only
         * our own idle handshake, never the sampled bus levels. */
        if (!ctx->line.n_cmds) {
            req.nrfd = ctx->line.last_nrfd;
            req.ndac = ctx->line.last_ndac;
        }
        if (ctx->line.rx_stop_hold && !snap.atn) {
            req.nrfd = true;
            req.ndac = !snap.dav;
        }
        gpib_lineexec_drive_out(ctx, &req);
        if (ctx->line.sc_ren == enable && snap.ren == enable) {
            if (ctx->line.n_cmds) {
                ctx->line.we_drive_atn = true;
                ctx->line.seq = (uint8_t)GPIB_LSEQ_CMD;
            } else {
                finish_action(ctx, GPIB_TERM_COMPLETED, false);
            }
        }
        break;
    }
    case (uint8_t)GPIB_LSEQ_RESET_REN:
    case (uint8_t)GPIB_LSEQ_RESET_IFC: {
        /* 488.2 17.1: ENABLE REMOTE, fresh SEND IFC, then DCL.
         * Keep sampling even when no handshake is taking place. */
        gpib_line_drive_t req = { .atn = controller_atn(ctx),
            .nrfd = ctx->line.last_nrfd, .ndac = ctx->line.last_ndac };
        gpib_lineexec_drive_out(ctx, &req);
        if (ctx->line.seq == (uint8_t)GPIB_LSEQ_RESET_REN) {
            if (ctx->line.sc_ren && snap.ren && !snap.ifc &&
                !ctx->ifc_request && !ctx->line.sc_ifc) {
                ctx->ifc_request = true;
                ctx->line.seq = (uint8_t)GPIB_LSEQ_RESET_IFC;
            }
        } else if (!ctx->ifc_request && !ctx->line.sc_ifc && !snap.ifc) {
            ctx->line.we_drive_atn = true;
            ctx->line.seq = (uint8_t)GPIB_LSEQ_CMD;
        }
        break;
    }
    case (uint8_t)GPIB_LSEQ_CMD:
        sh_phase(ctx, &snap, true, ctx->line.cmds, ctx->line.n_cmds,
            &ctx->line.cmd_pos, false);
        break;
    case (uint8_t)GPIB_LSEQ_EPILOGUE:
        sh_phase(ctx, &snap, true, ctx->line.post, ctx->line.n_post,
            &ctx->line.post_pos, false);
        break;
    case (uint8_t)GPIB_LSEQ_DATA_TX_PENDING: {
        /* 17.1.5: one SEND addressed to the whole list. */
        struct gpib_txn_record *tr = &ctx->txn[a->txn_slot];
        sh_phase(ctx, &snap, true, ctx->line.cmds, ctx->line.n_cmds,
            &ctx->line.cmd_pos, false);
        if (ctx->line.cmd_pos == ctx->line.n_cmds &&
            ctx->line.sh.state == GPIB_SH_SWNS) {
            if (tr->reset.index < tr->reset.count) {
                reset_setup(ctx, tr);
                break;
            }
            ctx->line.seq = (uint8_t)GPIB_LSEQ_DATA_TX;
            ctx->line.we_drive_atn = false;
            apply_release(ctx);
            sh_reset(ctx);
            ctx->line.tx_pos = 0;
        }
        break;
    }
    case (uint8_t)GPIB_LSEQ_DATA_TX:
        if (snap.atn && !ctx->line.we_drive_atn) {
            MON_CAPTURE(ctx, GPIB_TERM_PHASE_INTERRUPTED, GPIB_FAULT_NONE, -1);
            /* Deliver loss of TACS to SH before retiring the action.
             * STRS and SWNS both enter SIWS, only STRS is unproven. */
            gpib_sh_in_t lost = { .atn = true };
            gpib_sh_out_t out;
            gpib_sh_step(&ctx->line.sh, &lost, &out);
            MON_EDGE(ctx, SH, line.sh.state, gpib_monitor_sh(ctx));
            bool dev = ctx->txn[a->txn_slot].kind == GPIB_REQ_DEV_TX ||
                       ctx->txn[a->txn_slot].kind == GPIB_REQ_DEV_RX;
            if (!dev) {
                reset_ah(ctx);
            }
            finish_action(ctx, GPIB_TERM_PHASE_INTERRUPTED, false);
            pp_sample(ctx, &snap, NULL); /* ATN steal may itself be IDY */
            ctrl_fsm_step(ctx, &snap);
            /* F15: finish_action resets seq to IDLE -- re-establish the
             * observer state AFTER it, or the steal leaves the sequencer
             * deaf to the usurper's command stream. */
            ctx->line.seq = (uint8_t)(dev ? GPIB_LSEQ_DEV_WAIT
                                          : GPIB_LSEQ_LISTEN_CMDS);
            return;
        }
        {
            size_t wire = a->len;
            bool eoi = true;
            if (tr_kind(ctx) == GPIB_REQ_SEND ||
                tr_kind(ctx) == GPIB_REQ_SEND_DATA_BYTES) {
                uint8_t term = ctx->txn[a->txn_slot].multi.term;
                if (term == GPIB_SEND_NL_END) ++wire;
                eoi = term != GPIB_SEND_NULL;
            }
            if (!wire) {
                finish_action(ctx, GPIB_TERM_COMPLETED, false);
                break;
            }
            sh_phase(ctx, &snap, false, a->data, wire, &ctx->line.tx_pos, eoi);
        }
        if (ctx->line.sh.state == GPIB_SH_SIWS) {
            /* SH lost its role asynchronously (ATN seen by the FSM):
             * the in-flight byte fate is unproven (PHASE_INTERRUPTED). */
            bool in_flight = ctx->line.sh.in_flight;
            bool dev = ctx->txn[a->txn_slot].kind == GPIB_REQ_DEV_TX ||
                       ctx->txn[a->txn_slot].kind == GPIB_REQ_DEV_RX;
            if (!dev) {
                reset_ah(ctx);
            }
            if (in_flight) {
                a->last_byte_uncertain = true;
            }
            finish_action(ctx, GPIB_TERM_PHASE_INTERRUPTED, false);
            /* F15: same re-establishment after the finish overwrite. */
            ctx->line.seq = (uint8_t)(dev ? GPIB_LSEQ_DEV_WAIT
                                          : GPIB_LSEQ_LISTEN_CMDS);
        }
        break;
    case (uint8_t)GPIB_LSEQ_PPOLL_IDY: {
        /* PERFORM PARALLEL POLL (16.15): assert ATN+EOI, hold for T6,
         * then read the PPR byte and release. AUD-14: T6 is a TIME
         * bound (Table 39, >= 2 us), not a round counter -- a frozen
         * clock must stall the poll (no result), a fast clock must not
         * shorten the settle. The rounds cap only guards a runaway. */
        if (ctx->line.ctrl.main == GPIB_C_CSBS ||
            ctx->line.ctrl.main == GPIB_C_CSWS) {
            gpib_line_drive_t req = { .atn = true };
            gpib_lineexec_drive_out(ctx, &req);
            break;
        }
        /* Require one continuous observed IDY window. Re-drive after
         * a missing readback, retaining the runaway bound. */
        bool restart = !ctx->line.idy_rounds || !snap.atn || !snap.eoi;
        if (restart || (snap.now_us - ctx->line.idy_start_us) <
                (uint64_t)GPIB_CFG_T6_SETTLE_US) {
            if (ctx->line.idy_rounds >= 100000u) {
                /* A07 (independent audit): the round cap guards a
                 * runaway, but a count overflow is NOT proof of a
                 * settled T6 -- a frozen or dead port clock must fail
                 * the poll, never fabricate a successful PPR read. */
                ctx->line.idy_rounds = 0;
                finish_action(ctx, GPIB_TERM_FAULT, false);
                break;
            }
            gpib_line_drive_t sreq;
            memset(&sreq, 0, sizeof(sreq));
            sreq.atn = true;
            sreq.eoi = true;
            sreq.ren = ctx->line.sc_ren;
            gpib_lineexec_drive_out(ctx, &sreq);
            ctx->line.idy_rounds++;
            if (restart) {
                /* Do not feed a pre-drive sample to a post-drive timer. */
                if (ctx->line.ctrl.main == GPIB_C_CPWS)
                    restart_hold(&ctx->line.ctrl, snap.now_us);
                ctrl_fsm_step(ctx, &snap);
                ctx->line.idy_start_us = ctx->port->now_us(ctx->port->user);
                restart_hold(&ctx->line.ctrl, ctx->line.idy_start_us);
                return;
            }
            break;
        }
        /* Read the PPR byte: the DIO lines carry the wired-OR of all
         * configured PP devices that matched their sense bit.
         * L-01 (final static audit): NO bare apply_release here -- it
         * drives atn=0 for one round before finish_action's hold puts
         * it back (a 16.2.1 violation: ATN stays until the next
         * sequence). Let finish_action route through release_hold_atn,
         * which holds ATN while the C model is active. */
        /* Latch CPPS while IDY is still asserted. The common step
         * after finish_action observes rpp=false and starts T9. */
        ctrl_fsm_step(ctx, &snap);
        ctx->txn[a->txn_slot].poll_byte = snap.dio;
        ctx->line.idy_rounds = 0;
        finish_action(ctx, GPIB_TERM_COMPLETED, false);
        break;
    }
    case (uint8_t)GPIB_LSEQ_FINDLSTN_PROBE: {
        /* FINDLSTN (488.2 17.6.5, NORMATIVE): per candidate, UNL +
         * MLA(addr) with ATN, then ATN FALSE, a settle of at least
         * 1.5 ms, and a READ of NDAC: an addressed listener's acceptor
         * holds NDAC asserted (ANRS); nobody addressed -> every AH is
         * in AIDS with passive lines. NO DAB is ever sourced: the old
         * probe byte opened a two-talker DIO conflict whenever a
         * previous talker still had an unconsumed reply (final-audit
         * blocker, reproduced by the chaos stress). The sub-phase is
         * staged in ctx->line.cmd_pos (FL_*); the epilogue
         * (probe_index >= probe_count) sends a final UNL. */
        struct gpib_txn_record *tr = &ctx->txn[a->txn_slot];
        uint8_t byte = 0;
        size_t pos = 0;
        bool atn_phase;
        if (tr->probe.index >= tr->probe.count) {
            /* Epilogue: UNL so the last-present listener does not stay
             * addressed after the scan. */
            byte = GPIB_UNL_BYTE; /* UNL */
            atn_phase = true;
            ctx->line.we_drive_atn = true;
            sh_phase(ctx, &snap, atn_phase, &byte, 1, &pos, false);
            if (pos == 1 && ctx->line.sh.state == GPIB_SH_SWNS) {
                finish_action(ctx, GPIB_TERM_COMPLETED, false);
            }
            break;
        }
        if (ctx->line.cmd_pos == (uint8_t)FL_UNL) {
            byte = GPIB_UNL_BYTE;
            atn_phase = true;
            ctx->line.we_drive_atn = true;
            sh_phase(ctx, &snap, atn_phase, &byte, 1, &pos, false);
            if (pos == 1 && ctx->line.sh.state == GPIB_SH_SWNS) {
                ctx->line.cmd_pos = (uint8_t)FL_MLA;
                sh_reset(ctx);
            }
            break;
        }
        if (ctx->line.cmd_pos == (uint8_t)FL_MLA) {
            byte = gpib_mk_mla(tr->probe.addrs[tr->probe.index]);
            atn_phase = true;
            ctx->line.we_drive_atn = true;
            sh_phase(ctx, &snap, atn_phase, &byte, 1, &pos, false);
            if (pos == 1 && ctx->line.sh.state == GPIB_SH_SWNS) {
                if (tr->probe.mode == FL_PRIMARY) {
                    probe_wait(ctx, snap.now_us);
                } else {
                    if (tr->probe.mode == FL_RESTORE) {
                        ++tr->probe.index;
                        tr->probe.mode = FL_PRIMARY;
                        ctx->line.cmd_pos = FL_UNL;
                    } else {
                        ctx->line.cmd_pos = FL_SAD;
                    }
                    sh_reset(ctx);
                }
            }
            break;
        }
        if (ctx->line.cmd_pos == FL_SAD) {
            byte = gpib_mk_sad(tr->probe.sad);
            ctx->line.we_drive_atn = true;
            sh_phase(ctx, &snap, true, &byte, 1, &pos, false);
            if (pos == 1 && ctx->line.sh.state == GPIB_SH_SWNS) {
                if (tr->probe.mode == FL_GROUP && tr->probe.sad < 30u) {
                    ++tr->probe.sad;
                    sh_reset(ctx);
                } else {
                    probe_wait(ctx, snap.now_us);
                }
            }
            break;
        }
        if (ctx->line.cmd_pos == (uint8_t)FL_SETTLE) {
            /* ATN FALSE for >= 1.5 ms: an addressed listener's AH
             * settles into ANRS (NDAC asserted); unaddressed devices
             * are in AIDS with passive lines. */
            ctx->line.we_drive_atn = false;
            if ((uint64_t)(snap.now_us - ctx->line.probe_settle_deadline) >=
                (uint64_t)GPIB_CFG_FINDLSTN_SETTLE_US) {
                ctx->line.cmd_pos = (uint8_t)FL_SAMPLE;
            }
            break;
        }
        /* FL_SAMPLE: read the wired-OR NDAC level -- asserted means an
         * acceptor is active at the probed address (present). */
        ctx->line.we_drive_atn = false;
        ctx->line.cmd_pos = FL_UNL;
        size_t i = tr->probe.index;
        if (tr->kind == GPIB_REQ_FINDLSTN) {
            ((bool *)tr->probe.results)[i] = snap.ndac;
            ++tr->probe.index;
        } else {
            /* 17.6.5: screen all SADs together, then resolve each hit. */
            uint32_t *mask = &((uint32_t *)tr->probe.results)[i];
            if (tr->probe.mode == FL_PRIMARY) {
                *mask = snap.ndac ? UINT32_C(0x80000000) : 0;
                if (snap.ndac) ++tr->probe.index;
                else {
                    tr->probe.sad = 0;
                    tr->probe.mode = FL_GROUP;
                    ctx->line.cmd_pos = FL_SAD;
                }
            } else if (tr->probe.mode == FL_GROUP) {
                tr->probe.sad = 0;
                tr->probe.mode = snap.ndac ? FL_INDIVIDUAL : FL_PRIMARY;
                if (!snap.ndac) ++tr->probe.index;
            } else {
                if (snap.ndac) *mask |= UINT32_C(1) << tr->probe.sad;
                if (tr->probe.sad == 30u) {
                    tr->probe.mode = snap.ndac ? FL_RESTORE : FL_PRIMARY;
                    if (!snap.ndac) ++tr->probe.index;
                } else {
                    ++tr->probe.sad;
                    if (!snap.ndac) ctx->line.cmd_pos = FL_SAD;
                }
            }
        }
        sh_reset(ctx);
        break;
    }
    case (uint8_t)GPIB_LSEQ_POLL_ADDR: {
        /* ALLSPOLL/FINDRQS: with SPE armed, address the next device as
         * talker (ATN TRUE), then switch to a one-byte DATA_RX for its
         * STB. An exhausted list falls through to the SPD/UNT epilogue. */
        struct gpib_txn_record *tr = &ctx->txn[a->txn_slot];
        if (tr->poll.index >= tr->poll.count) {
            ctx->line.seq = (uint8_t)GPIB_LSEQ_EPILOGUE;
            ctx->line.post_pos = 0;
            ctx->line.we_drive_atn = true;
            sh_reset(ctx);
            break;
        }
        size_t i = tr->poll.index;
        uint8_t tag[2];
        size_t n = 1;
        if (tr->poll.extended)
            n = address_cmd(tag, &tr->poll.extended[i], true);
        else
            tag[0] = gpib_mk_mta(tr->poll.addrs[i]);
        ctx->line.we_drive_atn = true;
        sh_phase(ctx, &snap, true, tag, n, &ctx->line.cmd_pos, false);
        if (ctx->line.cmd_pos == n &&
            ctx->line.sh.state == GPIB_SH_SWNS) {
            /* MTA done: one-byte read of this device's STB. */
            a->data = &ctx->block[a->block_slot].internal_payload;
            a->len = 1;
            a->limit = 1;
            a->committed = 0;
            ctx->line.rx_captured = 0;
            ctx->line.rx_eoi = false;
            ctx->line.rx_holdoff = 0;
            reset_ah(ctx);
            ctx->line.seq = (uint8_t)GPIB_LSEQ_DATA_RX;
            ctx->line.we_drive_atn = false;
            apply_release(ctx);
        }
        break;
    }
    case (uint8_t)GPIB_LSEQ_DATA_RX:
        if (snap.atn && !ctx->line.we_drive_atn) {
            bool dev = ctx->txn[a->txn_slot].kind == GPIB_REQ_DEV_TX ||
                       ctx->txn[a->txn_slot].kind == GPIB_REQ_DEV_RX;
            bool ambiguous = dev && snap.dav && ctx->line.ah.state == GPIB_AH_ACRS;
            if (ambiguous) a->last_byte_uncertain = true;
            MON_CAPTURE(ctx, GPIB_TERM_PHASE_INTERRUPTED, GPIB_FAULT_NONE, -1);
            if (!dev) {
                reset_ah(ctx);
            }
            if (ambiguous) {
                /* 2.12.5: tca mid-byte is ambiguous. If DAV and ATN
                 * arrived together, drain the cycle without decoding
                 * its DIO again as a command on the next sample. */
                ctx->line.ah.state = GPIB_AH_AWNS;
                MON_EDGE(ctx, AH, line.ah.state, GPIB_WHY_RX_DRAIN);
            }
            /* External controller stole the bus mid-data: P1 yield with
             * the confirmed prefix. NOTE: unlike DATA_TX, the acceptor's
             * natural post-steal state is IDLE (NOT LISTEN_CMDS): the
             * next process call observes the usurper's commands through
             * poll_idle->dev_wait_step, which feeds the full T/L/PP/DF
             * chain including PP and device functions. */
            finish_action(ctx, GPIB_TERM_PHASE_INTERRUPTED, false);
            pp_sample(ctx, &snap, NULL); /* ATN steal may itself be IDY */
            ctrl_fsm_step(ctx, &snap);
            return;
        }
        ah_phase(ctx, &snap, false);
        break;
    case (uint8_t)GPIB_LSEQ_LISTEN_CMDS:
        ah_phase(ctx, &snap, true);
        break;
    case (uint8_t)GPIB_LSEQ_DEV_WAIT:
        dev_wait_step(ctx, &snap);
        break;
    default:
        break;
    }
    /* Device-role actions return to the addressing wait after finishing,
     * keeping the service channel and re-addressing alive. */
    if (ctx->line.seq == (uint8_t)GPIB_LSEQ_IDLE &&
        (a->state == (uint8_t)GPIB_ACTION_QUIESCED ||
         a->state == (uint8_t)GPIB_ACTION_RESULT_ACCOUNTED)) {
        gpib_request_kind_t k = ctx->txn[a->txn_slot].kind;
        if (k == GPIB_REQ_DEV_TX || k == GPIB_REQ_DEV_RX) {
            ctx->line.seq = (uint8_t)GPIB_LSEQ_DEV_WAIT;
        }
    }
    ctrl_fsm_step(ctx, &snap);
}
