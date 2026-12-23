# IEEE 488.2-1992 — Controller Protocol Requirements (normative extract)

Status: engineering extract from the project copy of the standard
(§14–§17). Working basis [B-STD] for the controller protocol layer.

## §14.1 Controller IEEE 488.1 subset requirements (Table 14-1)

SH1, AH1; Talker T5–T8/TE5–TE8 (T5/T6 if pass-control); Listener
L3/L4/LE3/LE4; SR1 (if pass-control) else SR0; RL0/RL1; PP0/PP1;
DC0/DC1; DT0/DT1; Controller: C1+C2+C3+C4 mandatory, one of C5..C27.
E2 electrical: open collector on SRQ/NRFD/NDAC, three-state on
DAV/EOI/ATN/REN/IFC/DIO.

## §16.2 Required control sequences (Table 14-2)

The application must also have independent access to the components of
composite sequences. Extended addresses include their secondary byte,
even for SAD zero.

- **SEND COMMAND (16.2.1)**: ATN TRUE, EOI FALSE; send each 7-bit command
  with DIO8 FALSE. ATN/EOI held until another sequence changes them.
- **SEND SETUP (16.2.2)**: ATN TRUE; send controller's TALK address; UNL;
  each listen address.
- **SEND DATA BYTES (16.2.3)** accepts zero or more bytes with ATN FALSE.
  Default to an extra NL with END. Support END on the last supplied byte
  (reject an empty span) and null termination for fragments.
- **SEND (16.2.4)** combines SEND SETUP and SEND DATA BYTES. Require at
  least one listener and one data byte. Default to NL with END.
- **RECEIVE SETUP (16.2.5)**: ATN TRUE; UNL; controller's LISTEN address;
  talk address.
- **RECEIVE RESPONSE MESSAGE (16.2.6)**: ATN FALSE; handshake until the
  stop condition. Stop on END required; on NL, comma, semicolon
  required; byte count / DAB match optional. NRFD/NDAC held TRUE after.
- **RECEIVE (16.2.7)** = RECEIVE SETUP + RECEIVE RESPONSE MESSAGE.
- **SEND IFC (16.2.8)**: system controller only; pulse IFC TRUE for more
  than 100 µs (T8) at power-on and on request. Leave the other lines
  unchanged. Defer subsequent sequences until IFC is FALSE.
- **DEVICE CLEAR (16.2.9)**: selected: SEND SETUP + SDC. All: ATN TRUE +
  DCL. ATN remains TRUE, EOI FALSE.
- **ENABLE LOCAL CONTROLS (16.2.10)**: selected: SEND SETUP + GTL.
  All: REN FALSE.
- **ENABLE REMOTE (16.2.11)**: selected: if REN FALSE, wait >= 100 us;
  REN TRUE; SEND SETUP. All: REN TRUE (same wait).
  (ERRATUM 31.10.2026: this line previously read "100 ms" -- an OCR
  artifact (mu rendered as m). Corrected to 100 us per the IEEE text
  and the NI NAT4882 Programmer Reference (auxiliary sre: REN must be
  FALSE >= 100 us before re-assertion).)
- **SET RWLS (16.2.12)**: ENABLE REMOTE with addresses; LLO. ATN TRUE.
- **SEND LLO (16.2.13)** first executes ENABLE REMOTE without addresses,
  then sends LLO with ATN TRUE and EOI FALSE.
- **READ STATUS BYTE (16.2.18)**: ATN TRUE, EOI FALSE; UNL; controller's
  listen address; SPE; talk address; ATN FALSE; handshake one DAB (STB &
  RQS), store it, ignore EOI; ATN TRUE; SPD; UNT.
- **TRIGGER (16.2.19)**: selected: SEND SETUP + GET. All addressed:
  ATN TRUE + GET.

Optional under Table 14-3 are PASS CONTROL (16.2.14) and the parallel
poll sequences (16.2.15–16.2.17).

## §17.1 RESET protocol (mandatory)

Three levels, in order:
1. Bus initialization: ENABLE REMOTE (no addresses) then SEND IFC.
2. Message exchange initialization: DEVICE CLEAR without addresses (DCL).
3. Device initialization uses one multicast SEND of the terminated *RST message to the supplied list.

## §17.3 ALLSPOLL protocol (mandatory)

Reads the STB of every SR1 device in a supplied address list:

    ATN TRUE; UNL; LAG(controller); SPE
    WHILE address list not exhausted
      TAG(next address); ATN FALSE; handshake DAB (STB & RQS); store
      ATN TRUE
    SPD; UNT

Notes: only the first STB per device is read; SRQ state at invocation is
irrelevant; polling addresses without SR1 can hang the handshake (the
address list must contain only SR1-capable devices).

## §17.2 FINDRQS (optional)

Same skeleton, but repeat TAG/read until RQS bit TRUE; return the
requesting address and its STB, or an error after the list is exhausted.
Address ordering is the polling priority. The application initiates
the search in response to an observed SRQ. ALLSPOLL has no SRQ gate.

## Optional protocols in Table 17-1

- PASSCTL (17.4) sends *PCB with the return address and NL with END
  before the lower-level PASS CONTROL sequence.
- REQUESTCTL (17.5) uses ESR bit 1. RQS alone is insufficient. The new
  controller stores the return address and uses PASS CONTROL to return.
- FINDLSTN (17.6) checks NDAC after releasing ATN for at least 1.5 ms.
  A primary miss requires screening all secondary addresses, then
  identifying individual secondary listeners on a positive group result.
- SETADD (17.7) requires FINDLSTN support. It is the *AAD protocol with
  SRQ arbitration, configuration-table matching and final SDC.
- TESTSYS (17.8) sends one multicast *TST? with NL and END, then UNL,
  reads each response and records failures by address and response.

See the [section 17 matrix](../IEEE488_2_17_RU.md) for wire tests,
limits of the implementation and the SETADD endpoint interpretation.

## Status in this core

For the controller line port, see the [section 16 matrix](../IEEE488_2_16_RU.md).
Use gpib_send_commands, gpib_interface_clear, GPIB_REQ_SPOLL and the
twelve section 16 request kinds in gpib_submit. The older WRITE and
WRITE_MANY functions retain END on the last supplied byte.
The ALLSPOLL and FINDRQS protocols use a single SPE for the pass.
