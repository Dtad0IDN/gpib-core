# IEEE 488.1-1987 — Normative Timing Baseline (Table 39)

Basis: ANSI/IEEE Std 488.1-1987, 3.8 and Table 39. See 3.3 for
driver requirements and the [revision 19 test matrix](../IEEE488_1_TIMING_RU.md)
for software coverage and outstanding measurements.

Convention (footnote * of the table):

- lower-case `t` — MAXIMUM time allowed to make a state transition;
- upper-case `T` — MINIMUM time a function shall REMAIN in a state before
  exiting.

| ID  | Functions (applies to)        | Description                                        | Value            |
|-----|-------------------------------|----------------------------------------------------|------------------|
| T1  | SH                            | settling time for multiline messages               | >= 2 us (OC)     |
| t2  | SH,AH,T,L,LE,TE               | response to ATN                                    | <= 200 ns        |
| T3  | AH                            | interface message accept time                      | > 0 s (impl.dep) |
| t4  | T,TE,L,LE,C,RL                | response to IFC or REN false                       | < 100 us         |
| t5  | PP                            | response to ATN AND EOI                            | <= 200 ns        |
| T6  | C                             | parallel poll execution time                       | >= 2 us          |
| T7  | C                             | controller delay so current talker sees ATN        | >= 500 ns        |
| T8  | C                             | length of IFC or REN false                         | > 100 us         |
| T9  | C                             | delay for EOI                                      | >= 1.5 us        |
| T10 | C                             | delay for DAV                                      | >= 1.5 us        |

Footnotes:

- T1 with three-state drivers on DIO/DAV/EOI: (1) >= 1100 ns; (2) >= 700 ns
  if ATN is known to be three-stated inside the controller (not recommended);
  (3) >= 500 ns for all bytes after the first following each false transition
  of ATN (first byte per (1) or (2)); (4) >= 350 ns under the conditions of
  clause 5.2 and its warning note.
- T3: time required to ACCEPT (not necessarily respond to) interface
  messages; implementation dependent.
- T9: >= 600 ns with three-state drivers.
- T9 note: delay required for EOI, NDAC, NRFD lines to indicate valid states.

## Engineering consequences for this core

1. t2, t4 and t5 bound response latency. A transition in one owner step
   is a logical check. Measure worst-case propagation at the connector.
   A 1 MHz timer cannot resolve t2 or t5.
2. The line engine assumes a one-microsecond clock. T1 uses 3 ticks,
   T3 uses 1 tick, T6 defaults to 12 ticks, T7 uses 2 ticks, T8 defaults
   to 101 ticks, T9 and T10 use 3 ticks. T1 and T6 require at least
   3 ticks to cover a 2 us limit across arbitrary clock phases.
3. T8 covers IFC assertion and REN release. An implementation with
   a fast oscillator or delayed outputs must budget extra margin.
4. T7 holds CSWS unless TADS is active. T9 holds CAWS before CACS.
   T10 holds CSHS before asserting ATN on synchronous takeover.
5. The portable core uses general limits. Reduced three-state timings
   require independent driver and system qualification.
