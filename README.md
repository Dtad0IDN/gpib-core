# gpib-core

[English](README.md) | [Русский](README_RU.md)

Portable IEEE 488.1/488.2 (GPIB) protocol core for MCU targets.

**[Quickstart (EN)](QUICKSTART.md) | [Quickstart (RU)](QUICKSTART_RU.md)**

- **Language:** C11, zero heap, single static context (2200/1328 bytes full/min)
- **Roles:** Controller and Device from one codebase (`GPIB_CFG_ROLE`)
- **Standards:** IEEE 488.1-1987 (all interface functions) + IEEE 488.2-1992 (controller protocols, module E helper)
- **Verification:** 877 427 checks, 0 failures; independent wire oracle + chaos stress + mutation-tested regressions

[FSM diagnostics and first-failure snapshots (RU)](docs/GPIB_MONITOR_RU.md) · [R27 resource diagnostics and ACK tracking (RU)](docs/GPIB_RESOURCES_RU.md)

[Role and profile settings](include/gpib/gpib_config.h) · [R28. IEEE 488.2 diagnostics and SCPI errors (RU)](docs/GPIB_4882_DIAG_RU.md)

## Quick start

```
powershell -ExecutionPolicy Bypass -File build.ps1
```

Seven binaries, all must exit 0:

| Binary | Checks | Purpose |
|---|---|---|
| `test_s1` | 644 041 | Controller-role: 48 suites (lifecycle, ledger, FSMs, E2E, oracle, chaos stress) |
| `test_device` | 233 209 | Device-role E2E against a simulated controller |
| `matrix_c/d_full/min` | 2 × 35 + 2 × 33 | Role x profile CI matrix with RAM report |
| `test_bigcfg` | 41 | Compile-time border configuration |

Single suite: `build\test_s1.exe --suite oracle` (or `stress`, `lineexec`, etc.)

[SH/AH test matrix (Russian)](docs/IEEE488_SH_AH_RU.md) · [T, TE, L and LE test matrix (Russian)](docs/IEEE488_T_TE_L_LE_RU.md) · [SR, RL, DC and DT test matrix (Russian)](docs/IEEE488_SR_RL_DC_DT_RU.md) · [PP test matrix (Russian)](docs/IEEE488_PP_RU.md) · [Controller test matrix (Russian)](docs/IEEE488_C_RU.md) · [Asynchronous events (Russian)](docs/IEEE488_ASYNC_RU.md) · [IEEE 488.2 §16 (Russian)](docs/IEEE488_2_16_RU.md) · [IEEE 488.2 §17 (Russian)](docs/IEEE488_2_17_RU.md) · [IEEE 488.2 §§6–9 (Russian)](docs/IEEE488_2_6_9_RU.md) · [IEEE 488.2 §10 (Russian)](docs/IEEE488_2_10_RU.md) · [IEEE 488.2 §11 (Russian)](docs/IEEE488_2_11_RU.md) · [IEEE 488.2 §12 (Russian)](docs/IEEE488_2_12_RU.md) · [IEEE 488.1 §2.13 and 4 KiB buffers (Russian)](docs/IEEE488_1_2_13_RU.md) · [C6 → C5, tcs, 1/4 KiB](docs/IEEE488_C5_RU.md) · [IEEE 488.1 §3.8, T1–T10](docs/IEEE488_1_TIMING_RU.md) · [IEEE 488.2 §13](docs/IEEE488_2_13_RU.md) · [IEEE 488.2 §§14–15](docs/IEEE488_2_14_15_RU.md) · [IEEE 488.2 §§4–5](docs/IEEE488_2_4_5_RU.md) · [IEEE 488.2 Annex D](docs/IEEE488_2_ANNEX_D_RU.md) · [Endurance](docs/GPIB_STRESS_RU.md)

Module E defaults to two 1024-byte buffers. Define `GPIB_CFG_4882_4K` across the build for two 4096-byte buffers. This leaves borrowed GPIB payloads and the ATN command limit unchanged. Check totals depend on the active buffer and diagnostic profiles.

In line mode a command following a receive automatically uses synchronous takeover. Use `gpib_take_control_sync()` for ATN without a command byte. Clean and rebuild the application and core when upgrading to revision 24. The default `gpib_4882_t` now occupies 2188 bytes on Cortex-M4.

Linux/CMake: `cmake -S . -B build && cmake --build build && ctest`

## Architecture

```
Application
    ?
    ?
???????????????????????????????????????????
?  gpib.h � public API (submit/process/   ?
?  ack/peek/cancel/lifecycle)             ?
???????????????????????????????????????????
?  submit.c    ?  executor.c  ?  ledger.c ?
?  (validation,?  (action     ?  (txn/block?
?   staging)   ?   lifecycle) ?   records) ?
???????????????????????????????????????????
?  lineexec.c � line-level sequencer      ?
?  (phases, drive composer, detach)       ?
???????????????????????????????????????????
?  proto.c � IEEE 488.1 interface FSMs    ?
?  (SH AH T/TE L/LE SR RL DC DT C PP)     ?
???????????????????????????????????????????
?  PORT (gpib_port.h) � the ONLY hardware ?
?  contact: read_lines/drive/drive_data/  ?
?  poll_event/now_us + G1-G5 guarantees   ?
???????????????????????????????????????????
```

The core never touches GPIO directly. Everything hardware-specific goes through
the port callback interface. A real adapter (STM32, ESP32, bit-bang) implements
the five callbacks; the core is platform-independent C11.

## File layout

| Path | Purpose |
|---|---|
| `include/gpib/gpib.h` | Public API (Doxygen) |
| `include/gpib/gpib_port.h` | Port contract + G1-G5 guarantees |
| `include/gpib/gpib_types.h` | Status codes, enums, handles, results |
| `include/gpib/gpib_config.h` | Compile-time knobs (role, sizes, timings) |
| `include/gpib/gpib_proto.h` | FSM types + encode helpers |
| `include/gpib/gpib_storage.h` | Context layout + fingerprint |
| `include/gpib/gpib_4882.h` | Module E helper API |
| `src/` | 11 implementation files (see @file docs) |
| `include/gpib/gpib_4882_codec.h` | Strings, blocks and binary fields |
| `tests/` | 48 suites, 45+ files |
| `docs/norms/` | Verified normative extracts |
| `doc/html/` | Generated Doxygen documentation |

## API overview

```c
#include "gpib/gpib.h"

GPIB_CONTEXT_STORAGE_DEFINE(ctx);     /* static placement */
gpib_init(&ctx, &(gpib_init_params_t){
    .system_controller = true,
    .own_address = { .primary = 5 },
});
gpib_start(&ctx);

/* Write */
gpib_handle_t t, b;
gpib_request_t r = { .kind = GPIB_REQ_WRITE,
                     .address = { .primary = 6 },
                     .tx_data = "*IDN?\n", .tx_len = 6 };
gpib_submit(&ctx, &r, &t, &b);

/* Pump */
gpib_result_t res;
while (gpib_result_peek(&ctx, t, &res) != GPIB_OK)
    gpib_process(&ctx);

/* Result */
if (res.reason == GPIB_TERM_COMPLETED)
    /* res.bytes_confirmed == 6 */;

/* Ack (ownership returns) */
gpib_result_ack(&ctx, b);
gpib_result_ack(&ctx, t);

gpib_request_shutdown(&ctx);
gpib_process(&ctx);
gpib_deinit(&ctx);
```

## Verification layers

1. **FSM vectors** � directed tests transcribed from normative extracts (`docs/norms/`)
2. **S2 oracle** � exhaustive-input cross-check of SH/AH transition AND output tables
3. **E2E mock instruments** � FSM-shared integration tests
4. **Core-to-core** � two real instances exchanging TCT on one shared bus
5. **Independent wire oracle** (`tests/oracle_peer.c`) � zero shared protocol code; found 3 real bugs the FSM-shared tests couldn't see
6. **Chaos stress** � adversarial bus (random IFC/ATN-steal/SRQ) + seeded random workload + two-sided byte accounting

## Configuration for weak MCUs

```c
/* In gpib_config.h or via -D flags: */
#define GPIB_CFG_PROCESS_BUDGET 1     /* one exchange per process() call */
#define GPIB_CFG_TRACE_EVENTS 0      /* disable trace: saves code + RAM */
#define GPIB_CFG_MAX_OPERATIONS 2    /* 2 txn slots for simple device */
#define GPIB_CFG_MAX_BLOCKS 2       /* 1 block per operation */
```

This yields ~800 bytes context, ~6-8 KB flash (device-role min profile).

## Documentation

```
tools\doxygen\doxygen.exe Doxyfile
```

Generates `doc/html/index.html` (173 pages) covering all public headers,
API functions, and internal implementation.

## Status

Both roles pass the host checks for the documented profiles. Further work includes

- C5 synchronous takeover and a controller requirements audit

- Level-2 port adapters (STM32H743, ESP32, bit-bang)
- VT bench validation (real transceiver timings T1-T10)
- Independent multi-controller takeover testing

## Normative basis

`docs/norms/` contains verified engineering extracts from IEEE 488.1-1987
and IEEE 488.2-1992, used as the ground truth for all FSM implementations.
See the table in the norms directory for coverage details.

## License

TBD
