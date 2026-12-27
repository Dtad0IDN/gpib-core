# gpib-core

[English](README.md) · [Русский](README_RU.md) · [Quickstart](QUICKSTART.md) · [Быстрый старт](QUICKSTART_RU.md)

**gpib-core** is a portable C11 library for building a GPIB controller or instrument on a microcontroller. It implements IEEE 488.1 interface state machines, IEEE 488.2 controller operations and an optional instrument message processor (Module E). The core uses no heap and advances in bounded steps through `gpib_process()`.

**R32** distinguishes trace gaps from queue losses, invalidates stale DIO after a failed sample and adds `-QueueDepth` to the host build. See the [level 0–5 test matrix and Windows commands](docs/GPIB_R32_RU.md) in Russian.

**R31** fixes recovery after interrupted serial polls, protects unread [controller API](include/gpib/gpib_api.h) results during shutdown and hardens the Linux telemetry receiver. Rebuild all modules together. See the [audit and test commands](docs/GPIB_R31_RU.md) in Russian.

**R28** adds parser diagnostics, message and error queue statistics, and status register snapshots. Start with [role and memory settings](include/gpib/gpib_config.h), the [public API](include/gpib/gpib.h) or the [port contract](include/gpib/gpib_port.h).

## Build and run the host tests

Run these commands from the repository root. The tests use a simulated bus and need no hardware.

### Windows · MinGW GCC

With `gcc` on `PATH`, [build.ps1](build.ps1) builds and runs seven executables. Choose the default configuration or the H743 profile with SCPI error queries enabled.

```powershell
powershell -ExecutionPolicy Bypass -File .\build.ps1
powershell -ExecutionPolicy Bypass -File .\build.ps1 -Profile H743 -ScpiQueries 1
```

Run one suite after building, for example `.\build\test_s1.exe --suite msgdiag`. Other useful suites include `handshake`, `timing`, `oracle`, `monitor`, `resources` and `endurance`.

### Linux · CMake 3.16+ · GCC / Clang

```sh
cmake -S . -B build/host
cmake --build build/host --parallel
(cd build/host && ctest --output-on-failure)
```

Use a separate directory for each configuration. To build a device library, use `-DGPIB_ROLE=DEVICE`. CMake omits the controller suite `test_s1` in that configuration.

```sh
cmake -S . -B build/h743 -DGPIB_ROLE=CONTROLLER -DGPIB_PROFILE=H743 \
  -DGPIB_CFG_SCPI_QUERIES=1 -DCMAKE_BUILD_TYPE=Release
cmake --build build/h743 --parallel
(cd build/h743 && ctest --output-on-failure)
```

## Choosing a memory profile

[gpib_config.h](include/gpib/gpib_config.h) defaults to `GPIB_ROLE_CONTROLLER` and `GPIB_PROFILE_STANDARD`. Select `GPIB_ROLE_DEVICE` for an instrument. The System Controller flag and bus address are runtime parameters of `gpib_init()`.

| Profile | Diagnostic level | Trace entries | Bytes per input/output buffer | `gpib_context` (B) | `gpib_4882_t` (B) |
|---|---:|---:|---:|---:|---:|
| `COMPACT` | 0 | 0 | 1 024 | 1 080 | 2 188 |
| `STANDARD` | 2 | 32 | 1 024 | 2 200 | 2 348 |
| `H743` | 3 | 8 192 | 16 384 | 149 296 | 33 260 |

Sizes are for ARM EABI on Cortex-M7 with four transaction slots, eight block slots and default profile settings. Module E is a separate object. On H743 the two objects together need **182 556 bytes**, plus stack, application buffers and transport storage. Allocate large objects statically. Host sizes can differ.

- `GPIB_CFG_MESSAGE_BYTES` sets each Module E buffer to 1 024–65 534 bytes. The legacy `GPIB_CFG_4882_4K` flag forces 4 096 bytes even on H743. These settings do not limit zero-copy payloads.
- `GPIB_CFG_SCPI_QUERIES=1` enables `SYST:ERR?`, `SYST:ERR:NEXT?` and `SYST:ERR:COUN?` on the instrument. The default is off. Instrument-specific measurement commands belong in the application.
- Compiler definitions override header defaults. **Rebuild the library and application together** after changing the role, profile or buffer sizes.

## Try an instrument query without a board

Save this program as `build/host/idn.c` after the default Linux build. It feeds `*IDN?` directly to [Module E](include/gpib/gpib_4882.h), prints `ACME,DMM,001,1.0` and confirms the bytes written. This exercises the parser and reply queue without a GPIB port.

```c
#include <stdio.h>
#include "gpib/gpib_4882.h"

static gpib_4882_t instrument;

int main(void) {
    static const char query[] = "*IDN?\n";
    gpib_4882_init(&instrument, "ACME,DMM,001,1.0");
    if (!gpib_4882_feed(&instrument, query, sizeof query - 1)) return 1;

    size_t n;
    const char *reply = gpib_4882_wire(&instrument, &n);
    if (!reply || fwrite(reply, 1, n, stdout) != n) return 2;
    return gpib_4882_confirm(&instrument, n) ? 0 : 3;
}
```

```sh
cc -std=c11 -Iinclude build/host/idn.c build/host/libgpibcore.a -o build/host/idn
./build/host/idn
```

## Connecting a board

For STM32CubeIDE, add `include/` to the include path and compile [src/*.c](src/) with the same settings as your application. The H743 profile sets memory and logging defaults. The board project supplies GPIO, timers, transceiver control and any UART/DMA or cache handling.

1. Implement [gpib_port_t](include/gpib/gpib_port.h) and supply it to `gpib_init()`. A null port selects the host stub. Provide a monotonic microsecond clock for deadlines and line timing.
2. Allocate [context storage](include/gpib/gpib_storage.h), initialize it and call `gpib_start()`. Call `gpib_process()` regularly from one owner loop. Queue port events from interrupts and keep core calls serialized.
3. For a controller transfer, `gpib_submit()` returns transaction and block handles on acceptance. Use `gpib_result_peek()` to inspect each terminal result. Read the confirmed RX prefix with `gpib_result_view()` before acknowledging the block.
4. Call `gpib_result_ack()` separately for every completed block and for the transaction. **Reuse a borrowed buffer only after its block ACK succeeds.** A transaction ACK releases only the transaction record.

The [line sequencer](src/lineexec.c) drives the [IEEE 488.1 state machines](src/proto.c). In line mode, a command after reception uses synchronous takeover. Use `gpib_take_control_sync()` for takeover without sending a command byte. See also the [controller protocols](include/gpib/gpib_protocols.h) and [binary data codec](include/gpib/gpib_4882_codec.h).

### Controller example

On a running controller in charge of the bus, queue the same query for address 6. Pass an absolute deadline in microseconds on the port clock and two distinct output handles. `GPIB_OK` means the request was accepted. After the write completes successfully, submit a separate `GPIB_REQ_READ` for the reply.

```c
#include "gpib/gpib.h"

gpib_status_t request_id(gpib_context_t *ctx, uint64_t deadline_us,
                         gpib_handle_t *txn, gpib_handle_t *block) {
    static const char query[] = "*IDN?\n";
    const gpib_request_t req = {
        .kind = GPIB_REQ_WRITE,
        .address = { .primary = 6 },
        .tx_data = query,
        .tx_len = sizeof query - 1,
        .deadline_us = deadline_us
    };
    return gpib_submit(ctx, &req, txn, block);
}
```

## Diagnosing a stalled transfer

| Symptom | First check | Sample |
|---|---|---|
| Bus stops progressing | Look for `PROCESS_GAP` before `STALL`, then inspect `EDGE` and the [first fault snapshot](docs/GPIB_MONITOR_RU.md). | [Timeout](examples/monitor_timeout.txt) |
| No free slots | Match `BLOCK_HOLD` to `ACK_BLOCK`. Check `ACK_LATE` and [queue or mailbox waits](docs/GPIB_RESOURCES_RU.md). | [Block lifetime](examples/resource_ack.txt) |
| Instrument rejects a command | Use the message number and byte offset in `SCPI_ERROR`. Inspect [ESR, ESE, STB and SRE](docs/GPIB_4882_DIAG_RU.md). | [Parser error](examples/module_error.txt) |

Call [gpib_diag_poll()](include/gpib/gpib_diag.h) after `gpib_process()` to send G1 records through a non-blocking transport. The [UART/DMA example](examples/stm32f4_diag.c) targets STM32F4. Adapt it to the board before using it on H743. On Linux or Orange Pi, [capture UART data as JSONL](docs/GPIB_TELEMETRY_RU.md) with Python 3.8+ and the standard library.

```sh
python3 examples/gpib_log.py /dev/ttyUSB0 gpib.jsonl --baud 115200 --echo
```

To test the receiver offline, run `python3 -B examples/test_gpib_log.py`. Diagnostic levels range from 0 (off) to 5 (includes DIO data). Level 3 adds state transitions. Check `lost` for ring overruns before interpreting gaps.

## Verification and coverage

These R28 results come from Linux builds with GCC. Each total counts assertions from a single run of each of the seven C executables. CTest also reruns selected suites and includes a Linux UART test when Python is available.

| Configuration | `test_s1` | `test_device` | 4 × matrix | `test_bigcfg` | Total checks | CTest passed |
|---|---:|---:|---:|---:|---:|---:|
| `STANDARD` | 644 041 | 233 209 | 136 | 41 | **877 427** | 35/35 |
| `H743` + SCPI | 731 654 | 281 630 | 136 | 41 | **1 013 461** | 35/35 |

The [test suite](tests/) includes a [virtual bus](tests/vbus.c), an [independent peer](tests/oracle_peer.c), [state transition checks](tests/test_s2oracle.c) and [fault injection](docs/GPIB_STRESS_RU.md). Physical line timing and transceiver behavior still require measurements at the connector. The matrices below document software tests. The hardware has not been certified.

### IEEE 488.1-1987

| Area | Test matrices (Russian) |
|---|---|
| Handshake and addressing | [SH / AH](docs/IEEE488_SH_AH_RU.md) · [T / TE / L / LE](docs/IEEE488_T_TE_L_LE_RU.md) |
| Device functions | [SR / RL / DC / DT](docs/IEEE488_SR_RL_DC_DT_RU.md) · [Parallel poll](docs/IEEE488_PP_RU.md) |
| Bus control | [Controller](docs/IEEE488_C_RU.md) · [C6 → C5](docs/IEEE488_C5_RU.md) · [Asynchronous events](docs/IEEE488_ASYNC_RU.md) |
| Interface messages and timing | [§2.13 Encoding](docs/IEEE488_1_2_13_RU.md) · [§3.8 T1–T10](docs/IEEE488_1_TIMING_RU.md) |

### IEEE 488.2-1992

| Area | Test matrices (Russian) |
|---|---|
| Instrument | [§§4–5 Device profile](docs/IEEE488_2_4_5_RU.md) · [§§6–9 Messages](docs/IEEE488_2_6_9_RU.md) · [§10 Common commands](docs/IEEE488_2_10_RU.md) |
| Coordination | [§11 Status](docs/IEEE488_2_11_RU.md) · [§12 Synchronization](docs/IEEE488_2_12_RU.md) · [§13 Auto addressing](docs/IEEE488_2_13_RU.md) |
| Controller | [§§14–15 Requirements](docs/IEEE488_2_14_15_RU.md) · [§16 Sequences](docs/IEEE488_2_16_RU.md) · [§17 Protocols](docs/IEEE488_2_17_RU.md) |
| Recovery | [Annex D · Reset and recovery](docs/IEEE488_2_ANNEX_D_RU.md) |

## License

[GNU General Public License, version 2](LICENSE)
