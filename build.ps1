# Build and run the S1/S2 host tests with MinGW GCC (no CMake required).
# Produces SEVEN binaries:
#   test_s1      - Controller-role full suite (default profile)
#   test_device  - Device-role build: smoke + device-line E2E
#   matrix_c_full / matrix_c_min / matrix_d_full / matrix_d_min
#                - the 4-configuration CI matrix (role x profile) with the
#                  mandatory-subset parity test and the G-MEM RAM report.
param([switch]$Messages4K,
      [ValidateRange(0,1)][int]$Api,
      [ValidateSet('CONFIG','STANDARD','COMPACT','H743')][string]$Profile = 'CONFIG',
      [ValidateRange(0,5)][int]$DiagLevel,
      [ValidateRange(0,65535)][int]$TraceEvents,
      [ValidateRange(0,1)][int]$ScpiQueries,
      [ValidateRange(1,255)][int]$QueueDepth)
$ErrorActionPreference = 'Stop'
Set-Location -LiteralPath $PSScriptRoot
New-Item -ItemType Directory -Force -Path build | Out-Null

$src = @('src\api.c','src\core.c','src\submit.c','src\results.c','src\ledger.c','src\executor.c','src\trace.c','src\diag.c','src\monitor.c','src\resources.c','src\proto.c','src\lineexec.c','src\mod4882.c','src\message_diag.c','src\autoaddr.c','src\codec4882.c','src\protocols.c','src\epoch.c','src\port_null.c')
$warn = @('-std=c11','-O2','-Wall','-Wextra','-Wpedantic','-Werror','-Wshadow','-Wundef','-Iinclude')
if ($PSBoundParameters.ContainsKey('Api')) { $warn += "-DGPIB_CFG_API=$Api" }
if ($Messages4K) { $warn += '-DGPIB_CFG_4882_4K' }
if ($Profile -ne 'CONFIG') { $warn += "-DGPIB_CFG_PROFILE=GPIB_PROFILE_$($Profile.ToUpperInvariant())" }
if ($PSBoundParameters.ContainsKey('DiagLevel')) { $warn += "-DGPIB_CFG_DIAG_LEVEL=$DiagLevel" }
if ($PSBoundParameters.ContainsKey('ScpiQueries')) { $warn += "-DGPIB_CFG_SCPI_QUERIES=$ScpiQueries" }
$controller = '-DGPIB_CFG_ROLE=GPIB_ROLE_CONTROLLER'
$min = @('-DGPIB_CFG_MAX_OPERATIONS=2','-DGPIB_CFG_MAX_BLOCKS=2','-DGPIB_CFG_DEVICE_EVENTS=2','-DGPIB_CFG_PROCESS_BUDGET=4')
$minEvents = if ($PSBoundParameters.ContainsKey('TraceEvents') -and $TraceEvents -eq 0) { 0 } else { 8 }
$warnMin = $warn + "-DGPIB_CFG_TRACE_EVENTS=$minEvents"
if ($PSBoundParameters.ContainsKey('TraceEvents')) { $warn += "-DGPIB_CFG_TRACE_EVENTS=$TraceEvents" }

# Stress the full targets. The two min parity builds retain their own limits.
if ($PSBoundParameters.ContainsKey('QueueDepth')) {
    foreach ($key in 'API_EVENTS','ERROR_DEPTH','DEVICE_EVENTS','DF_EVENTS') {
        $warn += "-DGPIB_CFG_${key}=$QueueDepth"
    }
}

# Controller-role full suite
gcc $controller @warn @src `
    tests\test_api.c tests\test_main.c tests\test_addr.c tests\test_lifecycle.c tests\test_ledger.c tests\test_txn.c `
    tests\test_mbx.c tests\test_emergency.c tests\test_stream.c tests\test_vbus.c tests\test_trace.c tests\test_resources.c tests\test_deadline.c `
    tests\test_interleave.c tests\test_litmus.c tests\test_proto.c tests\test_linesim.c tests\test_lineexec.c tests\test_tlc.c tests\test_spoll.c tests\test_devmode.c tests\test_dualcore.c tests\test_rldcdt.c tests\test_m4882.c tests\test_s2oracle.c tests\test_handshake.c tests\test_addressing.c tests\test_service.c tests\test_parallel_poll.c tests\test_controller.c tests\test_timing.c tests\test_section16.c tests\test_section17.c tests\test_compliance.c tests\test_messages.c tests\test_common.c tests\test_async.c tests\test_status.c tests\test_sync.c tests\test_buffers.c tests\test_msgdiag.c tests\test_remote.c tests\test_autoaddr.c tests\test_device_profile.c tests\test_reset.c tests\test_endurance.c tests\test_optfeatures.c tests\oracle_peer.c tests\test_oracle.c tests\test_stress.c `
    tests\mock_port.c tests\vbus.c tests\line_sim.c tests\mock_lines.c tests\mock_bus.c `
    -o build\test_s1.exe
if ($LASTEXITCODE -ne 0) { exit 1 }
& .\build\test_s1.exe
$rc1 = $LASTEXITCODE

# Device-role build: smoke + full device-line E2E against a mock controller
gcc @warn '-DGPIB_CFG_ROLE=GPIB_ROLE_DEVICE' '-DDEVLINE_DEVICE_BUILD' @src `
    tests\test_device_main.c tests\test_async.c tests\test_status.c tests\test_sync.c tests\test_buffers.c tests\test_msgdiag.c tests\test_remote.c tests\test_autoaddr.c tests\test_device_profile.c tests\test_reset.c tests\test_endurance.c tests\mock_bus.c tests\test_devmode.c tests\mock_ctrl.c tests\vbus.c `
    -o build\test_device.exe
if ($LASTEXITCODE -ne 0) { exit 1 }
& .\build\test_device.exe
$rc2 = $LASTEXITCODE

# 4-configuration CI matrix: role x profile, mandatory-subset parity + RAM.
gcc $controller @warn '-DGPIB_MATRIX_PROFILE=full' @src tests\test_matrix_main.c -o build\matrix_c_full.exe
if ($LASTEXITCODE -ne 0) { exit 1 }
& .\build\matrix_c_full.exe
$rc3 = $LASTEXITCODE

gcc $controller @warnMin @min '-DGPIB_MATRIX_PROFILE=min' @src tests\test_matrix_main.c -o build\matrix_c_min.exe
if ($LASTEXITCODE -ne 0) { exit 1 }
& .\build\matrix_c_min.exe
$rc4 = $LASTEXITCODE

gcc @warn '-DGPIB_CFG_ROLE=GPIB_ROLE_DEVICE' '-DGPIB_MATRIX_PROFILE=full' @src tests\test_matrix_main.c -o build\matrix_d_full.exe
if ($LASTEXITCODE -ne 0) { exit 1 }
& .\build\matrix_d_full.exe
$rc5 = $LASTEXITCODE

gcc @warnMin @min '-DGPIB_CFG_ROLE=GPIB_ROLE_DEVICE' '-DGPIB_MATRIX_PROFILE=min' @src tests\test_matrix_main.c -o build\matrix_d_min.exe
if ($LASTEXITCODE -ne 0) { exit 1 }
& .\build\matrix_d_min.exe
$rc6 = $LASTEXITCODE

# T14: compile-time border configuration (oversized ledger knobs) -- the
# storage/limits arithmetic must hold at the edges, not just the default.
gcc $controller @warn '-DGPIB_CFG_MAX_LISTENERS=11' '-DGPIB_CFG_MAX_CMDS=13' @src tests\test_bigcfg_main.c tests\vbus.c tests\mock_lines.c -Itests -o build\test_bigcfg.exe
if ($LASTEXITCODE -ne 0) { exit 1 }
& .\build\test_bigcfg.exe
$rc7 = $LASTEXITCODE

if ($rc1 -ne 0 -or $rc2 -ne 0 -or $rc3 -ne 0 -or $rc4 -ne 0 -or $rc5 -ne 0 -or $rc6 -ne 0 -or $rc7 -ne 0) { exit 1 }
exit 0
