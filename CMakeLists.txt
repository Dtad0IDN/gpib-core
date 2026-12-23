cmake_minimum_required(VERSION 3.16)
project(gpibcore C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(GPIB_CFG_4882_4K "Use 4096-byte Module E input and output buffers" OFF)
set(GPIB_CFG_DIAG_LEVEL "" CACHE STRING "Telemetry level 0..5 (empty: header default)")
set(GPIB_CFG_TRACE_EVENTS "" CACHE STRING "Trace capacity (empty: header default)")
if(NOT GPIB_CFG_DIAG_LEVEL STREQUAL "" AND NOT GPIB_CFG_DIAG_LEVEL MATCHES "^[0-5]$")
    message(FATAL_ERROR "Invalid GPIB_CFG_DIAG_LEVEL")
endif()
if(NOT GPIB_CFG_TRACE_EVENTS STREQUAL "" AND NOT GPIB_CFG_TRACE_EVENTS MATCHES "^(0|[1-9][0-9]*)$")
    message(FATAL_ERROR "Invalid GPIB_CFG_TRACE_EVENTS")
endif()
set(GPIB_ROLE "CONFIG" CACHE STRING "CONFIG follows gpib_config.h")
set_property(CACHE GPIB_ROLE PROPERTY STRINGS CONFIG CONTROLLER DEVICE)
set(GPIB_PROFILE "CONFIG" CACHE STRING "Memory profile or CONFIG for header defaults")
set_property(CACHE GPIB_PROFILE PROPERTY STRINGS CONFIG STANDARD COMPACT H743)
set(GPIB_CFG_SCPI_QUERIES "" CACHE STRING "0/1 or empty for header default")
set(GPIB_CFG_ERROR_DEPTH "" CACHE STRING "Error FIFO capacity or empty")
set(GPIB_CFG_MESSAGE_BYTES "" CACHE STRING "Module E buffer size or empty")
if(NOT GPIB_PROFILE MATCHES "^(CONFIG|STANDARD|COMPACT|H743)$")
    message(FATAL_ERROR "Unknown GPIB_PROFILE")
endif()
# Test selection must follow the actual library role even on a header edit.
if(GPIB_ROLE STREQUAL "CONFIG")
    set(config_h "${CMAKE_CURRENT_SOURCE_DIR}/include/gpib/gpib_config.h")
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${config_h}")
    file(STRINGS "${config_h}" role_line REGEX "^#define[ 	]+GPIB_CFG_ROLE[ 	]+GPIB_ROLE_")
    if(NOT role_line MATCHES "GPIB_ROLE_(CONTROLLER|DEVICE)([ 	]|$)")
        message(FATAL_ERROR "Use a symbolic role in gpib_config.h")
    endif()
    set(GPIB_ROLE "${CMAKE_MATCH_1}")
endif()
if(NOT GPIB_ROLE MATCHES "^(CONTROLLER|DEVICE)$")
    message(FATAL_ERROR "Unknown GPIB_ROLE")
endif()
foreach(key GPIB_CFG_API GPIB_CFG_API_CLIENTS GPIB_CFG_API_SESSIONS GPIB_CFG_API_REQUESTS GPIB_CFG_API_EVENTS GPIB_CFG_API_DATA_BYTES
            GPIB_CFG_SCPI_QUERIES GPIB_CFG_ERROR_DEPTH GPIB_CFG_MESSAGE_BYTES)
    if(NOT "${${key}}" STREQUAL "" AND NOT "${${key}}" MATCHES "^(0|[1-9][0-9]*)$")
        message(FATAL_ERROR "Invalid ${key}")
    endif()
endforeach()

set(GPIB_CORE_SRCS
    src/api.c
    src/core.c
    src/submit.c
    src/results.c
    src/ledger.c
    src/executor.c
    src/trace.c
    src/diag.c
    src/monitor.c
    src/resources.c
    src/proto.c
    src/lineexec.c
    src/mod4882.c
    src/message_diag.c
    src/autoaddr.c
    src/codec4882.c
    src/protocols.c
    src/epoch.c
    src/port_null.c)

add_library(gpibcore STATIC ${GPIB_CORE_SRCS})
target_include_directories(gpibcore PUBLIC include)
if(GPIB_CFG_4882_4K)
    target_compile_definitions(gpibcore PUBLIC GPIB_CFG_4882_4K)
endif()
target_compile_definitions(gpibcore PUBLIC GPIB_CFG_ROLE=GPIB_ROLE_${GPIB_ROLE})

if(MSVC)
    target_compile_options(gpibcore PRIVATE /W4 /WX)
else()
    target_compile_options(gpibcore PRIVATE
        -Wall -Wextra -Wpedantic -Werror -Wshadow -Wundef)
endif()

# TST-01 (independent audit): test_s1 exercises the CONTROLLER-role API
# surface (submit/CIC gates/list operations). Building it against a
# DEVICE-role core produces a wrong-complement binary that either fails
# to link or silently skips the controller paths. Gate it.
if(GPIB_ROLE STREQUAL "CONTROLLER")
add_executable(test_s1
    tests/test_api.c
    tests/test_main.c
    tests/test_addr.c
    tests/test_lifecycle.c
    tests/test_ledger.c
    tests/test_txn.c
    tests/test_mbx.c
    tests/test_emergency.c
    tests/test_stream.c
    tests/test_vbus.c
    tests/test_trace.c
    tests/test_resources.c
    tests/test_deadline.c
    tests/test_interleave.c
    tests/test_litmus.c
    tests/test_proto.c
    tests/test_linesim.c
    tests/test_lineexec.c
    tests/test_tlc.c
    tests/test_spoll.c
    tests/test_devmode.c
    tests/test_dualcore.c
    tests/test_rldcdt.c
    tests/test_m4882.c
    tests/test_s2oracle.c
    tests/test_handshake.c
    tests/test_addressing.c
    tests/test_service.c
    tests/test_parallel_poll.c
    tests/test_controller.c
    tests/test_timing.c
    tests/test_section16.c
    tests/test_section17.c
    tests/test_compliance.c
    tests/test_messages.c
    tests/test_common.c
    tests/test_async.c
    tests/test_status.c
    tests/test_sync.c
    tests/test_buffers.c
    tests/test_msgdiag.c
    tests/test_remote.c
    tests/test_autoaddr.c
    tests/test_device_profile.c
    tests/test_reset.c
    tests/test_endurance.c
    tests/test_optfeatures.c
    tests/oracle_peer.c
    tests/test_oracle.c
    tests/test_stress.c
    tests/mock_port.c
    tests/vbus.c
    tests/line_sim.c
    tests/mock_lines.c
    tests/mock_bus.c)
target_include_directories(test_s1 PRIVATE tests)
target_link_libraries(test_s1 PRIVATE gpibcore)
add_executable(api_demo EXCLUDE_FROM_ALL examples/api_controller.c tests/oracle_peer.c tests/vbus.c)
target_include_directories(api_demo PRIVATE tests)
target_link_libraries(api_demo PRIVATE gpibcore)
if(NOT MSVC)
    target_compile_options(test_s1 PRIVATE
        -Wall -Wextra -Wpedantic -Werror -Wshadow -Wundef)
endif()
endif() # TST-01 controller-role gate around test_s1

# Device-role build: API smoke + full device-line E2E against a mock
# controller (test_devmode selects its surface via DEVLINE_DEVICE_BUILD).
add_executable(test_device ${GPIB_CORE_SRCS}
    tests/test_device_main.c
    tests/test_async.c
    tests/test_status.c
    tests/test_sync.c
    tests/test_buffers.c
    tests/test_msgdiag.c
    tests/test_remote.c
    tests/test_autoaddr.c
    tests/test_device_profile.c
    tests/test_reset.c
    tests/test_endurance.c
    tests/mock_bus.c
    tests/test_devmode.c
    tests/mock_ctrl.c
    tests/vbus.c)
target_include_directories(test_device PRIVATE include tests)
target_compile_definitions(test_device PRIVATE
    GPIB_CFG_ROLE=GPIB_ROLE_DEVICE DEVLINE_DEVICE_BUILD)
if(MSVC)
    target_compile_options(test_device PRIVATE /W4 /WX)
else()
    target_compile_options(test_device PRIVATE
        -Wall -Wextra -Wpedantic -Werror -Wshadow -Wundef)
endif()

enable_testing()
if(GPIB_ROLE STREQUAL "CONTROLLER")
add_test(NAME s1 COMMAND test_s1)
endif()
add_test(NAME device_smoke COMMAND test_device)

# 4-configuration CI matrix: role x profile, mandatory-subset parity + RAM.
set(MIN_KNOBS GPIB_CFG_MAX_OPERATIONS=2 GPIB_CFG_MAX_BLOCKS=2
    GPIB_CFG_TRACE_EVENTS=8 GPIB_CFG_DEVICE_EVENTS=2 GPIB_CFG_PROCESS_BUDGET=4)

if(GPIB_CFG_TRACE_EVENTS STREQUAL "0")
    list(REMOVE_ITEM MIN_KNOBS GPIB_CFG_TRACE_EVENTS=8)
    list(APPEND MIN_KNOBS GPIB_CFG_TRACE_EVENTS=0)
endif()
add_executable(matrix_c_full ${GPIB_CORE_SRCS} tests/test_matrix_main.c)
target_compile_definitions(matrix_c_full PRIVATE GPIB_MATRIX_PROFILE=full)
add_executable(matrix_c_min ${GPIB_CORE_SRCS} tests/test_matrix_main.c)
target_compile_definitions(matrix_c_min PRIVATE GPIB_MATRIX_PROFILE=min ${MIN_KNOBS})
add_executable(matrix_d_full ${GPIB_CORE_SRCS} tests/test_matrix_main.c)
target_compile_definitions(matrix_d_full PRIVATE
    GPIB_CFG_ROLE=GPIB_ROLE_DEVICE GPIB_MATRIX_PROFILE=full)
add_executable(matrix_d_min ${GPIB_CORE_SRCS} tests/test_matrix_main.c)
target_compile_definitions(matrix_d_min PRIVATE
    GPIB_CFG_ROLE=GPIB_ROLE_DEVICE GPIB_MATRIX_PROFILE=min ${MIN_KNOBS})
foreach(mtx matrix_c_full matrix_c_min matrix_d_full matrix_d_min)
    target_include_directories(${mtx} PRIVATE include tests)
    if(MSVC)
        target_compile_options(${mtx} PRIVATE /W4 /WX)
    else()
        target_compile_options(${mtx} PRIVATE
            -Wall -Wextra -Wpedantic -Werror -Wshadow -Wundef)
    endif()
    add_test(NAME ${mtx} COMMAND ${mtx})
endforeach()

# T14: compile-time border configuration -- the limits arithmetic must
# hold at the edges, and CI must RUN it, not just build.ps1.
add_executable(test_bigcfg ${GPIB_CORE_SRCS}
    tests/test_bigcfg_main.c tests/vbus.c tests/mock_lines.c)
target_include_directories(test_bigcfg PRIVATE include tests)
target_compile_definitions(test_bigcfg PRIVATE
    GPIB_CFG_MAX_LISTENERS=11 GPIB_CFG_MAX_CMDS=13)
if(MSVC)
    target_compile_options(test_bigcfg PRIVATE /W4 /WX)
else()
    target_compile_options(test_bigcfg PRIVATE
        -Wall -Wextra -Wpedantic -Werror -Wshadow -Wundef)
endif()
add_test(NAME bigcfg COMMAND test_bigcfg)

if(GPIB_ROLE STREQUAL "CONTROLLER")
# R9 §4 / Rev10 §5: the oracle target runs EXACTLY the oracle suite
# (--suite selects one suite; a numeric argument would run the first N
# and reintroduce masking by earlier failures).
add_test(NAME trace COMMAND test_s1 --suite trace)
add_test(NAME api COMMAND test_s1 --suite api)
set_tests_properties(api PROPERTIES SKIP_REGULAR_EXPRESSION "disabled by configuration")
add_test(NAME msgdiag COMMAND test_s1 --suite msgdiag)
add_test(NAME resources COMMAND test_s1 --suite resources)
add_test(NAME monitor COMMAND test_s1 --suite monitor)
add_test(NAME s2oracle COMMAND test_s1 --suite s2oracle)
add_test(NAME handshake COMMAND test_s1 --suite handshake)
add_test(NAME addressing COMMAND test_s1 --suite addressing)
add_test(NAME service COMMAND test_s1 --suite service)
add_test(NAME parallel_poll COMMAND test_s1 --suite parallel_poll)
add_test(NAME controller COMMAND test_s1 --suite controller)
add_test(NAME endurance COMMAND test_s1 --suite endurance)
add_test(NAME reset COMMAND test_s1 --suite reset)
add_test(NAME device_profile COMMAND test_s1 --suite device_profile)
add_test(NAME compliance COMMAND test_s1 --suite compliance)
add_test(NAME autoaddr COMMAND test_s1 --suite autoaddr)
add_test(NAME timing COMMAND test_s1 --suite timing)
add_test(NAME async COMMAND test_s1 --suite async)
add_test(NAME section16 COMMAND test_s1 --suite section16)
add_test(NAME section17 COMMAND test_s1 --suite section17)
add_test(NAME messages COMMAND test_s1 --suite messages)
add_test(NAME common COMMAND test_s1 --suite common)
add_test(NAME status COMMAND test_s1 --suite status)
add_test(NAME sync COMMAND test_s1 --suite sync)
add_test(NAME buffers COMMAND test_s1 --suite buffers)
add_test(NAME remote COMMAND test_s1 --suite remote)
add_test(NAME oracle COMMAND test_s1 --suite oracle)
add_test(NAME stress COMMAND test_s1 --suite stress)
endif()

# These executables compile the core sources directly.
if(GPIB_CFG_4882_4K)
    foreach(tgt test_device matrix_c_full matrix_c_min matrix_d_full matrix_d_min test_bigcfg)
        target_compile_definitions(${tgt} PRIVATE GPIB_CFG_4882_4K)
    endforeach()
endif()

target_compile_definitions(matrix_c_full PRIVATE GPIB_CFG_ROLE=GPIB_ROLE_CONTROLLER)
target_compile_definitions(matrix_c_min PRIVATE GPIB_CFG_ROLE=GPIB_ROLE_CONTROLLER)
target_compile_definitions(test_bigcfg PRIVATE GPIB_CFG_ROLE=GPIB_ROLE_CONTROLLER)

# Pass layout options to consumers too. The minimum matrices retain their
# explicit 8-record budget except when tracing is disabled globally.
foreach(tgt gpibcore test_device matrix_c_full matrix_c_min matrix_d_full matrix_d_min test_bigcfg)
    if(NOT GPIB_PROFILE STREQUAL "CONFIG")
        target_compile_definitions(${tgt} PUBLIC GPIB_CFG_PROFILE=GPIB_PROFILE_${GPIB_PROFILE})
    endif()
    foreach(key GPIB_CFG_API GPIB_CFG_API_CLIENTS GPIB_CFG_API_SESSIONS GPIB_CFG_API_REQUESTS GPIB_CFG_API_EVENTS GPIB_CFG_API_DATA_BYTES
            GPIB_CFG_SCPI_QUERIES GPIB_CFG_ERROR_DEPTH GPIB_CFG_MESSAGE_BYTES)
        if(NOT "${${key}}" STREQUAL "")
            target_compile_definitions(${tgt} PUBLIC ${key}=${${key}})
        endif()
    endforeach()
    if(NOT GPIB_CFG_DIAG_LEVEL STREQUAL "")
        target_compile_definitions(${tgt} PUBLIC GPIB_CFG_DIAG_LEVEL=${GPIB_CFG_DIAG_LEVEL})
    endif()
    if(NOT GPIB_CFG_TRACE_EVENTS STREQUAL "" AND NOT tgt MATCHES "_min$")
        target_compile_definitions(${tgt} PUBLIC GPIB_CFG_TRACE_EVENTS=${GPIB_CFG_TRACE_EVENTS})
    endif()
endforeach()

# Optional host-only terminal smoke test using a Linux pseudo-terminal.
if(CMAKE_HOST_SYSTEM_NAME STREQUAL "Linux" AND NOT CMAKE_CROSSCOMPILING)
    find_package(Python3 3.8 QUIET COMPONENTS Interpreter)
    if(Python3_Interpreter_FOUND)
        add_test(NAME diag_uart COMMAND ${Python3_EXECUTABLE} -B
            ${CMAKE_CURRENT_SOURCE_DIR}/examples/test_gpib_log.py)
    endif()
endif()
