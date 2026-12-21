# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.20.0)
# image version 1.0.0+<build time>, written by build.sh (MCUboot boots the higher version)
if(EXISTS ${CMAKE_CURRENT_LIST_DIR}/version.conf)
  list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/version.conf)
endif()
# site settings (service addresses, DNS server), not in the repo: see local.conf.example
if(EXISTS ${CMAKE_CURRENT_LIST_DIR}/local.conf)
  list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/local.conf)
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ntp_server)
target_sources(app PRIVATE src/main.c src/statusled.c src/health.c src/fwupdate.c src/netcfg.c src/timebase.c
	src/pps.c src/nmea.c src/servo.c src/gnss.c src/gnss_cfg.c src/gnss_dbd.c src/gnss_osnma.c src/tempco.c src/storage.c
	src/netlog.c src/iid_secret.c src/reference.c src/leap.c src/ntp.c src/upstream.c
	src/web.c src/webbuf.c src/uart_bridge.c src/history.c src/metrics.c src/status.c)

set(gen_dir ${ZEPHYR_BINARY_DIR}/include/generated)

# Network UART bridge key (src/uart_bridge.c): 32 random bytes OUTSIDE the repo, compiled into
# a header in the build directory. Without the file the bridge is left out.
set(UART_BRIDGE_KEY_FILE "$ENV{HOME}/.config/ntp-nucleo/uart-bridge.key")
if(EXISTS ${UART_BRIDGE_KEY_FILE})
  file(READ ${UART_BRIDGE_KEY_FILE} key_hex HEX)
  string(LENGTH "${key_hex}" key_len)
  if(NOT key_len EQUAL 64)
    message(FATAL_ERROR "${UART_BRIDGE_KEY_FILE} must hold exactly 32 bytes")
  endif()
  string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," key_bytes "${key_hex}")
  file(CONFIGURE OUTPUT ${gen_dir}/uart_bridge_key.h
       CONTENT "#define UART_BRIDGE_KEY_BYTES {${key_bytes}}\n" @ONLY)
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${UART_BRIDGE_KEY_FILE})
  target_compile_definitions(app PRIVATE UART_BRIDGE_KEY=1)
  message(STATUS "uart bridge: key from ${UART_BRIDGE_KEY_FILE}")
else()
  message(STATUS "uart bridge: no key file, bridge not built")
endif()
generate_inc_file_for_target(app src/dashboard.html ${gen_dir}/dashboard.html.gz.inc --gzip)
