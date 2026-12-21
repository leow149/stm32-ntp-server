cmake_minimum_required(VERSION 3.20.0)
# image version 1.0.0+<build time>, written by build.sh (MCUboot boots the higher version)
if(EXISTS ${CMAKE_CURRENT_LIST_DIR}/version.conf)
  list(APPEND EXTRA_CONF_FILE ${CMAKE_CURRENT_LIST_DIR}/version.conf)
endif()

find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ntp_server)
target_sources(app PRIVATE src/main.c src/statusled.c src/health.c src/fwupdate.c src/netcfg.c src/timebase.c
	src/pps.c src/nmea.c src/servo.c src/gnss.c src/gnss_cfg.c src/gnss_dbd.c src/tempco.c src/storage.c
	src/netlog.c src/iid_secret.c src/reference.c src/leap.c src/ntp.c src/upstream.c
	src/web.c src/webbuf.c src/history.c src/metrics.c src/status.c)

set(gen_dir ${ZEPHYR_BINARY_DIR}/include/generated)
generate_inc_file_for_target(app src/dashboard.html ${gen_dir}/dashboard.html.gz.inc --gzip)
