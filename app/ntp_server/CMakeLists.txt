cmake_minimum_required(VERSION 3.20.0)
find_package(Zephyr REQUIRED HINTS $ENV{ZEPHYR_BASE})
project(ntp_server)
target_sources(app PRIVATE src/main.c src/servo.c src/ntp.c src/upstream.c src/iid_secret.c src/web.c src/gnss.c)

set(gen_dir ${ZEPHYR_BINARY_DIR}/include/generated)
generate_inc_file_for_target(app src/dashboard.html ${gen_dir}/dashboard.html.gz.inc --gzip)
