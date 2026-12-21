/* SPDX-License-Identifier: Apache-2.0 */
#pragma once
#include <stdint.h>
#include <stdbool.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#define printk(...) do { if (verbose) printf(__VA_ARGS__); } while (0)
extern int verbose;
#define __aligned(x) __attribute__((aligned(x)))
#define BUILD_ASSERT(c, ...) _Static_assert(c, "")
#define MAX(a,b) ((a)>(b)?(a):(b))
#define K_FOREVER 0
struct k_mutex { int x; };
#define K_MUTEX_DEFINE(n) struct k_mutex n
#define k_mutex_lock(m,t) ((void)(m))
#define k_mutex_unlock(m) ((void)(m))
#define DT_NODELABEL(x) x
#define DT_CHOSEN(x) x
#define DT_REG_SIZE(x) (384u*1024u)
#define DT_FIXED_PARTITION_ADDR(x) DT_ADDR_(x)
#define DT_ADDR_(x) ADDR_##x
#define ADDR_slot0_partition 0x20000
#define ADDR_slot1_partition 0x80000
extern int running_slot;
#define ADDR_zephyr_code_partition (running_slot ? 0x80000 : 0x20000)
enum { ID_storage_partition, ID_slot0_partition, ID_slot1_partition };
#define PARTITION_ID(x) PID_(x)
#define PID_(x) ID_##x
struct flash_area { uint8_t id; size_t fa_size; };
int flash_area_open(uint8_t id, const struct flash_area **fa);
void flash_area_close(const struct flash_area *fa);
int flash_area_read(const struct flash_area *fa, uint32_t off, void *d, size_t n);
int flash_area_write(const struct flash_area *fa, uint32_t off, const void *d, size_t n);
int flash_area_erase(const struct flash_area *fa, uint32_t off, size_t n);
bool boot_is_img_confirmed(void);
int sys_csrand_get(void *d, size_t n);
uint32_t crc32_ieee(const uint8_t *d, size_t n);
