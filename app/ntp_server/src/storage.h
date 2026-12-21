/* SPDX-License-Identifier: Apache-2.0 */
/* Persistent settings in flash: IID secret and 20-byte typed records. */
#ifndef STORAGE_H_
#define STORAGE_H_

#include <stdint.h>
#include <stddef.h>

#define STORAGE_DATA_LEN 20
#define STORAGE_POS    1   /* surveyed antenna position */
#define STORAGE_TEMPCO 2   /* crystal temperature model */

int storage_iid_get(uint8_t *secret, size_t len);
int storage_get(uint8_t type, void *data);
int storage_put(uint8_t type, const void *data);
/* scratch blobs (in the idle image slot, storage.c) */
#define STORAGE_BLOB_DBD     0  /* GNSS navigation database dump */
#define STORAGE_BLOB_JOURNAL 1  /* compaction journal (internal) */
#define STORAGE_BLOB_TYPES   2

/* The GNSS database blob (the latest one wins). get: -ENOENT none, -EIO corrupt. put: buf
 * must have room for len rounded up to 32 bytes (cap); the padding is overwritten. put fails
 * with -EACCES while the scratch area is not safe to write (image not confirmed, update).
 */
int storage_blob_get(void *buf, size_t max, size_t *len);
int storage_blob_put(void *buf, size_t len, size_t cap);
/* "ok" or why the scratch area (and with it protected compaction) is unavailable */
const char *storage_scratch_state(void);

#endif /* STORAGE_H_ */
