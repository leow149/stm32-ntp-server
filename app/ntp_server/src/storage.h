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

#endif /* STORAGE_H_ */
