/* SPDX-License-Identifier: Apache-2.0 */
/* Persistent RFC 7217 secret: generated once from the hardware RNG, kept in flash (storage.c). */
#include <stddef.h>
#include <stdint.h>

#include "storage.h"

int net_ipv6_iid_stable_secret_get(uint8_t *secret, size_t len)
{
	return storage_iid_get(secret, len);
}
