/* SPDX-License-Identifier: Apache-2.0 */
/* Console copy in a RAM ring, read back by the /log endpoint. */
#ifndef NETLOG_H_
#define NETLOG_H_

#include <stddef.h>

uint32_t netlog_span(uint32_t *first);                    /* ring holds [first, end) */
size_t netlog_read_at(uint32_t pos, char *out, size_t max); /* copy from position pos */

#endif /* NETLOG_H_ */
