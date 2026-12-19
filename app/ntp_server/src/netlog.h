/* Console copy in a RAM ring, read back by the /log endpoint. */
#ifndef NETLOG_H_
#define NETLOG_H_

#include <stddef.h>

size_t netlog_read(char *out, size_t max);

#endif /* NETLOG_H_ */
