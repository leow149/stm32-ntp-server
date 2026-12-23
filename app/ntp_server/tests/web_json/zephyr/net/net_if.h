/* SPDX-License-Identifier: Apache-2.0 */
#ifndef STUB_NET_IF_H_
#define STUB_NET_IF_H_
#include <arpa/inet.h>
#include <stdbool.h>
#define NET_AF_INET AF_INET
#define NET_AF_INET6 AF_INET6
#define NET_ADDR_PREFERRED 1
#define NET_IF_MAX_IPV6_ADDR 6
#define net_in_addr in_addr
#define net_addr_ntop inet_ntop
struct net_if_addr { struct { struct in6_addr in6_addr; } address; bool is_used; };
struct net_if_ipv6 { struct net_if_addr unicast[NET_IF_MAX_IPV6_ADDR]; };
struct net_if { struct { struct { struct net_if_ipv6 *ipv6; } ip; } config; };
struct net_if *net_if_get_default(void);
struct net_in_addr *net_if_ipv4_get_global_addr(struct net_if *i, int state);
bool net_if_is_up(struct net_if *i);
#endif
