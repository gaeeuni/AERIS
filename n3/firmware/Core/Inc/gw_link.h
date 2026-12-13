/*
 * gw_link.h - N3 side of the fault gateway link to N1 (team ICD L4): USART3, PB10/D6 TX, PB11 (CN10-18) RX, 115200 8N1.
 * Usage: gw_link_init() once before the scheduler starts; gw_link_publish() after every evaluation.
 *        The task repeats the last message at 10 Hz and sends a new event at once (up to 3 times until N1 ACKs it).
 */
#ifndef GW_LINK_H
#define GW_LINK_H

#include "therm_health.h"

void gw_link_init(uint32_t entropy);      /* any value that differs from boot to boot: becomes the boot ID */
void gw_link_publish(const th_msg_t *m);
/* text line for the console: counters and the last THERM_HEALTH frame in hex (decode: tools/therm_health_rx.py --hex) */
void gw_link_info(char *line, unsigned n);

#endif
