/*
 * fan_link.h - N3 side of the link to the N4 fan board (USART1 PA9/D8 TX, PA10/D2 RX, 115200 8N1).
 * Usage: fan_link_init() once before the scheduler starts. TwinTask calls fan_link_request() every step; the
 *        link task repeats the last request at 10 Hz (N4 goes to 100 % when it hears nothing for 1 s).
 */
#ifndef FAN_LINK_H
#define FAN_LINK_H

#include "fan_proto.h"

#define FAN_LINK_TX_MS     100U
#define FAN_LINK_FRESH_MS  350U    /* team ICD: status older than this is stale (N4 sends at 10 Hz) */

void fan_link_init(void);                  /* configures USART1 itself, no .ioc change needed */
void fan_link_request(uint8_t duty_pct, float t_case);   /* duty to keep requesting; t_case only colours the fan LED (NAN = unknown) */
void fan_link_clear_fault(void);           /* asks N4 to clear its latched fault (sent in the next 3 frames) */
enum { FAN_INJ_NONE = 0, FAN_INJ_CUT = 1, FAN_INJ_SILENT = 2 };
void fan_link_inject(uint8_t mode);        /* demo faults: CUT = fan power off, SILENT = also treat N4 as not answering */
uint8_t fan_link_injected(void);
int  fan_link_get(fan_status_t *out);      /* 1 = fresh status, 0 = N4 silent (out = last known / zeros) */
int  fan_link_mode(void);                  /* real fan mode 0/1/2 for the twin, -1 = N4 silent */
void fan_link_counters(uint32_t *ok, uint32_t *bad);

#endif
