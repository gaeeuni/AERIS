/* N2 -> Zybo STATE (UART Lite RX, Pmod JC2, 230400 8N1), interrupt driven.
 * Packet layout: see N2_STATE_spec.md (37 bytes, little endian, 20 Hz). */
#ifndef N2_STATE_H
#define N2_STATE_H
#include "xil_types.h"
#include "a135.h"

#define N2S_LEN 37
typedef struct {
    u8  flap_deg; u8  flags; u8 temp_valid;          /* b0 gps_ok b1 hil_active b2 comm_ok b3 cooling_fault */
    int ias_x10, alt_ft, hdg_x10, gs_x10, vs_fpm, tgt_alt_ft;
    int pitch_x10, roll_x10, rpm, temp_x10;
    u8  ap_state, lat_mode, vert_mode, extra_mode, dest_id, alert_code;
} n2_state_t;

/* MISSION (N2 -> Zybo, 12 bytes): authority/phase/alert/thermal/page + ack of the Uno button event */
typedef struct { u8 auth, phase, alert, therm, page, ack, result; } n2_mission_t;
int  n2_mission_get(n2_mission_t *out, u32 *age_ms);   /* 1 = have one */

int  n2_state_init(void);                 /* 0 = OK, call after n2_link_init() */
int  n2_state_get(n2_state_t *out, u32 *age_ms);  /* 1 = have a packet; age since last good one */
u32  n2_state_good(void);
u32  n2_state_bad(void);
void n2_state_print(void); /* original udp_rx.c statistics hook */
typedef struct {u8 flags; int32_t x,y; uint16_t heading_x10; int32_t vision_px_x10;} n2_preview_t;
int n2_thermal_get(A135Therm *out,u32 *age_ms);
int n2_preview_get(n2_preview_t *out,u32 *age_ms);
int n2_challenge_get(u32 *token,u32 *challenge,u32 *age_ms);
/* Renderer API: never use raw STATE directly for a display. */
#define N2_DISPLAY_STALE_MS 500u
#define N2_MISSION_STALE_MS 150u
typedef struct {
    n2_state_t state;
    n2_mission_t mission;
    n2_preview_t preview;
    u32 state_age_ms, mission_age_ms, preview_age_ms;
    u8 state_fresh, instruments_valid, temperature_valid, mission_fresh;
    u8 preview_fresh, straight_preview, diversion_preview;
} n2_display_t;
void n2_display_get(n2_display_t *out);
/* Writes a NUL-terminated string; buffer must be at least 16 bytes. */
void n2_display_temperature(const n2_display_t *d, char out[16]);
const char *n2_display_mode(const n2_display_t *d);
#endif
