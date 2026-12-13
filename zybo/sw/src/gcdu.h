/* AERIS GCDU (glass cockpit display) - software renderer on the PS.
 *
 * The PS draws an 800x600 RGB565 frame buffer at 10 Hz and (for now) streams it
 * over UDP to the PC viewer (tools gcdu_viewer.py).  The same frame buffer can
 * later be scanned out over HDMI.
 *
 * Values are in the ICD units (kt, ft, deg, ft/min); see gcdu_state_t.
 */
#ifndef GCDU_H
#define GCDU_H

#include <stdint.h>

#define GCDU_WIDTH   800
#define GCDU_HEIGHT  600

typedef struct {
    /* flight data (ICD units) */
    int ias_kt;          /* indicated airspeed, kt            */
    int alt_ft;          /* altitude, ft                      */
    int hdg_deg;         /* heading, 0..359 deg               */
    int gs_kt;           /* ground speed, kt                  */
    int vs_fpm;          /* vertical speed, ft/min            */
    int tgt_alt_ft;      /* target altitude, ft               */
    int pitch_x10;       /* pitch, deg*10, + = nose up        */
    int roll_x10;        /* roll,  deg*10, + = right wing down */
    /* system status */
    int rpm;             /* engine rpm                        */
    int temp_x10;        /* device temperature, degC*10       */
    uint8_t gps_ok;
    uint8_t hil_active;
    uint8_t comm_ok;
    uint8_t cooling_fault;   /* 0 = ok, 1 = fault             */
    uint8_t flap_deg;        /* flap position, 0..30 deg          */
    uint8_t inst_invalid;    /* 1 = N2 flight data not valid: show --- */
    uint8_t fan_fault;       /* 1 = N3 reported cooling fan fault (B4 reason bit4) */
    uint8_t therm_sev;       /* N3 thermal severity 0..4 (from B4) */
    uint8_t temp_na;         /* 1 = temperature unavailable: show --.- */
    uint8_t rwy_state;       /* 0 = waiting, 1 = valid, 2 = expired */
    int rwy_dev_x10;         /* runway centerline deviation, px*10 (valid only) */
    /* texts (UTF-8, NULL = hidden) */
    const char *ap_text;     /* autopilot state                */
    const char *lat_mode;    /* lateral mode                   */
    const char *vert_mode;   /* vertical mode                  */
    const char *extra_mode;  /* right side of the mode bar     */
    const char *dest_name;   /* destination box, main line     */
    const char *dest_sub;    /* destination box, sub line      */
    const char *alert_main;  /* bottom banner, main line (NULL = no banner) */
    const char *alert_sub;   /* bottom banner, sub line        */
} gcdu_state_t;

extern uint16_t gcdu_fb[GCDU_WIDTH * GCDU_HEIGHT];   /* RGB565 frame buffer */

void gcdu_render(const gcdu_state_t *s);   /* draw into gcdu_fb              */
void gcdu_set_state(const gcdu_state_t *s); /* used later with the real STATE  */
void gcdu_set_runway(int state, int dev_x10); /* 0 wait, 1 valid, 2 expired; CNN result */
int  gcdu_start(void);                     /* create the 10 Hz task, 0 = OK   */
void gcdu_print(void);                     /* one status line on the UART     */

#endif
