/* twin.h — real-time thermal digital twin of the 17HS4023 motor (runs on N3 / TMU)
 *
 * Model: 2-node lumped RC network, parameters from the Ansys Icepak transient fit
 *   C_w dT_w/dt = P - (T_w - T_c)/R_wc
 *   C_c dT_c/dt = (T_w - T_c)/R_wc - G*k_fan[m]*phi_m(dT)*(T_c - T_a)
 *   phi_m(dT) = (max(dT, dt_min)/dt_ref)^n[m],  dT = T_c - T_a
 *   G = 1/R_ca: fan-off case->ambient conductance AT dT = dt_ref (operating-point independent).
 *   n = 0.16 for natural convection (Icepak v=0: R_ca 9.08 -> 7.81 K/W for dT 18 -> 47 K),
 *   n = 0 with the fan (Icepak v=2 m/s: R_ca 4.35 / 4.39 / 4.42 K/W at 2 / 3.92 / 6 W).
 *
 * Estimator: 3-state extended Kalman filter x = [T_w, T_c, G]
 *   - T_w  : winding temperature, not measured -> virtual sensor
 *   - T_c  : case temperature, corrected by the NTC every second (spikes are gated out)
 *   - G    : case->ambient conductance, adapted online (cooling degradation shows up here)
 * Prediction: for every fan mode the model is run forward (horizon) and to steady state,
 *   giving the recommended (lowest sufficient) fan mode and a health level.
 *
 * Pure C, no RTOS / HAL calls: the same code is mirrored in cooling/model/twin_ref.py.
 */
#ifndef TWIN_H
#define TWIN_H

#include <stdbool.h>
#include <stdint.h>

#define TWIN_FAN_MODES   3        /* 0 = off, 1 = 50 %, 2 = 100 % */

/* health limits (case / winding) */
#define TWIN_TC_WARN_C   50.0f    /* steady state above this in the current fan mode -> WARN */
#define TWIN_TC_TARGET_C 35.0f    /* cooling set point: fan_rec = lowest mode whose steady state is below this */
#define TWIN_TC_HYST_C   2.0f     /* stepping the fan DOWN needs this extra margin (no chatter) */
#define TWIN_TC_CRIT_C   65.0f
#define TWIN_TW_CRIT_C   90.0f
#define TWIN_HORIZON_S   600.0f   /* look-ahead for tc_pred / tw_pred */

enum { TWIN_OK = 0, TWIN_WARN = 1, TWIN_CRIT = 2 };

typedef struct {
    float r_wc;                        /* winding -> case [K/W] */
    float c_w;                         /* winding node heat capacity [J/K] */
    float c_c;                         /* case node heat capacity [J/K] */
    float r_ca0;                       /* nominal case -> ambient, fan off [K/W] */
    float fan_gain[TWIN_FAN_MODES];    /* conductance multiplier per fan mode (at dt_ref) */
    float phi_n[TWIN_FAN_MODES];       /* exponent of the dT dependence per fan mode (0 = linear) */
    float dt_ref;                      /* [K] dT at which r_ca0 / fan_gain are defined */
    float dt_min;                      /* [K] phi is frozen below this dT (bounded Jacobian, dT <= 0) */
} twin_params_t;

typedef struct {
    float   t_w, t_c;                  /* estimated winding / case temperature [C] */
    float   r_ca;                      /* adapted case->ambient resistance, fan off, at dt_ref [K/W]
                                          (stationary health indicator) */
    float   r_ca_now;                  /* resistance actually in effect now: 1/(G*k_fan*phi(dT)) [K/W]
                                          (steady state: T_c - T_a = P * r_ca_now) */
    float   r_ca_sigma;                /* 1-sigma uncertainty of r_ca [K/W] */
    float   innov;                     /* last residual  T_case(meas) - T_c(pred) [K] */
    float   tc_pred[TWIN_FAN_MODES];   /* case temperature after TWIN_HORIZON_S, per fan mode */
    float   tw_pred[TWIN_FAN_MODES];   /* winding temperature after TWIN_HORIZON_S */
    float   tc_ss[TWIN_FAN_MODES];     /* steady-state case temperature per fan mode */
    uint8_t fan_rec;                   /* lowest fan mode whose steady state stays below WARN */
    uint8_t health;                    /* TWIN_OK / TWIN_WARN / TWIN_CRIT */
    uint8_t meas_rejected;             /* 1 if this sample's T_case was gated out as a spike */
    uint8_t valid;                     /* 0 until the filter has been initialised */
} twin_out_t;

void twin_init(const twin_params_t *p);
void twin_reset(void);                 /* re-initialise from the next measurement */

/* true: keep R_ca fixed (the real fan state is unknown, so cooling must not be learned as R_ca) */
void twin_hold_rca(bool hold);

/* one estimator step: dt [s], heat input p_w [W], ambient t_amb [C],
 * measured case temperature (NAN if invalid), current fan mode */
void twin_step(float dt, float p_w, float t_amb, float t_case_meas, uint8_t fan_mode,
               twin_out_t *out);

#endif
