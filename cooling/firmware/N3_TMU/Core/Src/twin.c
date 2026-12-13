/* twin.c — 2-node RC thermal twin (dT-dependent natural convection) + 3-state EKF (see twin.h). Mirror: cooling/model/twin_ref.py */
#include "twin.h"

#include <math.h>
#include <string.h>

/* ---- tuning ---- */
#define Q_TW       1.0e-3f    /* process noise per second: winding temperature [K^2/s] */
#define Q_TC       1.0e-4f    /* case temperature [K^2/s] */
#define Q_G        2.0e-7f    /* conductance random walk [(W/K)^2/s] -> adapts in minutes */
#define R_MEAS     0.0225f    /* NTC noise (0.15 K)^2 */
#define P0_TW      1.0f
#define P0_TC      0.25f
#define P0_G       9.0e-4f    /* (0.03 W/K)^2, i.e. R_ca roughly +-25 % at start */
#define GATE_SIGMA 4.0f       /* residual gate: |y| > 4 sigma AND > GATE_MIN_K -> spike */
#define GATE_MIN_K 1.5f
#define RESYNC_N   10         /* this many rejected samples in a row -> trust the sensor again */
#define G_MIN      0.02f      /* R_ca 50 K/W */
#define G_MAX      1.0f       /* R_ca 1 K/W */
#define PRED_DT    5.0f
#define PRED_N     ((int)(TWIN_HORIZON_S / PRED_DT))   /* 120 Euler steps */
#define PHI_EVERY  6          /* look-ahead: refresh phi every 6 steps (30 s) -> <= 20 powf per mode */

static twin_params_t prm;
static float x[3];            /* T_w, T_c, G (fan-off conductance at dT = dt_ref) */
static float P[3][3];
static bool  inited;
static bool  hold_g;          /* R_ca adaptation frozen */
static uint8_t rec_prev;       /* last fan recommendation (hysteresis) */
static int   reject_run;
static float phi_lo[TWIN_FAN_MODES];   /* phi at dt_min (clamped value), per mode */

void twin_init(const twin_params_t *p)
{
    prm = *p;
    if (!(prm.dt_ref > 0.0f)) prm.dt_ref = 35.0f;
    if (!(prm.dt_min > 0.0f)) prm.dt_min = 2.0f;
    for (int m = 0; m < TWIN_FAN_MODES; m++) {
        if (!(prm.phi_n[m] >= 0.0f && prm.phi_n[m] <= 1.0f)) prm.phi_n[m] = 0.0f;
        phi_lo[m] = (prm.phi_n[m] == 0.0f) ? 1.0f : powf(prm.dt_min / prm.dt_ref, prm.phi_n[m]);
    }
    twin_reset();
}

/* natural-convection factor phi_m(dT) = (max(dT, dt_min)/dt_ref)^n_m; one powf at most */
static float phi_of(int m, float dT)
{
    if (prm.phi_n[m] == 0.0f) return 1.0f;
    if (!(dT > prm.dt_min)) return phi_lo[m];             /* clamped (also dT <= 0, NaN) */
    return powf(dT / prm.dt_ref, prm.phi_n[m]);
}

void twin_reset(void)
{
    inited = false;
    reject_run = 0;
}

void twin_hold_rca(bool hold) { hold_g = hold; }

static void start(float t_meas, float t_amb)
{
    (void)t_amb;
    x[0] = t_meas;                       /* assume thermal equilibrium at start */
    x[1] = t_meas;
    x[2] = 1.0f / prm.r_ca0;
    memset(P, 0, sizeof P);
    P[0][0] = P0_TW;
    P[1][1] = P0_TC;
    P[2][2] = P0_G;
    inited = true;
    reject_run = 0;
}

/* time derivatives of the two temperatures */
static void deriv(float tw, float tc, float g_eff, float p_w, float ta, float *dtw, float *dtc)
{
    float q_wc = (tw - tc) / prm.r_wc;
    *dtw = (p_w - q_wc) / prm.c_w;
    *dtc = (q_wc - g_eff * (tc - ta)) / prm.c_c;
}

static void predict(float dt, float p_w, float ta, int m)
{
    float tw = x[0], tc = x[1], g = x[2];
    float k  = prm.fan_gain[m];
    float d  = tc - ta;
    float ph = phi_of(m, d);                               /* computed once per step */
    float dtw, dtc;
    deriv(tw, tc, g * k * ph, p_w, ta, &dtw, &dtc);

    /* Jacobian of the continuous model, F = I + dt*J.
     * q = G*k*phi(d)*d:  dq/dTc = G*k*phi*(1+n) (phi' = n*phi/d), = G*k*phi when clamped
     *                    dq/dG  = k*phi*d */
    float s  = (prm.phi_n[m] != 0.0f && d > prm.dt_min) ? 1.0f + prm.phi_n[m] : 1.0f;
    float a  = 1.0f / (prm.r_wc * prm.c_w);
    float b  = 1.0f / (prm.r_wc * prm.c_c);
    float F[3][3] = {
        { 1.0f - dt * a, dt * a,                                   0.0f },
        { dt * b,        1.0f - dt * (b + g * k * ph * s / prm.c_c), -dt * k * ph * d / prm.c_c },
        { 0.0f,          0.0f,                                     1.0f },
    };

    x[0] = tw + dt * dtw;
    x[1] = tc + dt * dtc;

    float FP[3][3], Pn[3][3];
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            float s = 0.0f;
            for (int m = 0; m < 3; m++) s += F[i][m] * P[m][j];
            FP[i][j] = s;
        }
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) {
            float s = 0.0f;
            for (int m = 0; m < 3; m++) s += FP[i][m] * F[j][m];
            Pn[i][j] = s;
        }
    Pn[0][0] += Q_TW * dt;
    Pn[1][1] += Q_TC * dt;
    Pn[2][2] += Q_G * dt;
    memcpy(P, Pn, sizeof P);
}

/* measurement z = T_c (H = [0 1 0]); returns false if the sample was gated out */
static bool update(float z)
{
    float y = z - x[1];
    float S = P[1][1] + R_MEAS;
    if (fabsf(y) > GATE_SIGMA * sqrtf(S) && fabsf(y) > GATE_MIN_K) {
        if (++reject_run < RESYNC_N) return false;
        /* the sensor disagrees for a long time: it is the model that is wrong -> re-sync */
        float g = x[2];
        start(z, 0.0f);
        x[2] = g;
        return true;
    }
    reject_run = 0;

    float K[3] = { P[0][1] / S, P[1][1] / S, P[2][1] / S };
    for (int i = 0; i < 3; i++) x[i] += K[i] * y;

    float row1[3] = { P[1][0], P[1][1], P[1][2] };
    for (int i = 0; i < 3; i++)
        for (int j = 0; j < 3; j++) P[i][j] -= K[i] * row1[j];
    for (int i = 0; i < 3; i++)                         /* keep it symmetric */
        for (int j = i + 1; j < 3; j++) P[i][j] = P[j][i] = 0.5f * (P[i][j] + P[j][i]);

    if (x[2] < G_MIN) x[2] = G_MIN;
    if (x[2] > G_MAX) x[2] = G_MAX;
    return true;
}

void twin_step(float dt, float p_w, float t_amb, float t_case_meas, uint8_t fan_mode,
               twin_out_t *out)
{
    if (fan_mode >= TWIN_FAN_MODES) fan_mode = TWIN_FAN_MODES - 1;
    bool meas_ok = !isnan(t_case_meas);

    if (!inited) {
        if (!meas_ok) { memset(out, 0, sizeof *out); return; }
        start(t_case_meas, t_amb);
        rec_prev = 0;
    }
    if (isnan(t_amb)) t_amb = x[1];                     /* no ambient (also at the start): hold (no exchange) */

    predict(dt, p_w, t_amb, fan_mode);
    if (hold_g) P[0][2] = P[2][0] = P[1][2] = P[2][1] = 0.0f;   /* no correlation -> the gain for G is 0 */
    out->meas_rejected = 0;
    if (meas_ok) {
        out->innov = t_case_meas - x[1];
        out->meas_rejected = update(t_case_meas) ? 0 : 1;
    }

    float phi_now = phi_of(fan_mode, x[1] - t_amb);
    out->valid      = 1;
    out->t_w        = x[0];
    out->t_c        = x[1];
    out->r_ca       = 1.0f / x[2];
    out->r_ca_sigma = sqrtf(P[2][2] > 0 ? P[2][2] : 0) / (x[2] * x[2]);
    out->r_ca_now   = 1.0f / (x[2] * prm.fan_gain[fan_mode] * phi_now);

    /* look-ahead per fan mode (explicit Euler, phi refreshed every PHI_EVERY steps) */
    out->fan_rec = TWIN_FAN_MODES - 1;
    bool rec_set = false;
    for (int m = 0; m < TWIN_FAN_MODES; m++) {
        float gk = x[2] * prm.fan_gain[m];
        float tw = x[0], tc = x[1];
        float ph = (m == fan_mode) ? phi_now : phi_of(m, tc - t_amb);
        for (int i = 0; i < PRED_N; i++) {
            if (i > 0 && (i % PHI_EVERY) == 0) ph = phi_of(m, tc - t_amb);
            float dtw, dtc;
            deriv(tw, tc, gk * ph, p_w, t_amb, &dtw, &dtc);
            tw += PRED_DT * dtw;
            tc += PRED_DT * dtc;
        }
        out->tc_pred[m] = tc;
        out->tw_pred[m] = tw;

        /* steady state: P = gk*phi(dT)*dT, closed form (monotonic in dT, unique root) */
        float n = prm.phi_n[m], dss;
        if (n == 0.0f || p_w <= gk * phi_lo[m] * prm.dt_min)
            dss = p_w / (gk * phi_lo[m]);                  /* linear branch (n = 0 or dT <= dt_min) */
        else
            dss = prm.dt_ref * powf(p_w / (gk * prm.dt_ref), 1.0f / (1.0f + n));
        out->tc_ss[m] = t_amb + dss;
        float lim = TWIN_TC_TARGET_C - ((m < (int)rec_prev) ? TWIN_TC_HYST_C : 0.0f);
        if (!rec_set && out->tc_ss[m] < lim) { out->fan_rec = (uint8_t)m; rec_set = true; }
    }
    rec_prev = out->fan_rec;

    uint8_t h = TWIN_OK;
    if (out->tc_ss[fan_mode] >= TWIN_TC_WARN_C || out->r_ca > 1.4f * prm.r_ca0) h = TWIN_WARN;
    if (x[1] >= TWIN_TC_CRIT_C || x[0] >= TWIN_TW_CRIT_C ||
        out->tw_pred[fan_mode] >= TWIN_TW_CRIT_C) h = TWIN_CRIT;
    out->health = h;
}
