#ifndef FCU_LANDING15L_H
#define FCU_LANDING15L_H
#include "fcu_math.h"

/* MSFS only. Orthogonal fit of marks P001-P005 from
 * references/AERIS_MSFS_Runway_Survey_Profile.json, projected by r102_position.
 * x is right of the old axis; y is still measured from the old approach end. */
static const double landing15l_offset_m = 0.09249054271921674;
static const double landing15l_slope = -0.00012212022871656078;
static const double landing15l_heading = 144.54979623922677;

static inline double landing15l_center_x(double along_m)
{
    return landing15l_offset_m + landing15l_slope * along_m;
}

/* Keep the inherited downwind entry, first turn and all waypoint y values.
 * Blend the small lateral correction across base and the final turn, then
 * follow the survey line through final and rollout. Recompute the arc-length
 * indexes because the lateral motion changes the distance between points. */
static inline void landing15l_align_path(r102_Path *path)
{
    const double base = path->base, final_turn = path->final_turn, final = path->final;
    for (size_t i = 1; i < path->count; ++i) {
        const double distance = path->s[i];
        if (distance <= base) continue;
        const double t = clamp_d((distance - base) / (final - base), 0., 1.);
        const double weight = t * t * (3. - 2. * t);
        path->p[i].x += weight * landing15l_center_x(path->p[i].y);
        path->s[i] = path->s[i - 1] + r102_distance(path->p[i - 1], path->p[i]);
        if (distance == final_turn) path->final_turn = path->s[i];
        if (distance == final) path->final = path->s[i];
    }
}
#endif
