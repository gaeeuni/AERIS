#ifndef A139_OBSERVATION_H
#define A139_OBSERVATION_H
#include "aeris132.h"

/* Session data is the fragment assembly buffer. Keep the last accepted sample
 * separate so a partial frame cannot change the instruments. */
typedef struct {
    uint8_t data[320];
    uint32_t stamp;
    uint8_t have;
} A139Observation;

static inline void a139_commit_observation(A139Observation *obs, const A132Session *s, uint32_t now)
{
    memcpy(obs->data, s->data, sizeof obs->data);
    obs->stamp = now;
    obs->have = 1;
}

static inline int a139_observation_fresh(const A139Observation *obs, const A132Session *s, uint32_t now)
{
    return obs->have && s->stream_enabled && !s->fault && !s->done &&
           now - obs->stamp < A132_TIMEOUT_MS;
}
#endif
