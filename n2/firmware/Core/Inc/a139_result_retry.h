#ifndef A139_RESULT_RETRY_H
#define A139_RESULT_RETRY_H
#include "aeris132.h"

#define A139_RETRY_RESULT 64u
#define A139_RESULT_RETRY_CAP 0x1391u
#define A139_GROUND_STRAIGHT_CAP 0x1392u
#define A139_STREAM_STRAIGHT_GROUND 65u
#define A139_RETRY_AFTER_MS 70u
#define A139_RESULT_DEADLINE_MS 120u

typedef struct {
    uint32_t token, seq, stamp;
    size_t length;
    uint8_t retried;
    uint8_t wire[1 + R74_MAX_WIRE]; /* Recovery sends a leading frame delimiter. */
} A139ResultCache;

static inline void a139_cache_result(A139ResultCache *cache, uint32_t kind,
                                     uint32_t token, uint32_t seq, uint32_t now,
                                     const uint8_t *payload, uint32_t length)
{
    cache->token = token;
    cache->seq = seq;
    cache->stamp = now;
    cache->retried = 0;
    cache->wire[0] = 0;
    cache->length = r74_pack(kind, token, seq, payload, length, cache->wire + 1);
}

/* Call after running the authority and transport guards. A query never
 * refreshes session freshness, changes controller state, or advances seq. */
static inline int a139_take_cached_result(A139ResultCache *cache, const A132Session *s,
                                          const R74Message *query, uint32_t now)
{
    if (query->kind != A139_RETRY_RESULT || query->len || !query->token ||
        query->token != s->token || query->token != cache->token ||
        !query->seq || query->seq != s->seq || query->seq != cache->seq ||
        s->part || s->fault || (!s->stream_enabled && !s->done) ||
        !cache->length || cache->retried || now - cache->stamp >= A139_RESULT_DEADLINE_MS)
        return 0;

    cache->retried = 1;
    return 1;
}
#endif
