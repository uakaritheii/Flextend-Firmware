#include "duty_guard.h"

#include <string.h>

void duty_guard_init(duty_guard_t *g, uint32_t fill_per_ms, uint32_t heat_max,
                     float rest_frac, float resume_frac)
{
    memset(g, 0, sizeof(*g));
    // Written so a NaN fraction fails the check too.
    bool ok = fill_per_ms > 0u && heat_max > 0u &&
              resume_frac >= 0.0f && resume_frac < rest_frac && rest_frac <= 1.0f;
    if (!ok) {
        g->resting = true;      // latched: rest_at 0 and resume_at 0 below keep it resting
        g->fill_per_ms = 1u;
        return;
    }
    g->fill_per_ms = fill_per_ms;
    g->heat_max = heat_max;
    g->rest_at = (uint32_t)(rest_frac * (float)heat_max);
    g->resume_at = (uint32_t)(resume_frac * (float)heat_max);
}

bool duty_guard_step(duty_guard_t *g, uint32_t dt_ms, bool driving)
{
    // Same arithmetic as C3's actuator_update(), saturating instead of wrapping.
    if (driving) {
        uint32_t add = (dt_ms > UINT32_MAX / g->fill_per_ms) ? UINT32_MAX : dt_ms * g->fill_per_ms;
        g->heat = (g->heat > UINT32_MAX - add) ? UINT32_MAX : g->heat + add;
    } else {
        g->heat = g->heat > dt_ms ? g->heat - dt_ms : 0u;
    }
    if (g->rest_at == 0u) {
        g->resting = true;      // bad params at init
    } else if (g->heat >= g->rest_at) {
        g->resting = true;
    } else if (g->heat <= g->resume_at) {
        g->resting = false;
    }
    return g->resting;
}
