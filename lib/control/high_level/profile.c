#include "profile.h"

#include <math.h>
#include <stddef.h>

bool profile_init(profile_t *p, float hard_min, float hard_max, float min_span)
{
    if (p == NULL) {
        return false;
    }
    p->hard_min = hard_min;
    p->hard_max = hard_max;
    p->min_span = min_span;
    p->params_ok = isfinite(hard_min) && isfinite(hard_max) && isfinite(min_span) &&
                   min_span > 0.0f && (hard_max - hard_min) >= min_span;
    profile_clear(p);
    return p->params_ok;
}

void profile_clear(profile_t *p)
{
    if (p == NULL) {
        return;
    }
    p->has_min = false;
    p->has_max = false;
    p->theta_min = NAN;
    p->theta_max = NAN;
}

static bool in_hard(const profile_t *p, float th)
{
    return p != NULL && p->params_ok && isfinite(th) && th >= p->hard_min && th <= p->hard_max;
}

bool profile_set_min(profile_t *p, float theta_rad)
{
    if (!in_hard(p, theta_rad)) {
        return false;
    }
    float top = p->has_max ? p->theta_max : p->hard_max;
    if (top - theta_rad < p->min_span) {
        return false;
    }
    p->theta_min = theta_rad;
    p->has_min = true;
    return true;
}

bool profile_set_max(profile_t *p, float theta_rad)
{
    if (!in_hard(p, theta_rad)) {
        return false;
    }
    float bottom = p->has_min ? p->theta_min : p->hard_min;
    if (theta_rad - bottom < p->min_span) {
        return false;
    }
    p->theta_max = theta_rad;
    p->has_max = true;
    return true;
}

bool profile_ready(const profile_t *p)
{
    return p != NULL && p->params_ok && p->has_min && p->has_max;
}
