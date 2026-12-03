#include "spring.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool fin(float v) { return isfinite(v) != 0; }

static bool params_ok(const spring_params_t *p)
{
    return p != NULL && fin(p->theta_min_rad) && fin(p->theta_max_rad) && p->theta_min_rad < p->theta_max_rad &&
           fin(p->step) && p->step > 1.0f && fin(p->deadband_n) && p->deadband_n >= 0.0f &&
           fin(p->f_min_n) && fin(p->f_max_n) && p->f_min_n > p->deadband_n && p->f_min_n < p->f_max_n &&
           fin(p->f_start_n) && p->f_start_n >= p->f_min_n && p->f_start_n <= p->f_max_n &&
           p->level_min <= p->level_max && p->reps_per_set >= 1u && p->up_reps <= p->reps_per_set &&
           p->down_reps <= p->up_reps && p->sets >= 1u && fin(p->rearm_frac) && fin(p->start_frac) &&
           fin(p->reach_frac) && p->rearm_frac > 0.0f && p->rearm_frac < p->start_frac &&
           p->start_frac < p->reach_frac && p->reach_frac <= 1.0f && fin(p->set_rest_s) && p->set_rest_s >= 0.0f &&
           fin(p->arrive_tol_rad) && p->arrive_tol_rad > 0.0f && fin(p->dt_s) && p->dt_s > 0.0f;
}

float spring_f_full(const spring_params_t *p, int32_t level)
{
    if (!params_ok(p)) {
        return NAN;
    }
    float f = p->f_start_n * powf(p->step, (float)level);
    if (!fin(f) || f > p->f_max_n) {
        f = p->f_max_n;
    }
    if (f < p->f_min_n) {
        f = p->f_min_n;
    }
    return f;
}

bool spring_init(spring_t *s, const spring_params_t *p, int32_t level)
{
    if (s == NULL) {
        return false;
    }
    memset(s, 0, sizeof(*s));
    if (!params_ok(p) || level < p->level_min || level > p->level_max) {
        s->phase = SPRING_BAD;
        return false;
    }
    s->p = *p;
    s->phase = SPRING_ACTIVE;
    s->level = level;
    s->f_full_n = spring_f_full(p, level);
    // Tick count, not a float sum: adding 1 ms 30 000 times in float drifts by tens of ms.
    float n = ceilf(p->set_rest_s / p->dt_s - 1e-3f);
    s->rest_ticks_needed = n >= 4.0e9f ? 4000000000u : (uint32_t)n;
    return true;
}

float spring_k(const spring_t *s)
{
    if (s == NULL || s->phase == SPRING_BAD) {
        return NAN;
    }
    return (s->f_full_n - s->p.deadband_n) / (s->p.theta_max_rad - s->p.theta_min_rad);
}

// Level rule after a set. Moves only if F_full actually changes (the clamp can make a step do nothing).
static int32_t level_rule(spring_t *s)
{
    int32_t d = 0;
    if (s->reached >= s->p.up_reps) {
        d = 1;
    } else if (s->reached < s->p.down_reps) {
        d = -1;
    }
    int32_t nl = s->level + d;
    if (d == 0 || nl < s->p.level_min || nl > s->p.level_max) {
        return 0;
    }
    float nf = spring_f_full(&s->p, nl);
    if ((d > 0 && !(nf > s->f_full_n)) || (d < 0 && !(nf < s->f_full_n))) {
        return 0;
    }
    s->level = nl;
    s->f_full_n = nf;
    return d;
}

uint32_t spring_step(spring_t *s, float theta_target_rad, bool duty_rest)
{
    if (s == NULL || s->phase == SPRING_BAD || s->phase == SPRING_DONE) {
        return 0u;
    }
    uint32_t ev = 0u;
    bool ok = fin(theta_target_rad);
    float frac = ok ? (theta_target_rad - s->p.theta_min_rad) / (s->p.theta_max_rad - s->p.theta_min_rad) : 0.0f;

    if (s->phase == SPRING_SET_REST) {
        if (s->rest_ticks < UINT32_MAX) {
            s->rest_ticks++;
        }
        bool home = ok && fabsf(theta_target_rad - s->p.theta_min_rad) <= s->p.arrive_tol_rad;
        if (s->rest_ticks >= s->rest_ticks_needed && home) {
            s->phase = SPRING_ACTIVE;
            s->in_try = false;
            s->armed = frac < s->p.rearm_frac;  // usually true at theta_min; if not, a later tick below rearm arms it
            ev |= SPRING_EV_K_CHANGE;
        }
        return ev;
    }

    // ACTIVE
    if (!ok) {
        return 0u;
    }
    if (s->in_try) {
        if (duty_rest) {
            s->spoiled = true;
        }
        if (frac > s->peak_frac) {
            s->peak_frac = frac;
        }
        if (frac < s->p.rearm_frac) {
            s->in_try = false;
            s->armed = true;
            if (s->spoiled) {
                ev |= SPRING_EV_SPOILED;
            } else {
                s->last_try_reached = s->peak_frac >= s->p.reach_frac;
                s->last_try_peak_frac = s->peak_frac;
                s->tries++;
                if (s->last_try_reached) {
                    s->reached++;
                }
                ev |= SPRING_EV_TRY;
                if (s->tries >= s->p.reps_per_set) {
                    s->last_set_reached = s->reached;
                    s->last_set_dlevel = level_rule(s);
                    s->sets_done++;
                    s->tries = 0u;
                    s->reached = 0u;
                    ev |= SPRING_EV_SET_DONE;
                    if (s->sets_done >= s->p.sets) {
                        s->phase = SPRING_DONE;
                        ev |= SPRING_EV_DONE;
                    } else {
                        s->phase = SPRING_SET_REST;
                        s->rest_ticks = 0u;
                    }
                }
            }
        }
    } else if (frac < s->p.rearm_frac) {
        s->armed = true;
    } else if (s->armed && frac > s->p.start_frac) {
        s->in_try = true;
        s->armed = false;
        s->spoiled = duty_rest;
        s->peak_frac = frac;
    }
    return ev;
}

bool spring_force_allowed(const spring_t *s)
{
    return s != NULL && s->phase == SPRING_ACTIVE;
}
