#include "resist.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

bool resist_init(resist_t *r, const resist_params_t *p)
{
    if (r == NULL) {
        return false;
    }
    memset(r, 0, sizeof(*r));
    r->ok = p != NULL && isfinite(p->window_s) && p->window_s > 0.0f &&
            isfinite(p->lag_rad) && p->lag_rad > 0.0f &&
            isfinite(p->min_progress_rad) && p->min_progress_rad > 0.0f &&
            isfinite(p->keep_rad) && p->keep_rad >= 0.0f && p->keep_rad <= p->lag_rad &&
            isfinite(p->dt_s) && p->dt_s > 0.0f;
    if (r->ok) {
        r->p = *p;
    }
    return r->ok;
}

void resist_reset(resist_t *r)
{
    if (r != NULL) {
        r->dir = 0;
        r->t = 0.0f;
        r->sum = 0.0f;
        r->n = 0u;
        r->have_prev = false;
    }
}

bool resist_step(resist_t *r, float theta_cmd_rad, float theta_meas_rad)
{
    if (r == NULL || !r->ok) {
        return false;
    }
    if (!isfinite(theta_cmd_rad) || !isfinite(theta_meas_rad)) {
        resist_reset(r);
        return false;
    }
    // Hysteresis (review): start at |gap| > lag; once counting, keep going down to keep_rad on the same side,
    // so the PI's start-stop (gap swings ~1.5 deg) can't keep wiping the windows of a resisted rod.
    float gap = theta_cmd_rad - theta_meas_rad;
    float keep = (r->dir != 0 && r->p.keep_rad > 0.0f) ? r->p.keep_rad : r->p.lag_rad;
    int dir = gap > keep ? 1 : (gap < -keep ? -1 : 0);
    if (dir == 0 || dir != r->dir) {
        resist_reset(r);                    // close enough, or the command switched sides: start over
        r->dir = dir;
        if (dir == 0) {
            return false;
        }
    }
    r->sum += theta_meas_rad;
    r->n++;
    r->t += r->p.dt_s;
    if (r->t < r->p.window_s) {
        return false;
    }
    float mean = r->sum / (float)r->n;
    bool resisted = r->have_prev && (float)dir * (mean - r->prev_mean) < r->p.min_progress_rad;
    r->prev_mean = mean;
    r->have_prev = true;
    r->t = 0.0f;
    r->sum = 0.0f;
    r->n = 0u;
    if (resisted) {
        resist_reset(r);
    }
    return resisted;
}
