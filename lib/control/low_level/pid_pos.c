#include "pid_pos.h"

#include <math.h>
#include <string.h>

static float clampf(float v, float lo, float hi)
{
    return v > hi ? hi : (v < lo ? lo : v);
}

static bool pos_ok(const pid_pos_params_t *p, float x)
{
    return x >= p->pot_min_mm && x <= p->pot_max_mm;   // false for NaN too
}

bool pid_pos_init(pid_pos_t *st, const pid_pos_params_t *p, float x_mm)
{
    memset(st, 0, sizeof(*st));
    st->p = *p;
    if (!pos_ok(p, x_mm)) {
        st->fault = PID_POS_FAULT_POT;
        return false;
    }
    st->x_c = clampf(x_mm, p->x_min_mm, p->x_max_mm);
    st->x_r = x_mm;                             // ramp starts where the rod is, even outside the limits
    return true;
}

float pid_pos_step(pid_pos_t *st, float x_cmd_mm, float x_mm)
{
    const pid_pos_params_t *p = &st->p;

    if (!isnan(x_cmd_mm)) {
        st->x_c = clampf(x_cmd_mm, p->x_min_mm, p->x_max_mm);
    }
    if (st->fault != PID_POS_OK) {
        return 0.0f;
    }
    if (!pos_ok(p, x_mm)) {
        st->fault = PID_POS_FAULT_POT;
        return 0.0f;
    }

    float step = p->rate_max_mm_s * p->dt_s;   // speed limit on the target
    st->x_r += clampf(st->x_c - st->x_r, -step, step);

    float e = st->x_r - x_mm;
    // Exactly 0 near the target, or C3's stall and duty-cycle checks trip while holding.
    if (fabsf(e) < p->deadband_mm) {
        return 0.0f;
    }

    float u_raw = p->kp * e + p->ki * st->integ;
    float u = clampf(u_raw, -p->u_max, p->u_max);
    if (u == u_raw) {                           // anti-windup: only when not clamped
        st->integ += e * p->dt_s;
    }
    // Minimum-duty compensation (2026-11-20): the P8 only starts moving near u_start, so map a
    // non-zero PI output onto [u_start, u_max] instead of waiting for the integrator to wind up.
    // |u| = u_max stays u_max; u = 0 stays 0. A bad u_start (outside [0, u_max)) turns it off.
    // Extend can have its own start duty (u_start_ext); a bad one (outside (0, u_max)) falls back to u_start.
    float us = p->u_start;
    if (u > 0.0f && p->u_start_ext > 0.0f && p->u_start_ext < p->u_max) {
        us = p->u_start_ext;
    }
    if (u != 0.0f && us > 0.0f && us < p->u_max) {
        float mag = us + fabsf(u) / p->u_max * (p->u_max - us);
        u = u > 0.0f ? mag : -mag;
    }
    return u;
}
