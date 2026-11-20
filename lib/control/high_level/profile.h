// Patient profile: one person's flexion range [theta_min, theta_max] (rad), set by jogging the rod
// and pressing set-min / set-max. Pure C, no hardware. RAM only: lost at reset (Helen 2026-11-20:
// set again each session). The profile can only NARROW the hard range (rod clamp and 0-73 deg),
// never widen it. A session (step 2) must refuse to start until profile_ready().
#ifndef PROFILE_H
#define PROFILE_H

#include <stdbool.h>

typedef struct {
    float hard_min, hard_max;   // hard range (rad): the admittance clamp from ctrl_loop.c
    float min_span;             // smallest allowed theta_max - theta_min (rad)
    float theta_min, theta_max; // valid only when has_min / has_max
    bool has_min, has_max;
    bool params_ok;             // false -> every set is refused, never ready
} profile_t;

// Empty profile. Returns false (and refuses all sets) if a value is not finite, span <= 0,
// or hard_max - hard_min < span.
bool profile_init(profile_t *p, float hard_min, float hard_max, float min_span);
// Accept only a finite value inside the hard range that leaves room for the span:
// with the other end set, theta_max - theta_min >= min_span; without it, the other end
// must still fit inside the hard range. False -> profile unchanged.
bool profile_set_min(profile_t *p, float theta_rad);
bool profile_set_max(profile_t *p, float theta_rad);
bool profile_ready(const profile_t *p);   // both ends set
void profile_clear(profile_t *p);         // back to empty, same hard range and span

#endif
