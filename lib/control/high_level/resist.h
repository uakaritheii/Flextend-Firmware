// Resistance check for the session (2026-11-20). Pure C, no hardware.
// "The rod is not following the command": the commanded finger angle (admittance th_d) is more than
// lag_rad away from the measured angle (then stays above keep_rad: hysteresis), on the same side for two
// windows in a row, and
// the window-mean measured angle moved less than min_progress_rad toward the command between them.
// Fires once, then starts over. Window means (not single samples) so pot noise and the rod's
// start-stop motion don't trip it.
// It catches a finger that slows the rod (resisting) without stopping it, and answers gently (hold, back
// to min). A full block trips C3's stall check first (rod not moving for 500 ms, motor off) (review).
#ifndef RESIST_H
#define RESIST_H

#include <stdbool.h>
#include <stdint.h>

typedef struct {
    float window_s;             // > 0
    float lag_rad;              // command this far from the measured angle = rod should be moving, > 0
    float min_progress_rad;     // less than this toward the command per window = resisted, > 0
    float keep_rad;             // once counting, keep counting down to this gap (hysteresis), (0, lag]; 0 = lag (none)
    float dt_s;                 // > 0
} resist_params_t;

typedef struct {
    resist_params_t p;
    bool ok;                    // params good (false: resist_step never fires)
    int dir;                    // +1 command above measured, -1 below, 0 inside lag_rad
    float t, sum;
    uint32_t n;
    float prev_mean;
    bool have_prev;
} resist_t;

bool resist_init(resist_t *r, const resist_params_t *p);   // false on bad params
void resist_reset(resist_t *r);                            // forget the windows (after an event, mode change)
// One tick. Non-finite inputs reset. True = resisted (once; the windows start over).
bool resist_step(resist_t *r, float theta_cmd_rad, float theta_meas_rad);

#endif
