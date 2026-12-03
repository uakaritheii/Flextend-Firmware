// PI on the P8 rod position. Pure C, no hardware. Same algorithm as PidPos.step() in
// seniorproj/sims/sc44b_low_level_pid.py (checked by sc44b_crosscheck_c.py): change both.
// See README.md in this folder.

#ifndef PID_POS_H
#define PID_POS_H

#include <stdbool.h>

typedef struct {
    float x_min_mm, x_max_mm;   // target limits
    float kp;                   // duty / mm
    float ki;                   // duty / (mm s)
    float deadband_mm;
    float u_max;                // 0 < u_max <= 1
    float u_start;              // 0 <= u_start < u_max: non-zero output mapped to [u_start, u_max] (0 = off)
    float u_start_ext;          // extend (u > 0) only, if in (0, u_max): replaces u_start for that direction.
                                // 0 = same as u_start (2026-11-25: the P8 starts at 0.55 out, 0.49 in, test B)
    float rate_max_mm_s;        // the followed target moves at most this fast (speed limit)
    float pot_min_mm, pot_max_mm;  // a position outside this window means a pot fault
    float dt_s;
} pid_pos_params_t;

typedef enum {
    PID_POS_OK = 0,
    PID_POS_FAULT_POT = 1,      // position NaN or outside pot_min..pot_max (wiper open/shorted)
} pid_pos_fault_t;

typedef struct {
    pid_pos_params_t p;
    float x_c;                  // requested target, inside the limits
    float x_r;                  // followed target: ramps toward x_c at <= rate_max
    float integ;
    pid_pos_fault_t fault;
} pid_pos_t;

// Starts with both targets at the current position (x_c inside the limits), so the first step gives u = 0.
// Returns false and latches a fault if the position is bad.
bool pid_pos_init(pid_pos_t *st, const pid_pos_params_t *p, float x_mm);

// One step. x_cmd NaN keeps the last target. Returns u in [-u_max, u_max]; 0 inside the dead-band and
// for good after a fault. Outside the dead-band |u| >= u_start (minimum-duty compensation).
float pid_pos_step(pid_pos_t *st, float x_cmd_mm, float x_mm);

#endif
