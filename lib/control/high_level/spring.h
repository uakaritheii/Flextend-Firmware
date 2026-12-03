// Progressive spring (2026-12-02, advisor idea via Helen; plan OK'd by Helen 2026-12-02). Pure C, no hardware.
// The high level of an active mode: the admittance anchor stays at theta_min, the person's press bends the finger
// against the spring K, and K grows with a level that follows how many tries reach the top (like weight training).
//
//   F_full(level) = f_start x step^level, clamped to [f_min, f_max];   K = (F_full - deadband) / (theta_max - theta_min)
//
// Tries are counted on the ROD TARGET as an angle (the caller passes the speed-ramped PI target x_r through the
// mechanism table), not th_d and not the pot: th_d gets to the top in < 1 s while the rod needs ~8 s (sim sc47).
//   frac = (theta_target - theta_min) / (theta_max - theta_min)
//   armed once frac < rearm_frac; a try starts when armed and frac > start_frac; it ends when frac < rearm_frac.
//   reached = its peak frac >= reach_frac.
//   [design 2026-12-02] A duty rest during a try spoils it: it isn't counted at all (doesn't use up one of the set's
//   tries), since the force was cut, not the person's fault.
// After reps_per_set counted tries: level rule (>= up_reps reached -> +1, < down_reps -> -1; only if F_full actually
// changes and the level stays in [level_min, level_max]). Then SET_REST (force off, spring brings the finger back)
// for set_rest_s and until the rod target is within arrive_tol of theta_min; then SPRING_EV_K_CHANGE (caller restarts
// the admittance with spring_k() at its current th_d: no jump) and ACTIVE again. After the last set: DONE (force
// off, stays at theta_min). The level is updated after the last set too, so it is the next session's start level.

#ifndef SPRING_H
#define SPRING_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SPRING_ACTIVE = 0,      // pressing allowed, tries counted
    SPRING_SET_REST = 1,    // between sets, force off
    SPRING_DONE = 2,        // all sets done, force off
    SPRING_BAD = 3,         // bad params or level: caller must fault
} spring_phase_t;

// Event bits returned by spring_step (several can be set in one tick).
#define SPRING_EV_TRY       0x01u   // a try ended and was counted (see last_try_reached)
#define SPRING_EV_SPOILED   0x02u   // a try ended but a duty rest cut it: not counted
#define SPRING_EV_SET_DONE  0x04u   // a set finished; level rule applied (see last_set_*)
#define SPRING_EV_K_CHANGE  0x08u   // rest over, finger at theta_min: restart the admittance with spring_k() now
#define SPRING_EV_DONE      0x10u   // last set finished: session over

typedef struct {
    float theta_min_rad, theta_max_rad;   // the person's range (profile), min < max
    float f_start_n;                      // F_full at level 0, in [f_min, f_max]
    float step;                           // > 1
    float f_min_n, f_max_n;               // F_full clamp, deadband < f_min < f_max
    float deadband_n;                     // >= 0
    int32_t level_min, level_max;         // level_min <= level_max
    uint32_t reps_per_set;                // >= 1
    uint32_t up_reps, down_reps;          // down_reps <= up_reps <= reps_per_set
    uint32_t sets;                        // >= 1
    float start_frac, rearm_frac, reach_frac;   // 0 < rearm < start < reach <= 1
    float set_rest_s;                     // >= 0
    float arrive_tol_rad;                 // > 0
    float dt_s;                           // > 0
} spring_params_t;

typedef struct {
    spring_params_t p;
    spring_phase_t phase;
    int32_t level;
    float f_full_n;             // F_full for the current level
    bool armed;                 // frac went below rearm_frac since the last try
    bool in_try;
    bool spoiled;               // a duty rest happened during this try
    float peak_frac;            // highest frac in this try
    uint32_t tries;             // counted tries in this set
    uint32_t reached;           // reached tries in this set
    uint32_t sets_done;
    uint32_t rest_ticks;        // ticks in SET_REST
    uint32_t rest_ticks_needed; // ceil(set_rest_s / dt_s)
    bool last_try_reached;
    float last_try_peak_frac;
    uint32_t last_set_reached;  // reached count of the last finished set
    int32_t last_set_dlevel;    // level change after the last finished set: -1, 0, +1
} spring_t;

// F_full for a level (N), clamped to [f_min, f_max]. NaN on bad params.
float spring_f_full(const spring_params_t *p, int32_t level);
// False (phase BAD) on bad params or a level outside [level_min, level_max].
bool spring_init(spring_t *s, const spring_params_t *p, int32_t level);
// Spring constant for the current level (N/rad). NaN if BAD.
float spring_k(const spring_t *s);
// One tick. theta_target = rod target as an angle (rad; non-finite: tick ignored for counting). duty_rest = guard
// resting now. Returns SPRING_EV_* bits.
uint32_t spring_step(spring_t *s, float theta_target_rad, bool duty_rest);
// True only in ACTIVE: else the caller uses F_cmd = 0.
bool spring_force_allowed(const spring_t *s);

#endif
