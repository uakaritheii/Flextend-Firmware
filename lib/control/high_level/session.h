// Therapy session: automated reps that move the admittance rest angle th_ref (Helen, 2026-11-20).
// Pure C, no hardware. One session_step() per control tick gives th_ref; the admittance runs around it,
// so a press adds flexion on top (clamped to the profile, never past theta_max).
//
//   start -> EXTEND to theta_min -> HOLD_BOTTOM -> FLEX to theta_max (rep += 1) -> HOLD_TOP -> EXTEND -> ...
//   after the last rep: EXTEND to theta_min -> DONE (stays at theta_min).
//   An end counts as reached only when th_ref is there AND the measured angle is within arrive_tol
//   (the rod is slower than th_ref on the flatter table segments: review 2026-11-20).
//   A NEW press (pressed = true for press_s, after pressed was false at least once in this phase)
//   during EXTEND or HOLD_BOTTOM -> FLEX from where th_ref is (not on the last return: the session
//   ends). "New" so a hand resting on the disc can't run the reps up (review 2026-11-20).
//   A rep counts each time FLEX reaches theta_max, so a rep turned around by a press counts (Helen).
//   duty_rest -> DUTY_WAIT: th_ref back to theta_min; after the rest ends and the finger is at
//   theta_min -> FLEX (or DONE if all reps are done).
//   Duty gate (Helen 2026-11-20: rests with the finger straight, between reps): leaving HOLD_BOTTOM
//   or DUTY_WAIT goes to FLEX only if heat + rep_heat x margin <= heat_rest (or the bucket is empty,
//   so a rep bigger than the budget can't lock the session). Else DUTY_HOLD: th_ref stays at
//   theta_min, force off, until the gate passes. rep_heat = PEAK bucket rise of the last rep
//   (FLEX start at theta_min -> back at theta_min; a turn-around doesn't restart it; a rest mid-rep
//   gives the rise so far), starts at rep_heat_init. Robot top floored at theta_min + 3 arrive_tol.
//   Assist-as-needed (control_params.h section 8): FLEX drives th_ref only to the robot top
//   theta_min + a (theta_max - theta_min); the rep counts there. Presses (admittance) take the finger
//   further, up to theta_max. HOLD_TOP's timer pauses while the person presses below theta_max (up to
//   hold_press_max_s extra). At the end of HOLD_TOP: e = (f_target - mean F)/f_target in [-1, 1],
//   a = clamp(aan_f a + aan_g e, a_min, 1). F = shaped force fed by session_feed_force().
//   Turn-around count (board log 222507: a press 0.1 s into the return counted a 2nd rep 0.35 s later):
//   a press that turns a return around starts a counted rep only if th_ref had come down at least
//   turn_count_frac of (robot top - theta_min); else the finger goes back up without a count or an
//   assist update (no_count).
//   Triggered mode (triggered = true): HOLD_BOTTOM waits for a new press (no timer), also after a duty
//   wait/hold. The person starts every rep.
//   Resistance (session_resist(), from high_level/resist): RESIST = th_ref held at the measured angle,
//   force off, for resist_hold_s, then EXTEND to theta_min (DUTY_WAIT if it came from DUTY_WAIT/DUTY_HOLD,
//   so the duty gate can't be skipped); the rep in progress does not count.
//   resist_max events in a row (no counted rep between) -> RESIST_STOP: the caller faults (motor off).
// th_ref moves at omega_ref (rad/s) and never leaves [theta_min, theta_max].
#ifndef SESSION_H
#define SESSION_H

#include <stdbool.h>
#include <stdint.h>

typedef enum {
    SESSION_EXTEND = 0,
    SESSION_HOLD_BOTTOM = 1,
    SESSION_FLEX = 2,
    SESSION_HOLD_TOP = 3,
    SESSION_DUTY_WAIT = 4,
    SESSION_DONE = 5,
    SESSION_BAD = 6,            // bad params or start angle: th_ref stays put, caller must fault
    SESSION_DUTY_HOLD = 7,      // at theta_min, waiting until the next rep fits in the duty budget
    SESSION_RESIST = 8,         // rod resisted: holding where the finger is, then back to theta_min
    SESSION_RESIST_STOP = 9,    // resisted resist_max times in a row: caller must fault (motor off)
} session_phase_t;

typedef struct {
    float theta_min_rad, theta_max_rad;   // the person's range (profile), min < max
    float omega_ref_rad_s;                // th_ref speed, > 0
    uint32_t reps;                        // >= 1
    float hold_top_s, hold_bottom_s;      // >= 0
    float press_s;                        // press must last this long to turn a return around, > 0
    float arrive_tol_rad;                 // measured angle this close to an end = arrived, > 0
    float dt_s;                           // > 0
    float heat_rest;                      // duty bucket level where the guard rests (bucket units), > 0
    float rep_heat_init;                  // first estimate of one rep's net bucket rise, > 0
    float rep_heat_margin;                // estimate x margin must fit, >= 1
    float aan_f;                          // forgetting factor, [0, 1)
    float aan_g;                          // effort gain, > 0
    float aan_f_target_n;                 // press that counts as full effort (N), > 0
    float aan_a_min;                      // smallest robot share, (0, 1]
    float aan_a_init;                     // first rep's robot share, [a_min, 1]
    bool aan_on;                          // false: a stays at aan_a_init (effort still measured and reported)
    float hold_press_max_s;               // extra max hold while pressing below theta_max, >= 0
    bool triggered;                       // true: every rep waits at theta_min for a press
    float turn_count_frac;                // [0, 1]: drop needed for a turned-around rep to count
    float resist_hold_s;                  // hold after a resistance event, >= 0
    uint32_t resist_max;                  // resistance events in a row that stop the session, >= 1
} session_params_t;

typedef struct {
    session_params_t p;
    session_phase_t phase;
    float theta_ref;
    float t_phase;              // time in HOLD_* (s)
    float t_press;              // time the press has lasted (s)
    bool released;              // pressed was false at least once in this phase
    uint32_t reps_done;
    uint32_t heat;              // duty bucket this tick (from session_step)
    uint32_t heat_flex_start;   // heat when the rep started at theta_min
    uint32_t heat_peak;         // highest heat since then
    bool flex_clean;            // FLEX entered and no duty rest since: the rep cost can be measured
    float rep_heat;             // estimate of one rep's net bucket rise
    float f_now;                // shaped force this tick (session_feed_force), N
    float a;                    // robot share of the range for this rep, [a_min, 1]
    float f_sum;                // sum of F over the rep's FLEX + HOLD_TOP ticks
    uint32_t f_n;               // tick count for the mean
    float t_extra;              // extra HOLD_TOP time used while pressing (s)
    float peak_meas;            // highest measured angle this rep (rad)
    float last_effort_n;        // last finished rep: mean F (N)
    float last_peak_rad;        // last finished rep: highest measured angle (rad)
    float last_a;               // robot share the last finished rep used
    uint32_t aan_updates;       // count of finished reps that updated a (for event printing)
    bool no_count;              // this climb back up was a short turn-around (turn_count_frac rule): no rep, no update
    uint32_t resist_row;        // resistance events since the last counted rep
    uint32_t resist_total;      // resistance events this session
    bool resist_from_duty;      // RESIST entered from DUTY_WAIT / DUTY_HOLD: leave into DUTY_WAIT (keeps the gate, review)
} session_t;

// th_ref = theta_start clamped into the range, phase EXTEND. False (phase BAD) on bad params
// or a non-finite start angle.
bool session_init(session_t *s, const session_params_t *p, float theta_start_rad);
// One tick. pressed = shaped force above the dead-band; theta_meas = measured finger angle (rad,
// non-finite = not arrived anywhere); heat = duty bucket now (same units as heat_rest). Returns th_ref.
float session_step(session_t *s, bool pressed, bool duty_rest, float theta_meas_rad, uint32_t heat);
// Shaped force this tick (N, >= 0; non-finite counts as 0). Call before session_step().
void session_feed_force(session_t *s, float f_shaped_n);
// Robot top angle for the current rep (rad).
float session_robot_top(const session_t *s);
// Resistance event (rod not following, see resist.h) at measured angle theta_meas (rad). Call before
// session_step(). Ignored in BAD, RESIST and RESIST_STOP.
void session_resist(session_t *s, float theta_meas_rad);
// False in DUTY_WAIT, DUTY_HOLD, DONE, BAD, RESIST, RESIST_STOP: then the caller uses F_cmd = 0.
bool session_force_allowed(const session_t *s);

#endif
