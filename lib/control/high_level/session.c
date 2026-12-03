#include "session.h"

#include <math.h>
#include <stddef.h>
#include <string.h>

static bool params_ok(const session_params_t *p)
{
    return p != NULL && isfinite(p->theta_min_rad) && isfinite(p->theta_max_rad) &&
           p->theta_min_rad < p->theta_max_rad &&
           isfinite(p->omega_ref_rad_s) && p->omega_ref_rad_s > 0.0f &&
           p->reps >= 1u &&
           isfinite(p->hold_top_s) && p->hold_top_s >= 0.0f &&
           isfinite(p->hold_bottom_s) && p->hold_bottom_s >= 0.0f &&
           isfinite(p->press_s) && p->press_s > 0.0f &&
           isfinite(p->arrive_tol_rad) && p->arrive_tol_rad > 0.0f &&
           isfinite(p->dt_s) && p->dt_s > 0.0f &&
           isfinite(p->heat_rest) && p->heat_rest > 0.0f &&
           isfinite(p->rep_heat_init) && p->rep_heat_init > 0.0f &&
           isfinite(p->rep_heat_margin) && p->rep_heat_margin >= 1.0f &&
           isfinite(p->aan_f) && p->aan_f >= 0.0f && p->aan_f < 1.0f &&
           isfinite(p->aan_g) && p->aan_g > 0.0f &&
           isfinite(p->aan_f_target_n) && p->aan_f_target_n > 0.0f &&
           isfinite(p->aan_a_min) && p->aan_a_min > 0.0f && p->aan_a_min <= 1.0f &&
           isfinite(p->aan_a_init) && p->aan_a_init >= p->aan_a_min && p->aan_a_init <= 1.0f &&
           isfinite(p->hold_press_max_s) && p->hold_press_max_s >= 0.0f &&
           isfinite(p->turn_count_frac) && p->turn_count_frac >= 0.0f && p->turn_count_frac <= 1.0f &&
           isfinite(p->resist_hold_s) && p->resist_hold_s >= 0.0f &&
           p->resist_max >= 1u;
}

float session_robot_top(const session_t *s)
{
    if (s == NULL) {
        return 0.0f;
    }
    // Floor at theta_min + 3 x arrive_tol (capped at theta_max): a rod settled anywhere inside the
    // min tolerance can't count the top before it moves (review 2026-11-20).
    float top = s->p.theta_min_rad + s->a * (s->p.theta_max_rad - s->p.theta_min_rad);
    float floor_top = fminf(s->p.theta_min_rad + 3.0f * s->p.arrive_tol_rad, s->p.theta_max_rad);
    return fmaxf(top, floor_top);
}

void session_feed_force(session_t *s, float f_shaped_n)
{
    if (s != NULL) {
        s->f_now = (isfinite(f_shaped_n) && f_shaped_n > 0.0f) ? f_shaped_n : 0.0f;
    }
}

// End of a rep's max hold: update the robot share from the effort (forgetting-factor rule).
static void aan_update(session_t *s)
{
    const session_params_t *p = &s->p;
    float mean = s->f_n > 0u ? s->f_sum / (float)s->f_n : 0.0f;
    float e = (p->aan_f_target_n - mean) / p->aan_f_target_n;
    e = fminf(fmaxf(e, -1.0f), 1.0f);
    s->last_effort_n = mean;
    s->last_peak_rad = s->peak_meas;
    s->last_a = s->a;
    if (p->aan_on) {
        s->a = fminf(fmaxf(p->aan_f * s->a + p->aan_g * e, p->aan_a_min), 1.0f);
    }
    s->aan_updates++;                       // counts finished reps either way (effort is still reported)
}

bool session_init(session_t *s, const session_params_t *p, float theta_start_rad)
{
    if (s == NULL) {
        return false;
    }
    memset(s, 0, sizeof(*s));
    s->phase = SESSION_BAD;
    if (!params_ok(p) || !isfinite(theta_start_rad)) {
        s->theta_ref = isfinite(theta_start_rad) ? theta_start_rad : 0.0f;
        return false;
    }
    s->p = *p;
    s->theta_ref = fminf(fmaxf(theta_start_rad, p->theta_min_rad), p->theta_max_rad);
    s->rep_heat = p->rep_heat_init;
    s->a = p->aan_a_init;
    s->last_a = s->a;
    s->phase = SESSION_EXTEND;
    return true;
}

static void aan_update(session_t *s);

static void enter(session_t *s, session_phase_t ph)
{
    if (ph == SESSION_FLEX) {
        if (s->phase != SESSION_EXTEND) {   // rep starts at theta_min; a turn-around keeps measuring
            s->heat_flex_start = s->heat;
            s->heat_peak = s->heat;
            s->flex_clean = true;
            s->no_count = false;            // new rep from theta_min
        }
        s->f_sum = 0.0f;                    // new rep: effort and peak from here
        s->f_n = 0u;
        s->peak_meas = s->p.theta_min_rad;
        s->t_extra = 0.0f;
    } else if (ph == SESSION_DUTY_WAIT) {
        if (s->phase == SESSION_HOLD_TOP && !s->no_count) {
            aan_update(s);                  // rep already counted: use its effort too (review)
        }
        // Rest mid-rep: the rise so far is a lower bound of the rep cost, better than nothing (review).
        if (s->flex_clean && s->heat_peak > s->heat_flex_start) {
            s->rep_heat = (float)(s->heat_peak - s->heat_flex_start);
        }
        s->flex_clean = false;
    }
    s->phase = ph;
    s->t_phase = 0.0f;
    s->t_press = 0.0f;
    s->released = false;
}

// New-press timer: counts only after pressed was false once in this phase; true once the press
// has lasted press_s (continuous).
static bool press_done(session_t *s, bool pressed)
{
    if (!pressed) {
        s->released = true;
    }
    s->t_press = (pressed && s->released) ? s->t_press + s->p.dt_s : 0.0f;
    return s->t_press >= s->p.press_s;
}

// Non-finite theta_meas compares false: never arrived.
static bool at_min(const session_t *s, float meas)
{
    return s->theta_ref <= s->p.theta_min_rad && meas <= s->p.theta_min_rad + s->p.arrive_tol_rad;
}

// Robot top reached (assist-as-needed: top <= theta_max).
static bool at_top(const session_t *s, float meas)
{
    float top = session_robot_top(s);
    return s->theta_ref >= top && meas >= top - s->p.arrive_tol_rad;
}

static void track_rep(session_t *s, float meas)
{
    s->f_sum += s->f_now;
    s->f_n++;
    if (isfinite(meas) && meas > s->peak_meas) {
        s->peak_meas = meas;
    }
}

// Back at theta_min after a rep: net bucket rise since FLEX started = new estimate (kept if <= 0).
static void rep_cost_update(session_t *s)
{
    // Peak rise (not net): the bucket's highest point in the rep is what must stay under the rest level.
    if (s->flex_clean && s->heat_peak > s->heat_flex_start) {
        s->rep_heat = (float)(s->heat_peak - s->heat_flex_start);
    }
    s->flex_clean = false;
}

// Next rep fits before the guard's rest level. An empty bucket always passes, so an estimate
// bigger than the whole budget can't hold the session forever (then the guard rests mid-rep).
static bool rep_fits(const session_t *s)
{
    return s->heat == 0u || (float)s->heat + s->rep_heat * s->p.rep_heat_margin <= s->p.heat_rest;
}

// After a rest / bottom hold at theta_min: FLEX if the next rep fits, else DUTY_HOLD.
static void start_rep_or_hold(session_t *s)
{
    if (rep_fits(s)) {
        enter(s, SESSION_FLEX);
    } else if (s->phase != SESSION_DUTY_HOLD) {
        enter(s, SESSION_DUTY_HOLD);
    }
}

// Back at theta_min after a duty wait: triggered mode waits for a press first.
static void next_from_min(session_t *s)
{
    if (s->p.triggered) {
        enter(s, SESSION_HOLD_BOTTOM);
    } else {
        start_rep_or_hold(s);
    }
}

void session_resist(session_t *s, float theta_meas_rad)
{
    if (s == NULL || s->phase == SESSION_BAD || s->phase == SESSION_RESIST || s->phase == SESSION_RESIST_STOP) {
        return;
    }
    const session_params_t *p = &s->p;
    if (s->phase == SESSION_HOLD_TOP && !s->no_count) {
        aan_update(s);                      // rep already counted: use its effort (like a duty rest)
    }
    s->resist_total++;
    s->resist_row++;
    // Hold where the finger is (not where th_ref was): stop pushing against it.
    float th = isfinite(theta_meas_rad) ? theta_meas_rad : s->theta_ref;
    s->theta_ref = fminf(fmaxf(th, p->theta_min_rad), p->theta_max_rad);
    s->flex_clean = false;                  // rep cost can't be measured from this rep
    s->resist_from_duty = s->phase == SESSION_DUTY_WAIT || s->phase == SESSION_DUTY_HOLD;
    enter(s, s->resist_row >= p->resist_max ? SESSION_RESIST_STOP : SESSION_RESIST);
}

float session_step(session_t *s, bool pressed, bool duty_rest, float theta_meas_rad, uint32_t heat)
{
    if (s == NULL) {
        return 0.0f;
    }
    if (s->phase == SESSION_BAD) {
        return s->theta_ref;
    }
    s->heat = heat;
    if (heat > s->heat_peak) {
        s->heat_peak = heat;
    }
    const session_params_t *p = &s->p;
    float step = p->omega_ref_rad_s * p->dt_s;

    // RESIST holds still (no heat); after it EXTEND picks the rest up. RESIST_STOP: caller faults.
    if (duty_rest && s->phase != SESSION_DONE && s->phase != SESSION_DUTY_WAIT &&
        s->phase != SESSION_RESIST && s->phase != SESSION_RESIST_STOP) {
        enter(s, SESSION_DUTY_WAIT);
    }

    switch (s->phase) {
    case SESSION_EXTEND:
        // Last return (all reps done): a press no longer turns it around, the session ends.
        if (press_done(s, pressed) && s->reps_done < p->reps) {
            // Counts only after a real drop from the robot top (else a press right at the top
            // gives a free rep). Decided before enter(), which doesn't touch no_count from EXTEND.
            float top = session_robot_top(s);
            s->no_count = (top - s->theta_ref) < p->turn_count_frac * (top - p->theta_min_rad);
            enter(s, SESSION_FLEX);
            break;
        }
        s->theta_ref = fmaxf(s->theta_ref - step, p->theta_min_rad);
        if (at_min(s, theta_meas_rad)) {
            rep_cost_update(s);
            enter(s, s->reps_done >= p->reps ? SESSION_DONE : SESSION_HOLD_BOTTOM);
        }
        break;
    case SESSION_HOLD_BOTTOM:
        s->t_phase += p->dt_s;
        // Triggered: only a new press starts the rep. Else the timer or an early press.
        if (press_done(s, pressed) || (!p->triggered && s->t_phase >= p->hold_bottom_s)) {
            start_rep_or_hold(s);
        }
        break;
    case SESSION_DUTY_HOLD:
        // A press does nothing here (force off, the gate decides).
        s->theta_ref = fmaxf(s->theta_ref - step, p->theta_min_rad);
        if (rep_fits(s)) {
            if (p->triggered) {
                enter(s, SESSION_HOLD_BOTTOM);
            } else {
                enter(s, SESSION_FLEX);
            }
        }
        break;
    case SESSION_FLEX:
        track_rep(s, theta_meas_rad);
        // Never moves th_ref down: a turn-around above a lowered robot top just counts there.
        if (s->theta_ref < session_robot_top(s)) {
            s->theta_ref = fminf(s->theta_ref + step, session_robot_top(s));
        }
        if (at_top(s, theta_meas_rad)) {
            if (!s->no_count) {
                s->reps_done++;
                s->resist_row = 0u;         // a counted rep ends a resistance row
            }
            s->phase = SESSION_HOLD_TOP;    // not enter(): keep this rep's effort and peak
            s->t_phase = 0.0f;
            s->t_press = 0.0f;
            s->released = false;
        }
        break;
    case SESSION_HOLD_TOP:
        track_rep(s, theta_meas_rad);
        // Still pressing below theta_max: wait for the finger (up to hold_press_max_s extra).
        if (s->f_now > 0.0f && !(theta_meas_rad >= p->theta_max_rad - p->arrive_tol_rad) &&
            s->t_extra < p->hold_press_max_s) {
            s->t_extra += p->dt_s;
        } else {
            s->t_phase += p->dt_s;
        }
        if (s->t_phase >= p->hold_top_s) {
            if (!s->no_count) {
                aan_update(s);
            }
            enter(s, SESSION_EXTEND);
        }
        break;
    case SESSION_DUTY_WAIT:
        s->theta_ref = fmaxf(s->theta_ref - step, p->theta_min_rad);
        if (!duty_rest && at_min(s, theta_meas_rad)) {
            if (s->reps_done >= p->reps) {
                enter(s, SESSION_DONE);
            } else {
                next_from_min(s);
            }
        }
        break;
    case SESSION_DONE:
        s->theta_ref = fmaxf(s->theta_ref - step, p->theta_min_rad);
        break;
    case SESSION_RESIST:
        s->t_phase += p->dt_s;              // th_ref stays where session_resist() put it
        if (s->t_phase >= p->resist_hold_s) {
            // Back to theta_min. From a duty wait/hold: DUTY_WAIT (force off, gate at min), never EXTEND,
            // where a press could start a rep past the gate (review 2026-11-20).
            enter(s, s->resist_from_duty ? SESSION_DUTY_WAIT : SESSION_EXTEND);
        }
        break;
    case SESSION_RESIST_STOP:               // th_ref stays; the caller faults
        break;
    default:
        break;
    }
    return s->theta_ref;
}

bool session_force_allowed(const session_t *s)
{
    return s != NULL && (s->phase == SESSION_EXTEND || s->phase == SESSION_HOLD_BOTTOM ||
                         s->phase == SESSION_FLEX || s->phase == SESSION_HOLD_TOP);
}
