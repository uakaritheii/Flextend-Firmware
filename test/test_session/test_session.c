// PC tests for lib/control/high_level/session (automated reps around the admittance).
// Speed, press time and loop rate from control_params.h; range, reps, holds are test inputs.
// Last test: session + admittance together (no hardware), checks th_d never passes theta_max.

#include <math.h>
#include <stdio.h>
#include <unity.h>
#include "control_params.h"
#include "high_level/session.h"
#include "mid_level/adm.h"
#include "duty_guard.h"

#define RAD(d) ((d) * CTRL_PI / 180.0f)
#define DT (1.0f / LOOP_RATE_HZ)
#define TMIN RAD(10.0f)
#define TMAX RAD(50.0f)
#define TOL 1e-4f
#define HEAT_REST (DUTY_REST_FRAC * (float)DUTY_HEAT_MAX)   // same level as ctrl_loop.c
#define REP_HEAT0 6400.0f   // [test input] net rise per rep from board log 214845 (16 % of the bucket)

static session_params_t prm;
static session_t s;

void setUp(void)
{
    prm = (session_params_t){
        .theta_min_rad = TMIN, .theta_max_rad = TMAX,
        .omega_ref_rad_s = SESSION_OMEGA_REF_RAD_S,
        .reps = 3u, .hold_top_s = 0.5f, .hold_bottom_s = 0.2f,
        .press_s = SESSION_PRESS_MS / 1000.0f, .arrive_tol_rad = SESSION_ARRIVE_TOL_RAD, .dt_s = DT,
        .heat_rest = HEAT_REST, .rep_heat_init = REP_HEAT0, .rep_heat_margin = SESSION_REP_HEAT_MARGIN,
        .aan_f = AAN_F, .aan_g = AAN_G, .aan_f_target_n = AAN_F_TARGET_N,
        .aan_a_min = AAN_A_MIN, .aan_a_init = AAN_A_INIT, .hold_press_max_s = AAN_HOLD_PRESS_MAX_S,
        .aan_on = true,         // these tests check the adaptation; test_aan_off_keeps_full_range checks the switch
        .triggered = false, .turn_count_frac = SESSION_TURN_COUNT_FRAC,
        .resist_hold_s = RESIST_HOLD_S, .resist_max = RESIST_MAX_IN_A_ROW,
    };
}

// Ideal rod: measured angle = th_ref of the last tick.
static float st(bool pressed, bool rest)
{
    return session_step(&s, pressed, rest, s.theta_ref, 0u);   // heat 0: duty gate always passes
}
void tearDown(void) {}

// Step until the phase is ph (or max_s), return the time taken (s); -1 if it never got there.
static float run_until(session_phase_t ph, bool pressed, bool rest, float max_s)
{
    float t = 0.0f;
    while (s.phase != ph) {
        if (t > max_s) {
            return -1.0f;
        }
        float th = st(pressed, rest);
        TEST_ASSERT_TRUE(th >= TMIN - TOL && th <= TMAX + TOL);
        t += DT;
    }
    return t;
}

static void test_no_force_full_session(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, RAD(30.0f)));
    TEST_ASSERT_EQUAL_INT(SESSION_EXTEND, s.phase);
    TEST_ASSERT_TRUE(run_until(SESSION_HOLD_BOTTOM, false, false, 10.0f) > 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMIN, s.theta_ref);
    // one flex: 40 deg at 8.47 deg/s = 4.72 s
    TEST_ASSERT_TRUE(run_until(SESSION_FLEX, false, false, 1.0f) >= 0.0f);
    float t = run_until(SESSION_HOLD_TOP, false, false, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(0.01f, RAD(40.0f) / SESSION_OMEGA_REF_RAD_S, t);
    TEST_ASSERT_EQUAL_UINT32(1u, s.reps_done);
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMAX, s.theta_ref);
    TEST_ASSERT_TRUE(run_until(SESSION_DONE, false, false, 60.0f) > 0.0f);
    TEST_ASSERT_EQUAL_UINT32(3u, s.reps_done);
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMIN, s.theta_ref);
    TEST_ASSERT_FALSE(session_force_allowed(&s));
    for (int i = 0; i < 5000; i++) {        // stays done and straight, presses ignored
        st(true, false);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_DONE, s.phase);
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMIN, s.theta_ref);
}

static void test_press_turns_return_around_and_counts(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    run_until(SESSION_HOLD_TOP, false, false, 20.0f);
    run_until(SESSION_EXTEND, false, false, 2.0f);
    // 3 s of the return: 25.4 deg of the 40 deg range [derived], past SESSION_TURN_COUNT_FRAC (half)
    for (int i = 0; i < 3000; i++) {
        st(false, false);
    }
    float th_turn = s.theta_ref;
    TEST_ASSERT_TRUE(TMAX - th_turn >= SESSION_TURN_COUNT_FRAC * (TMAX - TMIN));
    TEST_ASSERT_TRUE(th_turn < TMAX && th_turn > TMIN);
    // a press shorter than press_s does nothing
    int short_ticks = (int)(0.5f * SESSION_PRESS_MS / 1000.0f / DT);
    for (int i = 0; i < short_ticks; i++) {
        st(true, false);
    }
    st(false, false);
    TEST_ASSERT_EQUAL_INT(SESSION_EXTEND, s.phase);
    // a full-length press turns it around
    float t = run_until(SESSION_FLEX, true, false, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(2.0f * DT, SESSION_PRESS_MS / 1000.0f, t);
    TEST_ASSERT_TRUE(s.theta_ref < th_turn);
    run_until(SESSION_HOLD_TOP, false, false, 20.0f);
    TEST_ASSERT_EQUAL_UINT32(2u, s.reps_done);   // reversed rep counts (Helen)
}

static void test_press_starts_early_from_bottom(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    st(false, false);
    TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, s.phase);
    prm.hold_bottom_s = 100.0f;
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    st(false, false);
    st(false, false);                       // hand off once in this phase: next press is new
    float t = run_until(SESSION_FLEX, true, false, 1.0f);
    TEST_ASSERT_TRUE(t > 0.0f && t < 1.0f);
}

static void test_last_return_not_turned_around(void)
{
    prm.reps = 1u;
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    run_until(SESSION_EXTEND, false, false, 1.0f);
    run_until(SESSION_HOLD_TOP, false, false, 20.0f);
    run_until(SESSION_EXTEND, false, false, 2.0f);
    TEST_ASSERT_TRUE(run_until(SESSION_DONE, true, false, 20.0f) > 0.0f);   // press held all the way
    TEST_ASSERT_EQUAL_UINT32(1u, s.reps_done);
}

static void test_duty_rest_goes_to_min_then_resumes(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    run_until(SESSION_FLEX, false, false, 2.0f);
    for (int i = 0; i < 2000; i++) {
        st(false, false);
    }
    st(true, true);
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_WAIT, s.phase);
    TEST_ASSERT_FALSE(session_force_allowed(&s));
    for (int i = 0; i < 20000; i++) {       // 20 s resting, presses ignored
        float th = st(true, true);
        TEST_ASSERT_TRUE(th >= TMIN - TOL);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_WAIT, s.phase);
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMIN, s.theta_ref);
    st(false, false);         // rest over, at min -> flex again
    TEST_ASSERT_EQUAL_INT(SESSION_FLEX, s.phase);
    TEST_ASSERT_EQUAL_UINT32(0u, s.reps_done);
}

static void test_bad_params(void)
{
    session_params_t bad = prm;
    bad.theta_min_rad = TMAX;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    TEST_ASSERT_EQUAL_INT(SESSION_BAD, s.phase);
    TEST_ASSERT_FALSE(session_force_allowed(&s));
    bad = prm; bad.omega_ref_rad_s = 0.0f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.reps = 0u;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.press_s = NAN;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.arrive_tol_rad = 0.0f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.hold_top_s = -1.0f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.heat_rest = 0.0f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.rep_heat_init = NAN;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.rep_heat_init = 0.0f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.rep_heat_margin = 0.9f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    TEST_ASSERT_FALSE(session_init(&s, &prm, NAN));
    TEST_ASSERT_FALSE(session_init(NULL, &prm, TMIN));
    TEST_ASSERT_FALSE(session_init(&s, NULL, TMIN));
}

static void test_start_outside_range_clamped(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, RAD(70.0f)));
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMAX, s.theta_ref);
    TEST_ASSERT_TRUE(session_init(&s, &prm, RAD(0.0f)));
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMIN, s.theta_ref);
}

// Review 2026-11-20: the rod is slower than th_ref on flat segments. No rep / hold until it arrives.
static void test_waits_for_the_rod(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    st(false, false);
    run_until(SESSION_FLEX, false, false, 1.0f);
    for (int i = 0; i < 20000; i++) {       // rod stuck 5 deg short of max for 20 s
        session_step(&s, false, false, TMAX - RAD(5.0f), 0u);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_FLEX, s.phase);
    TEST_ASSERT_EQUAL_UINT32(0u, s.reps_done);
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMAX, s.theta_ref);
    session_step(&s, false, false, TMAX - 0.5f * SESSION_ARRIVE_TOL_RAD, 0u);
    TEST_ASSERT_EQUAL_INT(SESSION_HOLD_TOP, s.phase);
    TEST_ASSERT_EQUAL_UINT32(1u, s.reps_done);
    run_until(SESSION_EXTEND, false, false, 2.0f);
    for (int i = 0; i < 20000; i++) {       // and on the way down
        session_step(&s, false, false, TMIN + RAD(5.0f), 0u);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_EXTEND, s.phase);
    session_step(&s, false, false, NAN, 0u);    // non-finite = not arrived
    TEST_ASSERT_EQUAL_INT(SESSION_EXTEND, s.phase);
}

// Review 2026-11-20: a hand resting on the disc (always pressed) must not turn returns around.
static void test_resting_hand_does_not_run_reps_up(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    float t = run_until(SESSION_DONE, true, false, 120.0f);
    // 3 full cycles at least: 3 x (2 x 40 deg / 8.47 deg/s) = 28.3 s
    TEST_ASSERT_GREATER_THAN_FLOAT(3.0f * 2.0f * RAD(40.0f) / SESSION_OMEGA_REF_RAD_S, t);
    TEST_ASSERT_EQUAL_UINT32(3u, s.reps_done);
}

// Session + admittance (clamp = profile), hard press the whole time: th_d never passes theta_max,
// and with no press th_d follows th_ref within the 1 Hz lag.
static void test_with_admittance_never_past_max(void)
{
    adm_params_t ap = {
        .k_n_rad = ADM_K_F_N_RAD, .wn_rad_s = ADM_WN_RAD_S, .zeta = ADM_ZETA,
        .theta_min_rad = TMIN, .theta_max_rad = TMAX, .dt_s = DT,
    };
    adm_t a;
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    TEST_ASSERT_TRUE(adm_init(&a, &ap, TMIN));
    // Ramp lag of a critically damped 1 Hz follower = 2 zeta / wn x omega_ref = 0.318 s x 8.47 deg/s
    // = 2.7 deg [derived]; check < 4 deg once 1.5 s have passed since the press ended.
    float worst_lag = 0.0f;
    int since_release = 0;
    for (int i = 0; i < 60000 && s.phase != SESSION_DONE; i++) {
        bool press = (i / 3000) % 2 == 1;   // 3 s on / 3 s off
        since_release = press ? 0 : since_release + 1;
        float f = press ? 2.0f * F_FULL_N : 0.0f;
        float th_ref = session_step(&s, f > F_DEADBAND_N, false, a.theta_d, 0u);   // rod = th_d (ideal)
        TEST_ASSERT_TRUE(adm_set_ref(&a, th_ref));
        float f_cmd = fmaxf(0.0f, f - F_DEADBAND_N);   // same shaping as force_in_shape (gate off)
        float th = adm_step(&a, session_force_allowed(&s) ? f_cmd : 0.0f);
        TEST_ASSERT_TRUE(th <= TMAX + TOL && th >= TMIN - TOL);
        if (since_release >= 1500) {
            float lag = fabsf(th - th_ref);
            worst_lag = lag > worst_lag ? lag : worst_lag;
        }
    }
    TEST_ASSERT_EQUAL_INT(SESSION_DONE, s.phase);
    TEST_ASSERT_EQUAL_INT(ADM_OK, a.fault);
    TEST_ASSERT_LESS_THAN_FLOAT(4.0f, worst_lag * 180.0f / CTRL_PI);   // deg
    TEST_ASSERT_GREATER_THAN_FLOAT(0.0f, worst_lag);
    TEST_ASSERT_TRUE(adm_set_ref(&a, RAD(80.0f)));      // set_ref clamps into the range
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMAX, a.theta_ref);
    TEST_ASSERT_FALSE(adm_set_ref(&a, NAN));            // NaN refused, ref unchanged
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMAX, a.theta_ref);
}

// Ideal rod, given bucket heat.
static float sth(bool pressed, bool rest, uint32_t heat)
{
    return session_step(&s, pressed, rest, s.theta_ref, heat);
}

// Duty gate: bucket too full for the next rep -> wait straight at theta_min, force off; go when it fits.
static void test_duty_hold_waits_at_min_until_rep_fits(void)
{
    uint32_t hot = (uint32_t)(HEAT_REST - 0.5f * REP_HEAT0);                     // rep x 1.2 doesn't fit
    uint32_t ok = (uint32_t)(HEAT_REST - REP_HEAT0 * SESSION_REP_HEAT_MARGIN);   // just fits
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    sth(false, false, hot);
    TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, s.phase);
    for (int i = 0; i < 1000; i++) {        // hold_bottom 0.2 s ends -> DUTY_HOLD, not FLEX
        sth(false, false, hot);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_HOLD, s.phase);
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMIN, s.theta_ref);
    TEST_ASSERT_FALSE(session_force_allowed(&s));
    sth(false, false, ok + 1u);
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_HOLD, s.phase);
    sth(false, false, ok);
    TEST_ASSERT_EQUAL_INT(SESSION_FLEX, s.phase);
    TEST_ASSERT_EQUAL_UINT32(0u, s.reps_done);
    // after a guard rest (DUTY_WAIT) the gate applies too
    sth(false, true, hot);
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_WAIT, s.phase);
    for (int i = 0; i < 2000; i++) {
        sth(false, true, hot);
    }
    sth(false, false, hot);                 // rest over, at min, but the rep doesn't fit
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_HOLD, s.phase);
    sth(false, true, hot);                  // guard rests again: DUTY_WAIT (existing behaviour)
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_WAIT, s.phase);
    sth(false, false, ok);
    TEST_ASSERT_EQUAL_INT(SESSION_FLEX, s.phase);
}

// Empty bucket always passes: an estimate bigger than the budget can't lock the session.
static void test_duty_hold_empty_bucket_passes(void)
{
    prm.rep_heat_init = 2.0f * HEAT_REST;
    prm.hold_bottom_s = 0.0f;
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    sth(false, false, 0u);
    sth(false, false, 0u);
    TEST_ASSERT_EQUAL_INT(SESSION_FLEX, s.phase);
}

// The estimate = net bucket rise from FLEX start to back at theta_min; kept if the rise is <= 0.
static void test_rep_cost_estimate_updates(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    TEST_ASSERT_FLOAT_WITHIN(0.5f, REP_HEAT0, s.rep_heat);
    uint32_t heat = 1000u;
    for (int i = 0; i < 30000 && s.phase != SESSION_FLEX; i++) {
        sth(false, false, heat);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_FLEX, s.phase);
    uint32_t start = heat;
    int n = 0;
    while (s.phase != SESSION_HOLD_BOTTOM && n < 30000) {   // +1 per tick during the rep
        heat++;
        sth(false, false, heat);
        n++;
    }
    TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, s.phase);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, (float)(heat - start), s.rep_heat);
    TEST_ASSERT_TRUE(s.rep_heat > REP_HEAT0);
    float est = s.rep_heat;
    heat = 0u;                              // empty bucket: the next rep starts
    for (int i = 0; i < 30000 && s.phase != SESSION_FLEX; i++) {
        sth(false, false, heat);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_FLEX, s.phase);
    // next rep: bucket stays empty (no net rise) -> estimate kept
    for (int i = 0; i < 30000 && s.phase != SESSION_HOLD_BOTTOM; i++) {
        sth(false, false, heat);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, s.phase);
    TEST_ASSERT_FLOAT_WITHIN(0.5f, est, s.rep_heat);
}

// A press during DUTY_HOLD doesn't start a rep while the gate fails.
static void test_press_in_duty_hold_ignored(void)
{
    uint32_t hot = (uint32_t)HEAT_REST - 1u;
    prm.hold_bottom_s = 100.0f;
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    sth(false, false, hot);
    sth(false, false, hot);                 // hand off once: the next press is new
    for (int i = 0; i < 500; i++) {         // new press ends HOLD_BOTTOM early -> gate fails
        sth(true, false, hot);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_HOLD, s.phase);
    for (int i = 0; i < 5000; i++) {        // pressing, releasing, pressing: still waiting
        sth((i / 300) % 2 == 0, false, hot);
        TEST_ASSERT_EQUAL_INT(SESSION_DUTY_HOLD, s.phase);
        TEST_ASSERT_FLOAT_WITHIN(TOL, TMIN, s.theta_ref);
    }
}

// Check run (ideal rod, test-input motor pattern, not a real result): C3's bucket rule through the
// guard copy, motor on 40 % of ticks while th_ref moves (FLEX/EXTEND), off otherwise. 10 reps:
// the guard never rests during FLEX / HOLD_TOP / EXTEND, and all reps complete.
static void test_bucket_sim_no_mid_rep_rest(void)
{
    duty_guard_t g;
    duty_guard_init(&g, DUTY_FILL_PER_MS, DUTY_HEAT_MAX, DUTY_REST_FRAC, DUTY_RESUME_FRAC);
    prm.reps = 10u;
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    bool driving = false;
    int holds = 0;
    session_phase_t prev = s.phase;
    uint32_t peak = 0u;
    for (int i = 0; i < 600000 && s.phase != SESSION_DONE; i++) {
        bool rest = duty_guard_step(&g, 1u, driving);
        bool in_rep = s.phase == SESSION_FLEX || s.phase == SESSION_HOLD_TOP || s.phase == SESSION_EXTEND;
        if (in_rep) {
            TEST_ASSERT_FALSE(rest);
        }
        peak = g.heat > peak ? g.heat : peak;
        sth(false, rest, g.heat);
        if (s.phase == SESSION_DUTY_HOLD && prev != SESSION_DUTY_HOLD) {
            holds++;
        }
        prev = s.phase;
        driving = (s.phase == SESSION_FLEX || s.phase == SESSION_EXTEND) && (i % 5) < 2;
    }
    TEST_ASSERT_EQUAL_INT(SESSION_DONE, s.phase);
    TEST_ASSERT_EQUAL_UINT32(10u, s.reps_done);
    TEST_ASSERT_GREATER_THAN_INT(0, holds);       // the gate did have to wait
    TEST_ASSERT_LESS_THAN_UINT32(g.rest_at, peak);
}

// ---- Assist-as-needed (control_params.h section 8). Check runs: ideal rod (measured = th_ref),
// effort patterns are test inputs, not patient data.

#define AAN_MAX_REPS 64u    // [test input] log size, > any reps value used below

typedef struct {
    float a_after[AAN_MAX_REPS];    // a after rep j's update
    float top_used[AAN_MAX_REPS];   // robot top while rep j ran
    float peak_th[AAN_MAX_REPS];    // highest th_ref during rep j's FLEX + HOLD_TOP
    uint32_t reps_at[AAN_MAX_REPS]; // reps_done when rep j's update ran
    uint32_t n;
} rep_log_t;

// One tick: shaped force f (pressed = above the dead-band = f > 0), measured angle meas.
static float stf(float f, float meas)
{
    session_feed_force(&s, f);
    return session_step(&s, f > 0.0f, false, meas, 0u);
}

// Whole session, ideal rod, force f_rep during FLEX and HOLD_TOP, 0 elsewhere. Checks every tick:
// th_ref inside the profile, and never above the robot top while the rep runs.
static void run_effort_session(float f_rep, rep_log_t *L)
{
    L->n = 0u;
    float peak = -INFINITY;
    for (uint32_t i = 0u; i < 5000000u && s.phase != SESSION_DONE; i++) {
        session_phase_t ph = s.phase;
        bool in_rep = ph == SESSION_FLEX || ph == SESSION_HOLD_TOP;
        float top = session_robot_top(&s);
        uint32_t up = s.aan_updates;
        float th = stf(in_rep ? f_rep : 0.0f, s.theta_ref);
        TEST_ASSERT_TRUE(th >= TMIN - TOL && th <= TMAX + TOL);
        if (in_rep) {
            TEST_ASSERT_TRUE(th <= top + 1e-6f);
            peak = fmaxf(peak, th);
        }
        if (s.aan_updates != up && L->n < AAN_MAX_REPS) {
            L->a_after[L->n] = s.a;
            L->top_used[L->n] = top;
            L->peak_th[L->n] = peak;
            L->reps_at[L->n] = s.reps_done;
            L->n++;
            peak = -INFINITY;
        }
    }
    TEST_ASSERT_EQUAL_INT(SESSION_DONE, s.phase);
}

static rep_log_t lg;

// Defaults: with g = 1 - f, e = 1 (no effort) keeps a at 1 (0.9f + (1 - 0.9f) = 1 in float).
static void test_aan_defaults_g_is_one_minus_f(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 1.0f, AAN_F * 1.0f + AAN_G * 1.0f);
}

// a. No effort: a stays 1, robot top = theta_max every rep.
static void test_aan_no_effort_full_robot(void)
{
    prm.reps = 5u;      // [test input]
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMAX, session_robot_top(&s));
    run_effort_session(0.0f, &lg);
    TEST_ASSERT_EQUAL_UINT32(5u, lg.n);
    TEST_ASSERT_EQUAL_UINT32(5u, s.aan_updates);
    for (uint32_t j = 0u; j < lg.n; j++) {
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, 1.0f, lg.a_after[j]);
        TEST_ASSERT_FLOAT_WITHIN(TOL, TMAX, lg.top_used[j]);
        TEST_ASSERT_FLOAT_WITHIN(TOL, TMAX, lg.peak_th[j]);
        TEST_ASSERT_EQUAL_UINT32(j + 1u, lg.reps_at[j]);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, s.last_effort_n);
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMAX, s.last_peak_rad);
}

// b. Effort at target every rep: e = 0, a_j = max(a_min, f^j) [derived]. Rep counts at the lower top.
static void test_aan_effort_at_target(void)
{
    prm.reps = 14u;     // [test input] 0.9^12 = 0.282 < a_min: the floor is reached and held
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    run_effort_session(AAN_F_TARGET_N, &lg);
    TEST_ASSERT_EQUAL_UINT32(14u, lg.n);
    double a_prev = (double)AAN_A_INIT;
    printf("effort at target: rep, a expected, a got, robot top deg\n");
    for (uint32_t j = 0u; j < lg.n; j++) {
        double expect = pow((double)AAN_F, (double)(j + 1u));
        expect = expect > (double)AAN_A_MIN ? expect : (double)AAN_A_MIN;
        printf("  %2u  %.5f  %.5f  %.2f\n", (unsigned)(j + 1u), expect, (double)lg.a_after[j],
               (double)lg.top_used[j] * 180.0 / CTRL_PI);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, (float)expect, lg.a_after[j]);
        float top = TMIN + (float)a_prev * (TMAX - TMIN);       // [derived] top this rep ran with
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, top, lg.top_used[j]);
        TEST_ASSERT_FLOAT_WITHIN(TOL, lg.top_used[j], lg.peak_th[j]);   // got there, counted there
        TEST_ASSERT_EQUAL_UINT32(j + 1u, lg.reps_at[j]);
        a_prev = expect;
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, AAN_A_MIN, s.a);
    // [derived] floor: 0.3 x 40 deg = 12 deg above theta_min, i.e. 28 deg below theta_max
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, TMIN + AAN_A_MIN * (TMAX - TMIN), lg.top_used[lg.n - 1u]);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, AAN_F_TARGET_N, s.last_effort_n);
}

// 2026-11-25: AAN switched off (AAN_ENABLE 0): same effort as above, but the robot keeps the full range every
// rep; effort is still measured and reported, and each finished rep still counts as an update.
static void test_aan_off_keeps_full_range(void)
{
    prm.reps = 5u;
    prm.aan_on = false;
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    run_effort_session(AAN_F_TARGET_N, &lg);
    TEST_ASSERT_EQUAL_UINT32(5u, lg.n);
    for (uint32_t j = 0u; j < lg.n; j++) {
        TEST_ASSERT_FLOAT_WITHIN(1e-6f, AAN_A_INIT, lg.a_after[j]);
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, TMAX, lg.top_used[j]);       // robot top = theta_max every rep
        TEST_ASSERT_EQUAL_UINT32(j + 1u, lg.reps_at[j]);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, AAN_F_TARGET_N, s.last_effort_n);
    TEST_ASSERT_EQUAL_UINT32(5u, s.aan_updates);
}

// c. Half effort: e = 0.5, a_j = 0.5 + 0.5 f^j [derived], steady state g 0.5 / (1 - f) = 0.5.
static void test_aan_half_effort_converges(void)
{
    prm.reps = 40u;     // [test input] 0.5 x 0.9^40 = 0.0074 left [derived]
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    run_effort_session(0.5f * AAN_F_TARGET_N, &lg);
    TEST_ASSERT_EQUAL_UINT32(40u, lg.n);
    for (uint32_t j = 0u; j < lg.n; j++) {
        double expect = 0.5 + 0.5 * pow((double)AAN_F, (double)(j + 1u));
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, (float)expect, lg.a_after[j]);
    }
    printf("half effort: a after 40 reps = %.5f (closed form %.5f, steady state %.5f)\n", (double)s.a,
           0.5 + 0.5 * pow((double)AAN_F, 40.0), (double)(AAN_G * 0.5f / (1.0f - AAN_F)));
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 0.5f, s.a);
}

// Run from the start to HOLD_TOP of rep 1, no force, ideal rod.
static void to_first_hold_top(void)
{
    for (int i = 0; i < 30000 && s.phase != SESSION_HOLD_TOP; i++) {
        stf(0.0f, s.theta_ref);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_HOLD_TOP, s.phase);
}

// Ticks spent in HOLD_TOP with force f; finger at `below` for the first t_below s, then at TMAX.
static float hold_top_time(float f, float below, float t_below)
{
    int n = 0;
    while (s.phase == SESSION_HOLD_TOP && n < 100000) {
        stf(f, (float)n * DT < t_below ? below : TMAX);
        n++;
    }
    TEST_ASSERT_EQUAL_INT(SESSION_EXTEND, s.phase);
    return (float)n * DT;
}

// d. HOLD_TOP waits while the person presses below theta_max (up to hold_press_max_s extra);
// once the finger is at theta_max the normal timer runs.
static void test_aan_hold_top_waits_while_pressing(void)
{
    prm.aan_a_init = 0.5f;      // [test input] robot top 30 deg, theta_max 50 deg
    const float f = 1.0f;       // [test input] shaped press (N)
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    to_first_hold_top();
    float below = session_robot_top(&s);
    TEST_ASSERT_TRUE(below < TMAX - SESSION_ARRIVE_TOL_RAD);
    // pressing the whole hold, finger stuck below max: hold = hold_top + hold_press_max
    float t = hold_top_time(f, below, 1000.0f);
    printf("hold while pressing below max: %.4f s (hold_top + hold_press_max = %.4f s)\n", (double)t,
           (double)(prm.hold_top_s + prm.hold_press_max_s));
    TEST_ASSERT_GREATER_THAN_FLOAT(prm.hold_top_s, t);
    // compare in whole ticks: the session's float timers (5000 x 0.001 s) can end 1 tick late each
    int n_max = (int)lroundf((prm.hold_top_s + prm.hold_press_max_s) / DT) + 2;   // [derived] + 2 ticks
    TEST_ASSERT_LESS_OR_EQUAL_INT(n_max, (int)lroundf(t / DT));
    TEST_ASSERT_FLOAT_WITHIN(2.5f * DT, prm.hold_top_s + prm.hold_press_max_s, t);
    // pressing, finger below max for 1 s, then at max (still pressing): 1 s + normal hold
    const float t_below = 1.0f;     // [test input] s
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    to_first_hold_top();
    t = hold_top_time(f, below, t_below);
    TEST_ASSERT_FLOAT_WITHIN(2.5f * DT, t_below + prm.hold_top_s, t);
    // no force, finger below max: normal hold only
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    to_first_hold_top();
    t = hold_top_time(0.0f, below, 1000.0f);
    TEST_ASSERT_FLOAT_WITHIN(2.5f * DT, prm.hold_top_s, t);
}

// e. Effort above target: e clamped at -1 (a1 = f - g = 0.8, not 0.9 - 0.1 x 2 = 0.7), a never below a_min.
static void test_aan_effort_above_target_clamped(void)
{
    prm.reps = 8u;      // [test input] a = 0.8, 0.62, 0.458, 0.312, then the 0.3 floor [derived]
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    run_effort_session(3.0f * AAN_F_TARGET_N, &lg);   // [test input] e = -2 before the clamp
    TEST_ASSERT_EQUAL_UINT32(8u, lg.n);
    double a = (double)AAN_A_INIT;
    for (uint32_t j = 0u; j < lg.n; j++) {
        a = (double)AAN_F * a - (double)AAN_G;
        a = a > (double)AAN_A_MIN ? a : (double)AAN_A_MIN;
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, (float)a, lg.a_after[j]);
        TEST_ASSERT_TRUE(lg.a_after[j] >= AAN_A_MIN);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.8f, lg.a_after[0]);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, AAN_A_MIN, s.a);
}

// f. Bad assist-as-needed params refused (all values [test input]).
static void test_aan_bad_params(void)
{
    session_params_t bad;
    bad = prm; bad.aan_f = 1.0f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.aan_f = -0.1f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.aan_g = 0.0f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.aan_g = NAN;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.aan_a_min = 0.0f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.aan_a_min = 0.5f; bad.aan_a_init = 0.4f;     // a_init < a_min
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.aan_a_init = 1.1f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.aan_f_target_n = 0.0f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.hold_press_max_s = -1.0f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    TEST_ASSERT_EQUAL_INT(SESSION_BAD, s.phase);
    bad = prm; bad.aan_a_min = 1.0f; bad.aan_a_init = 1.0f;    // edges allowed
    bad.aan_f = 0.0f; bad.hold_press_max_s = 0.0f;
    TEST_ASSERT_TRUE(session_init(&s, &bad, TMIN));
}

// g. Turn-around: rep 1 at target (a -> 0.9). On the return, a hard press (3 x target) turns it
// around; the person keeps pressing, lighter, at exactly target through the new FLEX + HOLD_TOP.
// Checks the new rep's mean is only its own FLEX + HOLD_TOP ticks: mean = target (the hard press
// during EXTEND is not in it, nor rep 1's sum), so a = 0.9 x 0.9 = 0.81 [derived], and the rep counts.
static void test_aan_turn_around_fresh_average(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    for (int i = 0; i < 100000 && s.aan_updates == 0u; i++) {
        bool in_rep = s.phase == SESSION_FLEX || s.phase == SESSION_HOLD_TOP;
        stf(in_rep ? AAN_F_TARGET_N : 0.0f, s.theta_ref);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_EXTEND, s.phase);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, AAN_F, s.a);
    // 3 s of the return, hand off (the press will be new): from 50 deg down to 24.6 deg [derived], more than
    // SESSION_TURN_COUNT_FRAC of the 36 deg (robot top 46 deg - min) range below the top, so the rep counts
    for (int i = 0; i < 3000; i++) {
        stf(0.0f, s.theta_ref);
    }
    TEST_ASSERT_TRUE(session_robot_top(&s) - s.theta_ref >=
                     SESSION_TURN_COUNT_FRAC * (session_robot_top(&s) - TMIN));
    TEST_ASSERT_EQUAL_INT(SESSION_EXTEND, s.phase);
    for (int i = 0; i < 1000 && s.phase == SESSION_EXTEND; i++) {
        stf(3.0f * AAN_F_TARGET_N, s.theta_ref);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_FLEX, s.phase);
    TEST_ASSERT_EQUAL_UINT32(0u, s.f_n);     // fresh average at the turn-around
    float top = session_robot_top(&s);
    float peak = -INFINITY;
    for (int i = 0; i < 100000 && s.aan_updates == 1u; i++) {
        float th = stf(AAN_F_TARGET_N, s.theta_ref);
        TEST_ASSERT_TRUE(th <= top + 1e-6f);
        peak = fmaxf(peak, th);
    }
    TEST_ASSERT_EQUAL_UINT32(2u, s.aan_updates);
    TEST_ASSERT_EQUAL_UINT32(2u, s.reps_done);
    TEST_ASSERT_FLOAT_WITHIN(TOL, top, peak);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, AAN_F_TARGET_N, s.last_effort_n);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, AAN_F, s.last_a);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, AAN_F * AAN_F, s.a);
}

// ---- Turn-around count rule (SESSION_TURN_COUNT_FRAC), triggered mode, resistance. Check runs, ideal rod.

// Board log 222507: a press right after the top must not give a free rep or an assist update.
static void test_press_right_after_top_not_counted(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    run_until(SESSION_HOLD_TOP, false, false, 20.0f);
    run_until(SESSION_EXTEND, false, false, 2.0f);
    TEST_ASSERT_EQUAL_UINT32(1u, s.reps_done);
    TEST_ASSERT_EQUAL_UINT32(1u, s.aan_updates);
    for (int i = 0; i < 100; i++) {         // 0.1 s into the return, hand off
        st(false, false);
    }
    TEST_ASSERT_TRUE(run_until(SESSION_FLEX, true, false, 1.0f) > 0.0f);   // new press turns it around
    TEST_ASSERT_TRUE(s.no_count);
    TEST_ASSERT_TRUE(session_force_allowed(&s));
    TEST_ASSERT_TRUE(run_until(SESSION_HOLD_TOP, false, false, 20.0f) > 0.0f);   // climbs back up
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMAX, s.theta_ref);
    TEST_ASSERT_EQUAL_UINT32(1u, s.reps_done);
    TEST_ASSERT_TRUE(run_until(SESSION_EXTEND, false, false, 2.0f) > 0.0f);
    TEST_ASSERT_EQUAL_UINT32(1u, s.aan_updates);    // no assist update for the uncounted climb
    TEST_ASSERT_EQUAL_UINT32(1u, s.reps_done);
    // next normal rep from theta_min counts again
    TEST_ASSERT_TRUE(run_until(SESSION_HOLD_TOP, false, false, 30.0f) > 0.0f);
    TEST_ASSERT_FALSE(s.no_count);
    TEST_ASSERT_EQUAL_UINT32(2u, s.reps_done);
}

// Triggered: HOLD_BOTTOM has no timer. A hand resting on the disc doesn't start a rep; a new press does.
static void test_triggered_waits_for_new_press(void)
{
    prm.triggered = true;
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    st(false, false);
    TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, s.phase);
    for (int i = 0; i < 30000; i++) {       // 30 s pressed from the first tick: not a new press
        st(true, false);
        TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, s.phase);
    }
    for (int i = 0; i < 30000; i++) {       // 30 s hand off
        st(false, false);
        TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, s.phase);
        TEST_ASSERT_FLOAT_WITHIN(TOL, TMIN, s.theta_ref);
    }
    float t = run_until(SESSION_FLEX, true, false, 1.0f);
    TEST_ASSERT_FLOAT_WITHIN(2.0f * DT, SESSION_PRESS_MS / 1000.0f, t);
    TEST_ASSERT_EQUAL_UINT32(0u, s.reps_done);
    // after the rep, back at min it waits again
    TEST_ASSERT_TRUE(run_until(SESSION_HOLD_BOTTOM, false, false, 30.0f) > 0.0f);
    TEST_ASSERT_EQUAL_UINT32(1u, s.reps_done);
    for (int i = 0; i < 30000; i++) {
        st(false, false);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, s.phase);
}

// Triggered: after a duty wait or a duty hold the session goes to HOLD_BOTTOM (waits for a press), not FLEX.
static void test_triggered_after_duty_waits_at_bottom(void)
{
    prm.triggered = true;
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    st(false, false);
    st(false, false);                       // hand off once: the next press is new
    TEST_ASSERT_TRUE(run_until(SESSION_FLEX, true, false, 1.0f) > 0.0f);
    for (int i = 0; i < 1000; i++) {
        st(false, false);
    }
    st(false, true);
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_WAIT, s.phase);
    for (int i = 0; i < 20000; i++) {
        st(false, true);
    }
    st(false, false);                       // rest over, at min
    TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, s.phase);
    for (int i = 0; i < 10000; i++) {
        st(false, false);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, s.phase);
    // duty hold: press with a full bucket -> DUTY_HOLD; bucket fits -> HOLD_BOTTOM again (no rep yet)
    uint32_t hot = (uint32_t)HEAT_REST - 1u;
    uint32_t ok = (uint32_t)(HEAT_REST - REP_HEAT0 * SESSION_REP_HEAT_MARGIN);
    for (int i = 0; i < 500 && s.phase == SESSION_HOLD_BOTTOM; i++) {
        sth(true, false, hot);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_HOLD, s.phase);
    sth(true, false, ok);
    TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, s.phase);
    for (int i = 0; i < 10000; i++) {       // still pressing: not a new press in this phase
        sth(true, false, ok);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, s.phase);
    sth(false, false, ok);
    TEST_ASSERT_TRUE(run_until(SESSION_FLEX, true, false, 1.0f) > 0.0f);
    TEST_ASSERT_EQUAL_UINT32(0u, s.reps_done);
}

// Resistance in FLEX: hold at the measured angle, force off, for resist_hold_s; then back to min, no rep.
static void test_resist_in_flex_holds_then_extends(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    run_until(SESSION_FLEX, false, false, 2.0f);
    for (int i = 0; i < 2000; i++) {
        st(false, false);
    }
    float meas = s.theta_ref - RAD(5.0f);   // [test input] rod lagging 5 deg behind th_ref
    session_resist(&s, meas);
    TEST_ASSERT_EQUAL_INT(SESSION_RESIST, s.phase);
    TEST_ASSERT_FLOAT_WITHIN(TOL, meas, s.theta_ref);
    TEST_ASSERT_FALSE(session_force_allowed(&s));
    TEST_ASSERT_EQUAL_UINT32(1u, s.resist_row);
    TEST_ASSERT_EQUAL_UINT32(1u, s.resist_total);
    session_resist(&s, TMIN);               // ignored while already resisting
    TEST_ASSERT_EQUAL_UINT32(1u, s.resist_total);
    TEST_ASSERT_FLOAT_WITHIN(TOL, meas, s.theta_ref);
    int n = 0;
    while (s.phase == SESSION_RESIST && n < 10000) {
        session_step(&s, true, false, meas, 0u);    // pressing changes nothing
        if (s.phase == SESSION_RESIST) {
            TEST_ASSERT_FLOAT_WITHIN(TOL, meas, s.theta_ref);
            TEST_ASSERT_FALSE(session_force_allowed(&s));
        }
        n++;
    }
    TEST_ASSERT_EQUAL_INT(SESSION_EXTEND, s.phase);
    TEST_ASSERT_FLOAT_WITHIN(2.0f * DT, RESIST_HOLD_S, (float)n * DT);
    TEST_ASSERT_TRUE(run_until(SESSION_HOLD_BOTTOM, false, false, 20.0f) > 0.0f);
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMIN, s.theta_ref);
    TEST_ASSERT_EQUAL_UINT32(0u, s.reps_done);
    TEST_ASSERT_EQUAL_UINT32(0u, s.aan_updates);
}

// The hold angle is clamped into the profile; a non-finite angle keeps th_ref; BAD ignores the event.
static void test_resist_angle_clamped(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    run_until(SESSION_FLEX, false, false, 2.0f);
    session_resist(&s, RAD(80.0f));
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMAX, s.theta_ref);
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    run_until(SESSION_FLEX, false, false, 2.0f);
    session_resist(&s, RAD(-5.0f));
    TEST_ASSERT_FLOAT_WITHIN(TOL, TMIN, s.theta_ref);
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    run_until(SESSION_FLEX, false, false, 2.0f);
    for (int i = 0; i < 1000; i++) {
        st(false, false);
    }
    float th = s.theta_ref;
    session_resist(&s, NAN);
    TEST_ASSERT_EQUAL_INT(SESSION_RESIST, s.phase);
    TEST_ASSERT_FLOAT_WITHIN(TOL, th, s.theta_ref);
    session_params_t bad = prm;
    bad.reps = 0u;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    session_resist(&s, TMIN);
    TEST_ASSERT_EQUAL_INT(SESSION_BAD, s.phase);
    TEST_ASSERT_EQUAL_UINT32(0u, s.resist_total);
    session_resist(NULL, TMIN);             // no crash
}

// One resisted attempt: from wherever the session is, run to FLEX, 1 s in, resist at th_ref.
static void resist_once(void)
{
    TEST_ASSERT_TRUE(run_until(SESSION_FLEX, false, false, 30.0f) >= 0.0f);
    for (int i = 0; i < 1000; i++) {
        st(false, false);
    }
    session_resist(&s, s.theta_ref);
}

// resist_max events with no counted rep between -> RESIST_STOP (stays, force off, caller faults).
static void test_resist_max_in_a_row_stops(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    for (uint32_t k = 1u; k < RESIST_MAX_IN_A_ROW; k++) {
        resist_once();
        TEST_ASSERT_EQUAL_INT(SESSION_RESIST, s.phase);
        TEST_ASSERT_EQUAL_UINT32(k, s.resist_row);
    }
    resist_once();
    TEST_ASSERT_EQUAL_INT(SESSION_RESIST_STOP, s.phase);
    TEST_ASSERT_EQUAL_UINT32(RESIST_MAX_IN_A_ROW, s.resist_row);
    TEST_ASSERT_EQUAL_UINT32(RESIST_MAX_IN_A_ROW, s.resist_total);
    TEST_ASSERT_EQUAL_UINT32(0u, s.reps_done);
    TEST_ASSERT_FALSE(session_force_allowed(&s));
    float th = s.theta_ref;
    for (int i = 0; i < 20000; i++) {       // stays put; presses and duty rests change nothing
        st((i / 300) % 2 == 0, (i / 5000) % 2 == 1);
        TEST_ASSERT_EQUAL_INT(SESSION_RESIST_STOP, s.phase);
        TEST_ASSERT_FLOAT_WITHIN(TOL, th, s.theta_ref);
    }
    session_resist(&s, TMIN);               // ignored
    TEST_ASSERT_EQUAL_UINT32(RESIST_MAX_IN_A_ROW, s.resist_total);
}

// A counted rep between events resets the row.
static void test_counted_rep_resets_resist_row(void)
{
    prm.reps = 10u;
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    for (uint32_t k = 1u; k < RESIST_MAX_IN_A_ROW; k++) {
        resist_once();
    }
    TEST_ASSERT_EQUAL_UINT32(RESIST_MAX_IN_A_ROW - 1u, s.resist_row);
    TEST_ASSERT_TRUE(run_until(SESSION_HOLD_TOP, false, false, 30.0f) > 0.0f);   // a full, counted rep
    TEST_ASSERT_EQUAL_UINT32(1u, s.reps_done);
    TEST_ASSERT_EQUAL_UINT32(0u, s.resist_row);
    resist_once();
    TEST_ASSERT_EQUAL_INT(SESSION_RESIST, s.phase);
    TEST_ASSERT_EQUAL_UINT32(1u, s.resist_row);
    TEST_ASSERT_EQUAL_UINT32(RESIST_MAX_IN_A_ROW, s.resist_total);
}

// A duty rest during RESIST doesn't cut the hold short; the rest takes over once the hold ends.
static void test_duty_rest_during_resist_keeps_hold(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    resist_once();
    float th = s.theta_ref;
    int n = 0;
    while (s.phase == SESSION_RESIST && n < 10000) {
        st(false, true);
        if (s.phase == SESSION_RESIST) {
            TEST_ASSERT_FLOAT_WITHIN(TOL, th, s.theta_ref);
        }
        n++;
    }
    TEST_ASSERT_FLOAT_WITHIN(2.0f * DT, RESIST_HOLD_S, (float)n * DT);
    TEST_ASSERT_EQUAL_INT(SESSION_EXTEND, s.phase);
    st(false, true);
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_WAIT, s.phase);
}

// Resistance during a duty wait: back to DUTY_WAIT after the hold, never EXTEND (force stays off, so a
// press can't start a rep past the duty gate) (review 2026-11-20).
static void test_resist_in_duty_wait_returns_to_duty_wait(void)
{
    TEST_ASSERT_TRUE(session_init(&s, &prm, TMIN));
    TEST_ASSERT_TRUE(run_until(SESSION_FLEX, false, false, 30.0f) >= 0.0f);
    for (int i = 0; i < 1000; i++) {
        st(false, false);
    }
    st(false, true);
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_WAIT, s.phase);
    st(false, false);                       // rest over, still on the way down
    session_resist(&s, s.theta_ref);
    TEST_ASSERT_EQUAL_INT(SESSION_RESIST, s.phase);
    for (int i = 0; i < (int)(RESIST_HOLD_S / DT) + 5; i++) {
        st(true, false);                    // pressing the whole time
        TEST_ASSERT_FALSE(session_force_allowed(&s));
        TEST_ASSERT_NOT_EQUAL(SESSION_FLEX, s.phase);
        TEST_ASSERT_NOT_EQUAL(SESSION_EXTEND, s.phase);
    }
    TEST_ASSERT_EQUAL_INT(SESSION_DUTY_WAIT, s.phase);
}

// Bad turn-around / resistance params refused; edges allowed.
static void test_turn_resist_bad_params(void)
{
    session_params_t bad;
    bad = prm; bad.turn_count_frac = -0.1f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.turn_count_frac = 1.1f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.turn_count_frac = NAN;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.resist_hold_s = -1.0f;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.resist_hold_s = INFINITY;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    bad = prm; bad.resist_max = 0u;
    TEST_ASSERT_FALSE(session_init(&s, &bad, TMIN));
    TEST_ASSERT_EQUAL_INT(SESSION_BAD, s.phase);
    bad = prm; bad.turn_count_frac = 0.0f; bad.resist_hold_s = 0.0f; bad.resist_max = 1u;
    TEST_ASSERT_TRUE(session_init(&s, &bad, TMIN));
    bad.turn_count_frac = 1.0f;
    TEST_ASSERT_TRUE(session_init(&s, &bad, TMIN));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_no_force_full_session);
    RUN_TEST(test_press_turns_return_around_and_counts);
    RUN_TEST(test_press_starts_early_from_bottom);
    RUN_TEST(test_last_return_not_turned_around);
    RUN_TEST(test_duty_rest_goes_to_min_then_resumes);
    RUN_TEST(test_bad_params);
    RUN_TEST(test_start_outside_range_clamped);
    RUN_TEST(test_waits_for_the_rod);
    RUN_TEST(test_resting_hand_does_not_run_reps_up);
    RUN_TEST(test_with_admittance_never_past_max);
    RUN_TEST(test_duty_hold_waits_at_min_until_rep_fits);
    RUN_TEST(test_duty_hold_empty_bucket_passes);
    RUN_TEST(test_rep_cost_estimate_updates);
    RUN_TEST(test_press_in_duty_hold_ignored);
    RUN_TEST(test_bucket_sim_no_mid_rep_rest);
    RUN_TEST(test_aan_defaults_g_is_one_minus_f);
    RUN_TEST(test_aan_no_effort_full_robot);
    RUN_TEST(test_aan_effort_at_target);
    RUN_TEST(test_aan_off_keeps_full_range);
    RUN_TEST(test_aan_half_effort_converges);
    RUN_TEST(test_aan_hold_top_waits_while_pressing);
    RUN_TEST(test_aan_effort_above_target_clamped);
    RUN_TEST(test_aan_bad_params);
    RUN_TEST(test_aan_turn_around_fresh_average);
    RUN_TEST(test_press_right_after_top_not_counted);
    RUN_TEST(test_triggered_waits_for_new_press);
    RUN_TEST(test_triggered_after_duty_waits_at_bottom);
    RUN_TEST(test_resist_in_flex_holds_then_extends);
    RUN_TEST(test_resist_angle_clamped);
    RUN_TEST(test_resist_max_in_a_row_stops);
    RUN_TEST(test_counted_rep_resets_resist_row);
    RUN_TEST(test_duty_rest_during_resist_keeps_hold);
    RUN_TEST(test_turn_resist_bad_params);
    RUN_TEST(test_resist_in_duty_wait_returns_to_duty_wait);
    return UNITY_END();
}
