// CHECK RUN 1 (2026-11-20): PC simulation of the board test parts not run yet on the board
// (triggered session, resistance check) plus the short turn-around event text. NOT a board result.
// Real library code in the loop: ctrl_core_step() (2026-11-25; the board runs the same function):
//   session_feed_force -> resist_step(last th_d, measured) -> session_resist -> session_step -> adm_step.
// Rod and person are simple models; every value they use is a [test input] below.
// Duty bucket held at 0 (duty gate always passes): duty is NOT simulated here.
// Each test prints bench-style "###" event lines (same text choice as ctrl_bench.c) and writes a CSV
// (t, phase, reps, th_ref, th_d, measured, F) to .pio/checkrun1_<name>.csv (copy to sims/data/checkrun1/ for the plot).

#include <math.h>
#include <stdio.h>
#include <unity.h>
#include "control_params.h"
#include "high_level/session.h"
#include "high_level/resist.h"
#include "mid_level/adm.h"
#include "ctrl_core.h"

#define RAD(d) ((d) * CTRL_PI / 180.0f)
#define DEG(r) ((r) * 180.0f / CTRL_PI)
#define DT (1.0f / LOOP_RATE_HZ)

// Profile from board log 225618 (LIMIT SET lines) [measurement]
#define PROF_MIN RAD(19.545f)
#define PROF_MAX RAD(55.726f)
// Rod model [test input]: the measured angle moves toward th_d at up to ROD_RATE, and stops inside
// ROD_DEADBAND (like the PI dead-band, 1.48 deg). ROD_RATE = 1.1 x th_ref speed: the board rod keeps up
// with th_ref but runs at its limit going out (logs 210559, 222507).
#define ROD_RATE (1.1f * SESSION_OMEGA_REF_RAD_S)
#define ROD_DEADBAND RAD(1.0f)
// Person [test input]
#define F_PRESS_N 1.5f              // a start/turn-around press, above the 0.5 N dead-band
#define PRESS_TICKS 300             // 0.3 s press

static session_params_t sp;
static resist_params_t rp;
static adm_params_t ap;
static ctrl_core_t core;            // adm + session + resist: the board's ctrl_core.c
static float meas, t_now;
static bool stopped;                // RES-STOP reached (board: fault latched)
static float rod_factor;            // 1 = free rod, < 1 = finger holding it back (resisting)
static FILE *csv;

static const char *phase_name(session_phase_t p)
{
    static const char *n[] = {"ROD-IN", "HOLD-MIN", "ROD-OUT", "HOLD-MAX", "DUTY", "DONE", "BAD",
                              "DUTY-MIN", "RESIST", "RES-STOP"};
    return ((unsigned)p < 10u) ? n[p] : "?";
}

void setUp(void)
{
    sp = (session_params_t){
        .theta_min_rad = PROF_MIN, .theta_max_rad = PROF_MAX,
        .omega_ref_rad_s = SESSION_OMEGA_REF_RAD_S,
        .reps = SESSION_REPS, .hold_top_s = SESSION_HOLD_TOP_S, .hold_bottom_s = SESSION_HOLD_BOTTOM_S,
        .press_s = SESSION_PRESS_MS / 1000.0f, .arrive_tol_rad = SESSION_ARRIVE_TOL_RAD, .dt_s = DT,
        .heat_rest = DUTY_REST_FRAC * (float)DUTY_HEAT_MAX, .rep_heat_init = 1000.0f,
        .rep_heat_margin = SESSION_REP_HEAT_MARGIN,
        .aan_f = AAN_F, .aan_g = AAN_G, .aan_f_target_n = AAN_F_TARGET_N,
        .aan_a_min = AAN_A_MIN, .aan_a_init = AAN_A_INIT, .hold_press_max_s = AAN_HOLD_PRESS_MAX_S,
        .triggered = false, .turn_count_frac = SESSION_TURN_COUNT_FRAC,
        .resist_hold_s = RESIST_HOLD_S, .resist_max = RESIST_MAX_IN_A_ROW,
    };
    rp = (resist_params_t){
        .window_s = RESIST_WINDOW_S, .lag_rad = RESIST_LAG_RAD,
        .min_progress_rad = RESIST_MIN_PROGRESS_RAD, .keep_rad = RESIST_KEEP_RAD, .dt_s = DT,
    };
    ap = (adm_params_t){
        .k_n_rad = ADM_K_F_N_RAD, .wn_rad_s = ADM_WN_RAD_S, .zeta = ADM_ZETA,
        .theta_min_rad = PROF_MIN, .theta_max_rad = PROF_MAX, .dt_s = DT,
    };
    rod_factor = 1.0f;
}
void tearDown(void) {}

static void start(const char *name, bool triggered, uint32_t reps)
{
    sp.triggered = triggered;
    sp.reps = reps;
    meas = PROF_MIN + RAD(5.0f);    // [test input] start a little above min
    TEST_ASSERT_TRUE(session_init(&core.ses, &sp, meas));
    TEST_ASSERT_TRUE(resist_init(&core.res, &rp));
    TEST_ASSERT_TRUE(adm_init(&core.adm, &ap, meas));
    ctrl_core_reset_history(&core);
    stopped = false;
    t_now = 0.0f;
    char fn[64];
    snprintf(fn, sizeof fn, ".pio/checkrun1_%s.csv", name);   // build folder, not the repo root
    csv = fopen(fn, "w");
    if (csv) {
        fprintf(csv, "t_s,phase,reps,th_ref_deg,th_d_deg,meas_deg,F_N\n");
    }
    printf("\n--- CHECK RUN 1: %s (%s, %lu reps) ---\n", name, triggered ? "TRIGGERED" : "AUTOMATED",
           (unsigned long)reps);
}

static void finish(void)
{
    if (csv) {
        fclose(csv);
        csv = NULL;
    }
}

// Same event text choice as ctrl_bench.c (phase changes only).
static void event(session_phase_t from, const session_t *s)
{
    switch (s->phase) {
    case SESSION_FLEX:
        if (from == SESSION_EXTEND && s->no_count) {
            printf("### [%6.2fs] press turned the retract around near the top: ROD OUT again, no new rep\n", t_now);
        } else if (from == SESSION_EXTEND) {
            printf("### [%6.2fs] press turned the retract around: ROD OUT again (rep %lu)\n", t_now,
                   (unsigned long)s->reps_done + 1u);
        } else {
            printf("### [%6.2fs] rep %lu: ROD OUT to %.1f deg (%.0f%% of range)\n", t_now,
                   (unsigned long)s->reps_done + 1u, DEG(session_robot_top(s)), s->a * 100.0f);
        }
        break;
    case SESSION_HOLD_TOP:
        if (s->no_count) {
            printf("### [%6.2fs] back at the top (rep %lu not counted again)\n", t_now, (unsigned long)s->reps_done);
        } else {
            printf("### [%6.2fs] rep %lu counted\n", t_now, (unsigned long)s->reps_done);
        }
        break;
    case SESSION_HOLD_BOTTOM:
        printf("### [%6.2fs] at min%s\n", t_now, s->p.triggered ? ": PRESS to start the next rep" : "");
        break;
    case SESSION_RESIST:
        printf("### [%6.2fs] RESISTANCE at %.1f deg: holding %.0f ms, then back to min (%lu in a row)\n", t_now,
               DEG(meas), RESIST_HOLD_S * 1000.0f, (unsigned long)s->resist_row);
        break;
    default:
        printf("### [%6.2fs] %s\n", t_now, phase_name(s->phase));
        break;
    }
}

// One control tick with force F (N): the SAME core as the board (ctrl_core_step, 2026-11-25), then the rod model.
// RES-STOP latches like the board's fault: the core is not called again and the rod stays where it is.
static void tick(float f_n)
{
    session_phase_t from = core.ses.phase;
    float th_d = meas;
    if (!stopped) {
        const ctrl_core_in_t in = {
            .f_n = f_n, .touched = true, .rest = false, .session = true,
            .meas_rad = meas, .heat = 0u, .deadband_n = F_DEADBAND_N,
        };
        ctrl_core_out_t out;
        ctrl_core_result_t r = ctrl_core_step(&core, &in, &out);
        if (r == CTRL_CORE_FAULT_RESIST) {
            stopped = true;             // board: CTRL_FAULT_RESIST, motor off
        } else {
            TEST_ASSERT_EQUAL_INT(CTRL_CORE_OK, r);
            th_d = out.theta_d;
        }
    }
    TEST_ASSERT_TRUE(th_d >= PROF_MIN - 1e-5f && th_d <= PROF_MAX + 1e-5f);
    // rod model
    float e = th_d - meas;
    if (fabsf(e) > ROD_DEADBAND && !stopped) {
        float step = ROD_RATE * rod_factor * DT;
        meas += (e > 0.0f) ? fminf(step, e) : -fminf(step, -e);
    }
    t_now += DT;
    if (core.ses.phase != from) {
        event(from, &core.ses);
    }
    if (csv && ((int)lroundf(t_now / DT) % 20) == 0) {
        fprintf(csv, "%.3f,%d,%lu,%.3f,%.3f,%.3f,%.3f\n", t_now, (int)core.ses.phase, (unsigned long)core.ses.reps_done,
                DEG(core.adm.theta_ref), DEG(th_d), DEG(meas), f_n);
    }
}

// Run with force f until the phase is ph; returns seconds taken, -1 if not within max_s.
static float run_until(session_phase_t ph, float f, float max_s)
{
    float t0 = t_now;
    while (core.ses.phase != ph) {
        if (t_now - t0 > max_s) {
            return -1.0f;
        }
        tick(f);
    }
    return t_now - t0;
}
static void run_for(float s, float f)
{
    int n = (int)lroundf(s / DT);
    for (int i = 0; i < n; i++) {
        tick(f);
    }
}
static void press(void)
{
    for (int i = 0; i < PRESS_TICKS; i++) {
        tick(F_PRESS_N);
    }
}

// A: triggered session. Each rep must wait at min (no timer) until a press.
static void test_A_triggered_waits_for_press(void)
{
    start("A_triggered", true, 3u);
    TEST_ASSERT_TRUE(run_until(SESSION_HOLD_BOTTOM, 0.0f, 20.0f) >= 0.0f);
    // (A hand already on the disc before min would turn the return around; the "new press" rule is
    // covered in test_session, not here.)
    const float waits[3] = {2.0f, 6.0f, 1.0f};      // [test input] time the person waits at min
    for (int r = 0; r < 3; r++) {
        run_for(waits[r], 0.0f);
        TEST_ASSERT_EQUAL_INT(SESSION_HOLD_BOTTOM, core.ses.phase);   // still waiting: no timer
        TEST_ASSERT_EQUAL_UINT32((uint32_t)r, core.ses.reps_done);
        press();
        TEST_ASSERT_EQUAL_INT(SESSION_FLEX, core.ses.phase);
        session_phase_t next = (r < 2) ? SESSION_HOLD_BOTTOM : SESSION_DONE;
        TEST_ASSERT_TRUE(run_until(next, 0.0f, 30.0f) >= 0.0f);
        TEST_ASSERT_EQUAL_UINT32((uint32_t)r + 1u, core.ses.reps_done);
    }
    TEST_ASSERT_EQUAL_UINT32(0u, core.ses.resist_total);
    printf("RESULT A: 3 reps, each waited at min until a press (waits 2 / 6 / 1 s); 0 resistance events\n");
    finish();
}

// B: resistance. Rep 2 held back (rod at 20 % speed) -> RESISTANCE, hold, back to min, not counted.
// Rep 3 free -> counted (row reset). Reps 4-6 held back -> 3 in a row -> RESIST_STOP (motor-off fault).
static void test_B_resistance_and_stop(void)
{
    start("B_resist", false, SESSION_REPS);
    const float slow = 0.2f;                        // [test input] finger holding the rod back
    TEST_ASSERT_TRUE(run_until(SESSION_FLEX, 0.0f, 20.0f) >= 0.0f);
    TEST_ASSERT_TRUE(run_until(SESSION_HOLD_BOTTOM, 0.0f, 30.0f) >= 0.0f);   // rep 1 free
    TEST_ASSERT_EQUAL_UINT32(1u, core.ses.reps_done);
    for (int r = 0; r < 5; r++) {
        bool resisted = (r != 1);                   // attempt at rep 2 resisted; rep 2 free; rep 3 x3 resisted
        TEST_ASSERT_TRUE(run_until(SESSION_FLEX, 0.0f, 10.0f) >= 0.0f);
        rod_factor = resisted ? slow : 1.0f;
        float t_flex = t_now;
        if (resisted) {
            float t = run_until((r == 4) ? SESSION_RESIST_STOP : SESSION_RESIST, 0.0f, 10.0f);
            TEST_ASSERT_TRUE(t > 0.0f);
            printf("    resistance detected %.2f s after ROD OUT\n", t_now - t_flex);
            rod_factor = 1.0f;
            if (r == 4) {
                break;
            }
            TEST_ASSERT_TRUE(run_until(SESSION_HOLD_BOTTOM, 0.0f, 20.0f) >= 0.0f);
        } else {
            TEST_ASSERT_TRUE(run_until(SESSION_HOLD_BOTTOM, 0.0f, 30.0f) >= 0.0f);
            TEST_ASSERT_EQUAL_UINT32(2u, core.ses.reps_done);
        }
    }
    TEST_ASSERT_TRUE(run_until(SESSION_RESIST_STOP, 0.0f, 1.0f) >= 0.0f);
    TEST_ASSERT_EQUAL_UINT32(2u, core.ses.reps_done);
    TEST_ASSERT_EQUAL_UINT32(4u, core.ses.resist_total);
    printf("RESULT B: 4 resistance events, reps counted 2, stopped after 3 in a row (fault 9, motor off)\n");
    finish();
}

// B2: gentle drag (rod at 60 % speed) must NOT count as resistance (progress per window above 1 deg).
static void test_B2_gentle_drag_no_event(void)
{
    start("B2_gentle", false, 2u);
    rod_factor = 0.6f;                              // [test input]
    TEST_ASSERT_TRUE(run_until(SESSION_DONE, 0.0f, 60.0f) >= 0.0f);
    TEST_ASSERT_EQUAL_UINT32(0u, core.ses.resist_total);
    TEST_ASSERT_EQUAL_UINT32(2u, core.ses.reps_done);
    printf("RESULT B2: rod at 60%% speed: 2 reps, 0 resistance events\n");
    finish();
}

// C: turn-around text. Press 0.5 s into the return -> no new rep, "not counted again" text.
// Press once the finger is more than half way down -> counted rep.
static void test_C_turnaround_text(void)
{
    start("C_turn", false, 3u);
    TEST_ASSERT_TRUE(run_until(SESSION_HOLD_TOP, 0.0f, 30.0f) >= 0.0f);    // rep 1
    TEST_ASSERT_TRUE(run_until(SESSION_EXTEND, 0.0f, 10.0f) >= 0.0f);
    run_for(0.5f, 0.0f);
    press();
    TEST_ASSERT_TRUE(core.ses.no_count);
    TEST_ASSERT_TRUE(run_until(SESSION_HOLD_TOP, 0.0f, 10.0f) >= 0.0f);
    TEST_ASSERT_EQUAL_UINT32(1u, core.ses.reps_done);   // no extra rep
    TEST_ASSERT_TRUE(run_until(SESSION_EXTEND, 0.0f, 10.0f) >= 0.0f);
    float top = session_robot_top(&core.ses);
    while (core.ses.theta_ref > top - 0.7f * (top - PROF_MIN)) {   // 70 % of the way down
        tick(0.0f);
    }
    press();
    TEST_ASSERT_FALSE(core.ses.no_count);
    TEST_ASSERT_TRUE(run_until(SESSION_HOLD_TOP, 0.0f, 10.0f) >= 0.0f);
    TEST_ASSERT_EQUAL_UINT32(2u, core.ses.reps_done);
    TEST_ASSERT_TRUE(run_until(SESSION_DONE, 0.0f, 60.0f) >= 0.0f);
    TEST_ASSERT_EQUAL_UINT32(3u, core.ses.reps_done);
    printf("RESULT C: early press -> no extra rep, text 'not counted again'; late press -> rep counted; 3 reps\n");
    finish();
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_A_triggered_waits_for_press);
    RUN_TEST(test_B_resistance_and_stop);
    RUN_TEST(test_B2_gentle_drag_no_event);
    RUN_TEST(test_C_turnaround_text);
    return UNITY_END();
}
