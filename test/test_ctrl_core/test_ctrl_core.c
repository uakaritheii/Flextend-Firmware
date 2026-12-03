// PC tests for lib/control/low_level/ctrl_core (step 5, 2026-11-25): the glue the board runs every tick.
// Values from control_params.h; profile and rod behaviour are test inputs.

#include <math.h>
#include <unity.h>
#include "control_params.h"
#include "ctrl_core.h"

#define RAD(d) ((d) * CTRL_PI / 180.0f)
#define DT (1.0f / LOOP_RATE_HZ)
#define TMIN RAD(20.0f)     // [test input] profile
#define TMAX RAD(50.0f)

static ctrl_core_t c;
static adm_params_t ap;

static void init_adm(float th0)
{
    ap = (adm_params_t){
        .k_n_rad = ADM_K_F_N_RAD, .wn_rad_s = ADM_WN_RAD_S, .zeta = ADM_ZETA,
        .theta_min_rad = TMIN, .theta_max_rad = TMAX, .dt_s = DT,
    };
    TEST_ASSERT_TRUE(adm_init(&c.adm, &ap, th0));
}

static void init_session(float th0)
{
    init_adm(th0);
    const session_params_t sp = {
        .theta_min_rad = TMIN, .theta_max_rad = TMAX, .omega_ref_rad_s = SESSION_OMEGA_REF_RAD_S,
        .reps = 3u, .hold_top_s = 0.5f, .hold_bottom_s = 0.2f, .press_s = SESSION_PRESS_MS / 1000.0f,
        .arrive_tol_rad = SESSION_ARRIVE_TOL_RAD, .dt_s = DT, .heat_rest = 20000.0f, .rep_heat_init = 1000.0f,
        .rep_heat_margin = SESSION_REP_HEAT_MARGIN, .aan_f = AAN_F, .aan_g = AAN_G,
        .aan_f_target_n = AAN_F_TARGET_N, .aan_a_min = AAN_A_MIN, .aan_a_init = AAN_A_INIT,
        .aan_on = false, .hold_press_max_s = AAN_HOLD_PRESS_MAX_S, .triggered = false,
        .turn_count_frac = SESSION_TURN_COUNT_FRAC, .resist_hold_s = RESIST_HOLD_S, .resist_max = RESIST_MAX_IN_A_ROW,
    };
    const resist_params_t rp = {
        .window_s = RESIST_WINDOW_S, .lag_rad = RESIST_LAG_RAD, .min_progress_rad = RESIST_MIN_PROGRESS_RAD,
        .keep_rad = RESIST_KEEP_RAD, .dt_s = DT,
    };
    TEST_ASSERT_TRUE(session_init(&c.ses, &sp, th0));
    TEST_ASSERT_TRUE(resist_init(&c.res, &rp));
}

static ctrl_core_result_t step(float f, bool rest, bool session, float meas, ctrl_core_out_t *o)
{
    const ctrl_core_in_t in = {
        .f_n = f, .touched = true, .rest = rest, .session = session,
        .meas_rad = meas, .heat = 0u, .deadband_n = F_DEADBAND_N,
    };
    return ctrl_core_step(&c, &in, o);
}

void setUp(void) {}
void tearDown(void) {}

static void test_admittance_press_moves_and_release_returns(void)
{
    init_adm(TMIN);
    ctrl_core_reset_history(&c);
    ctrl_core_out_t o;
    for (int i = 0; i < 3000; i++) {
        TEST_ASSERT_EQUAL_INT(CTRL_CORE_OK, step(F_DEADBAND_N + 0.5f, false, false, TMIN, &o));
    }
    // steady state th_ref + F_cmd/K = 20 deg + 0.5/1.57 rad (18.25 deg) [derived]
    TEST_ASSERT_FLOAT_WITHIN(RAD(0.2f), TMIN + 0.5f / ADM_K_F_N_RAD, o.theta_d);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, c.last_f_cmd);
    TEST_ASSERT_TRUE(c.last_pressed);
    for (int i = 0; i < 3000; i++) {
        step(0.0f, false, false, TMIN, &o);
    }
    TEST_ASSERT_FLOAT_WITHIN(RAD(0.05f), TMIN, o.theta_d);
    TEST_ASSERT_FALSE(c.last_pressed);
}

static void test_rest_blocks_force_but_press_is_seen(void)
{
    init_adm(TMIN);
    ctrl_core_reset_history(&c);
    ctrl_core_out_t o;
    for (int i = 0; i < 2000; i++) {
        TEST_ASSERT_EQUAL_INT(CTRL_CORE_OK, step(5.0f, true, false, TMIN, &o));
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, TMIN, o.theta_d);     // duty rest: no motion
    TEST_ASSERT_EQUAL_FLOAT(0.0f, c.last_f_cmd);
    TEST_ASSERT_TRUE(c.last_pressed);                       // press still recorded (session press timer)
}

static void test_resistance_hold_flag_and_stop_fault(void)
{
    init_session(TMIN);
    ctrl_core_reset_history(&c);
    ctrl_core_out_t o;
    float meas = TMIN;
    int holds = 0;
    ctrl_core_result_t r = CTRL_CORE_OK;
    // rod stuck at theta_min [test input]: the command runs away, so resistance fires, holds, retries, stops
    for (int i = 0; i < 60000 && r == CTRL_CORE_OK; i++) {
        r = step(0.0f, false, true, meas, &o);
        if (o.hold) {
            holds++;
            TEST_ASSERT_EQUAL_INT(SESSION_RESIST, c.ses.phase);
            TEST_ASSERT_FLOAT_WITHIN(1e-6f, meas, c.adm.theta_d);   // admittance restarted at the rod
        }
    }
    TEST_ASSERT_EQUAL_INT(CTRL_CORE_FAULT_RESIST, r);
    TEST_ASSERT_EQUAL_INT(SESSION_RESIST_STOP, c.ses.phase);
    TEST_ASSERT_EQUAL_INT((int)RESIST_MAX_IN_A_ROW - 1, holds);    // last event stops instead of holding
}

static void test_session_follows_reference_without_force(void)
{
    init_session(TMIN);
    ctrl_core_reset_history(&c);
    ctrl_core_out_t o;
    float meas = TMIN;
    float max_th = 0.0f;
    for (int i = 0; i < 20000; i++) {
        TEST_ASSERT_EQUAL_INT(CTRL_CORE_OK, step(0.0f, false, true, meas, &o));
        meas = o.theta_d;                                   // ideal rod [test input]
        if (o.theta_d > max_th) max_th = o.theta_d;
        TEST_ASSERT_TRUE(o.theta_d >= TMIN - 1e-5f && o.theta_d <= TMAX + 1e-5f);
    }
    TEST_ASSERT_TRUE(c.ses.reps_done >= 1u);
    TEST_ASSERT_FLOAT_WITHIN(SESSION_ARRIVE_TOL_RAD, TMAX, max_th);   // AAN off: robot reaches theta_max
}

// Review 2026-11-25: the two fault paths not reached above.
static void test_session_bad_gives_session_fault(void)
{
    init_adm(TMIN);
    session_params_t bad = { 0 };                       // all zero: rejected, phase stays BAD
    TEST_ASSERT_FALSE(session_init(&c.ses, &bad, TMIN));
    const resist_params_t rp = {
        .window_s = RESIST_WINDOW_S, .lag_rad = RESIST_LAG_RAD, .min_progress_rad = RESIST_MIN_PROGRESS_RAD,
        .keep_rad = RESIST_KEEP_RAD, .dt_s = DT,
    };
    TEST_ASSERT_TRUE(resist_init(&c.res, &rp));
    ctrl_core_reset_history(&c);
    ctrl_core_out_t o;
    TEST_ASSERT_EQUAL_INT(CTRL_CORE_FAULT_SESSION, step(0.0f, false, true, TMIN, &o));
    TEST_ASSERT_FALSE(o.hold);
}

static void test_admittance_fault_gives_adm_fault(void)
{
    init_adm(TMIN);
    ctrl_core_reset_history(&c);
    c.adm.fault = ADM_FAULT_NOT_FINITE;                 // e.g. a non-finite state inside the admittance
    ctrl_core_out_t o;
    TEST_ASSERT_EQUAL_INT(CTRL_CORE_FAULT_ADM, step(1.0f, false, false, TMIN, &o));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, TMIN, o.theta_d);  // output stays at the last good th_d
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_admittance_press_moves_and_release_returns);
    RUN_TEST(test_rest_blocks_force_but_press_is_seen);
    RUN_TEST(test_resistance_hold_flag_and_stop_fault);
    RUN_TEST(test_session_follows_reference_without_force);
    RUN_TEST(test_session_bad_gives_session_fault);
    RUN_TEST(test_admittance_fault_gives_adm_fault);
    return UNITY_END();
}
