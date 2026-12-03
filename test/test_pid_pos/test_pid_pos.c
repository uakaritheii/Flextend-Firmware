// PC tests for lib/control/low_level/pid_pos. Values are test inputs (the sim's check run).

#include <math.h>
#include <unity.h>
#include "pid_pos.h"

static pid_pos_params_t prm;
static pid_pos_t st;

void setUp(void)
{
    // test inputs, same as sims/sc44b_low_level_pid.py CHECK_VALUES
    prm.x_min_mm = 3.892f;
    prm.x_max_mm = 24.675f;
    prm.kp = 0.5f;
    prm.ki = 0.5f;
    prm.deadband_mm = 0.3f;
    prm.u_max = 0.6f;
    prm.u_start = 0.0f;             // compensation off for the PI tests; its own tests set 0.49
    prm.u_start_ext = 0.0f;         // same as u_start unless a test sets it (0.55, test B)
    prm.rate_max_mm_s = 1.0e6f;     // no ramp, so the PI tests see the target at once; ramp tests set 1.72
    prm.pot_min_mm = 3.33f;         // same as POT_FAULT_MIN/MAX_MM (C3's limits -+ 2.5 mm)
    prm.pot_max_mm = 27.66f;
    prm.dt_s = 0.001f;
}

void tearDown(void) {}

#define RATE_REAL 1.7128f           // derived, same as SAFE_X_RATE_MAX_MM_S

// --- start-up ---
static void test_init_holds_current_position(void)
{
    TEST_ASSERT_TRUE(pid_pos_init(&st, &prm, 12.0f));
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_pos_step(&st, NAN, 12.0f));     // motor off at start
    TEST_ASSERT_EQUAL_FLOAT(12.0f, st.x_c);
    TEST_ASSERT_EQUAL_INT(PID_POS_OK, st.fault);
}

static void test_init_outside_limits_targets_limit(void)
{
    TEST_ASSERT_TRUE(pid_pos_init(&st, &prm, 3.5f));                // below x_min, inside the pot window
    TEST_ASSERT_EQUAL_FLOAT(prm.x_min_mm, st.x_c);
}

static void test_init_rejects_bad_position(void)
{
    TEST_ASSERT_FALSE(pid_pos_init(&st, &prm, NAN));
    TEST_ASSERT_EQUAL_INT(PID_POS_FAULT_POT, st.fault);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_pos_step(&st, 20.0f, 10.0f));   // latched
    TEST_ASSERT_FALSE(pid_pos_init(&st, &prm, -0.5f));
    TEST_ASSERT_FALSE(pid_pos_init(&st, &prm, 50.5f));
}

// --- dead-band ---
static void test_deadband_exact_zero_and_frozen_integrator(void)
{
    pid_pos_init(&st, &prm, 10.0f);
    for (int i = 0; i < 500; i++) {
        TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_pos_step(&st, 10.2f, 10.0f));   // e = 0.2 < 0.3
    }
    TEST_ASSERT_EQUAL_FLOAT(0.0f, st.integ);
}

// --- PI and clamps ---
static void test_p_term_sign(void)
{
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f, pid_pos_step(&st, 11.0f, 10.0f));    // kp e, extend
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.5f, pid_pos_step(&st, 9.0f, 10.0f));    // retract
}

static void test_i_term(void)
{
    pid_pos_init(&st, &prm, 10.0f);
    pid_pos_step(&st, 10.5f, 10.0f);                                // e = 0.5: integ = 0.5 * dt
    float u = pid_pos_step(&st, 10.5f, 10.0f);                      // u = kp e + ki (0.5 dt)
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.5f * 0.5f + 0.5f * 0.5f * 0.001f, u);
    TEST_ASSERT_FLOAT_WITHIN(1e-7f, 2.0f * 0.5f * 0.001f, st.integ);
}

static void test_output_clamp(void)
{
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.6f, pid_pos_step(&st, 20.0f, 10.0f));
    pid_pos_init(&st, &prm, 15.0f);
    TEST_ASSERT_EQUAL_FLOAT(-0.6f, pid_pos_step(&st, 5.0f, 15.0f));
}

static void test_anti_windup_while_clamped(void)
{
    pid_pos_init(&st, &prm, 10.0f);
    for (int i = 0; i < 200; i++) {
        pid_pos_step(&st, 20.0f, 10.0f);                            // e = 10 -> clamped every step
    }
    TEST_ASSERT_EQUAL_FLOAT(0.0f, st.integ);
}

// --- target limits ---
static void test_target_limits(void)
{
    pid_pos_init(&st, &prm, 10.0f);
    pid_pos_step(&st, 60.0f, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(prm.x_max_mm, st.x_c);
    pid_pos_step(&st, -10.0f, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(prm.x_min_mm, st.x_c);
    pid_pos_step(&st, INFINITY, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(prm.x_max_mm, st.x_c);
}

static void test_nan_target_keeps_last(void)
{
    pid_pos_init(&st, &prm, 10.0f);
    pid_pos_step(&st, 15.0f, 10.0f);
    pid_pos_step(&st, NAN, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(15.0f, st.x_c);
}

// --- speed limit (ramp) ---
static void test_ramp_moves_at_most_rate(void)
{
    prm.rate_max_mm_s = RATE_REAL;
    pid_pos_init(&st, &prm, 10.0f);
    float prev = st.x_r;
    for (int i = 0; i < 2000; i++) {
        pid_pos_step(&st, 20.0f, 10.0f);
        TEST_ASSERT_TRUE(st.x_r - prev <= RATE_REAL * 0.001f + 1e-6f);
        prev = st.x_r;
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 10.0f + 2.0f * RATE_REAL, st.x_r);   // 2 s at the limit
    TEST_ASSERT_EQUAL_FLOAT(20.0f, st.x_c);
}

static void test_ramp_stops_at_target(void)
{
    prm.rate_max_mm_s = RATE_REAL;
    pid_pos_init(&st, &prm, 10.0f);
    for (int i = 0; i < 1000; i++) pid_pos_step(&st, 11.0f, 10.0f);     // 0.58 s is enough for 1 mm
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 11.0f, st.x_r);
    for (int i = 0; i < 1500; i++) pid_pos_step(&st, 9.0f, 10.0f);      // and back down (2 mm)
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 9.0f, st.x_r);
}

static void test_ramp_starts_at_rod_outside_limits(void)
{
    prm.rate_max_mm_s = RATE_REAL;
    TEST_ASSERT_TRUE(pid_pos_init(&st, &prm, 3.5f));                     // below x_min, inside the pot window
    TEST_ASSERT_EQUAL_FLOAT(3.5f, st.x_r);                               // no jump
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_pos_step(&st, NAN, 3.5f));         // first step: nothing moves
    for (int i = 0; i < 100; i++) pid_pos_step(&st, NAN, 3.5f);
    TEST_ASSERT_TRUE(st.x_r > 3.5f && st.x_r < 3.5f + 0.11f * RATE_REAL); // creeping inward
}

// --- pot fault ---
static void test_pot_fault_latches(void)
{
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_TRUE(pid_pos_step(&st, 15.0f, 10.0f) != 0.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_pos_step(&st, 15.0f, 0.97f));  // raw 0 (wiper to GND) = 0.97 mm
    TEST_ASSERT_EQUAL_INT(PID_POS_FAULT_POT, st.fault);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_pos_step(&st, 15.0f, 10.0f));  // latched
    pid_pos_init(&st, &prm, 10.0f);
    pid_pos_step(&st, 15.0f, 52.1f);                                 // raw 4095 (wiper to VCC)
    TEST_ASSERT_EQUAL_INT(PID_POS_FAULT_POT, st.fault);
    pid_pos_init(&st, &prm, 10.0f);
    pid_pos_step(&st, 15.0f, NAN);
    TEST_ASSERT_EQUAL_INT(PID_POS_FAULT_POT, st.fault);
}

static void test_pot_fault_window_edges(void)
{
    TEST_ASSERT_TRUE(pid_pos_init(&st, &prm, 3.33f));               // edges inside
    TEST_ASSERT_TRUE(pid_pos_init(&st, &prm, 27.66f));
    TEST_ASSERT_FALSE(pid_pos_init(&st, &prm, 3.32f));              // just outside
    TEST_ASSERT_EQUAL_INT(PID_POS_FAULT_POT, st.fault);
    TEST_ASSERT_FALSE(pid_pos_init(&st, &prm, 27.67f));
    TEST_ASSERT_FALSE(pid_pos_init(&st, &prm, 0.97f));              // raw 0 at start: refused
    pid_pos_init(&st, &prm, 10.0f);
    pid_pos_step(&st, 10.0f, 3.32f);
    TEST_ASSERT_EQUAL_INT(PID_POS_FAULT_POT, st.fault);
}

static void test_min_duty_compensation(void)
{
    prm.u_start = 0.49f;
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_pos_step(&st, 10.2f, 10.0f));   // inside dead-band: still 0
    pid_pos_init(&st, &prm, 10.0f);
    float u = pid_pos_step(&st, 10.4f, 10.0f);                        // just outside: small PI output
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.49f + 0.2f / 0.6f * 0.11f, u);  // PI 0.5*0.4 = 0.2 -> 0.5267
    pid_pos_init(&st, &prm, 10.0f);
    u = pid_pos_step(&st, 9.6f, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -(0.49f + 0.2f / 0.6f * 0.11f), u);  // same, retracting
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.6f, pid_pos_step(&st, 20.0f, 10.0f));   // saturated: exactly u_max
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, -0.6f, pid_pos_step(&st, 4.0f, 10.0f));
}

static void test_min_duty_per_direction(void)
{
    // 2026-11-25: extend starts at 0.55, retract at 0.49 (test B)
    prm.u_start = 0.49f;
    prm.u_start_ext = 0.55f;
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, pid_pos_step(&st, 10.2f, 10.0f));                     // dead-band still 0
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.55f + 0.2f / 0.6f * 0.05f, pid_pos_step(&st, 10.4f, 10.0f));    // out: 0.5667
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, -(0.49f + 0.2f / 0.6f * 0.11f), pid_pos_step(&st, 9.6f, 10.0f));  // in: 0.49 map
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.6f, pid_pos_step(&st, 20.0f, 10.0f));             // saturated: u_max
    prm.u_start_ext = 0.6f;                                                             // >= u_max: back to 0.49
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.49f + 0.2f / 0.6f * 0.11f, pid_pos_step(&st, 10.4f, 10.0f));
    prm.u_start_ext = -0.1f;                                                            // < 0: back to 0.49
    pid_pos_init(&st, &prm, 10.0f);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.49f + 0.2f / 0.6f * 0.11f, pid_pos_step(&st, 10.4f, 10.0f));
}

static void test_min_duty_bad_u_start_is_off(void)
{
    prm.u_start = 0.7f;                                               // >= u_max: ignored
    pid_pos_init(&st, &prm, 10.0f);
    float u = pid_pos_step(&st, 10.4f, 10.0f);
    TEST_ASSERT_TRUE(u > 0.0f && u < 0.3f);
    prm.u_start = -0.1f;                                              // < 0: ignored
    pid_pos_init(&st, &prm, 10.0f);
    u = pid_pos_step(&st, 10.4f, 10.0f);
    TEST_ASSERT_TRUE(u > 0.0f && u < 0.3f);
}

static void test_output_never_exceeds_u_max_random(void)
{
    pid_pos_init(&st, &prm, 10.0f);
    unsigned s = 12345u;
    for (int i = 0; i < 20000; i++) {
        s = s * 1103515245u + 12345u;
        float cmd = (float)(s % 3000u) / 100.0f - 5.0f;            // -5 .. 25 mm
        float x = 10.0f + (float)((s >> 8) % 100u) / 100.0f;
        TEST_ASSERT_TRUE(fabsf(pid_pos_step(&st, cmd, x)) <= prm.u_max);
    }
    prm.u_start = 0.49f;                                            // and with the compensation on
    pid_pos_init(&st, &prm, 10.0f);
    for (int i = 0; i < 20000; i++) {
        s = s * 1103515245u + 12345u;
        float cmd = (float)(s % 3000u) / 100.0f - 5.0f;
        float x = 10.0f + (float)((s >> 8) % 100u) / 100.0f;
        float u = pid_pos_step(&st, cmd, x);
        TEST_ASSERT_TRUE(fabsf(u) <= prm.u_max + 1e-6f);
        TEST_ASSERT_TRUE(u == 0.0f || fabsf(u) >= prm.u_start - 1e-6f);
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_holds_current_position);
    RUN_TEST(test_init_outside_limits_targets_limit);
    RUN_TEST(test_init_rejects_bad_position);
    RUN_TEST(test_deadband_exact_zero_and_frozen_integrator);
    RUN_TEST(test_p_term_sign);
    RUN_TEST(test_i_term);
    RUN_TEST(test_output_clamp);
    RUN_TEST(test_anti_windup_while_clamped);
    RUN_TEST(test_target_limits);
    RUN_TEST(test_nan_target_keeps_last);
    RUN_TEST(test_ramp_moves_at_most_rate);
    RUN_TEST(test_ramp_stops_at_target);
    RUN_TEST(test_ramp_starts_at_rod_outside_limits);
    RUN_TEST(test_pot_fault_latches);
    RUN_TEST(test_pot_fault_window_edges);
    RUN_TEST(test_min_duty_compensation);
    RUN_TEST(test_min_duty_per_direction);
    RUN_TEST(test_min_duty_bad_u_start_is_off);
    RUN_TEST(test_output_never_exceeds_u_max_random);
    return UNITY_END();
}
