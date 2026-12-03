// PC tests for lib/control/mid_level/force_in (pure parts; the board wrappers are board only).
// Values from control_params.h: cutoff 26.7 N, dead-band 0.5 N, full flexion 2.5 N (Helen 2026-11-20),
// FSR touch threshold 1000 raw.

#include <math.h>
#include <stddef.h>
#include <unity.h>
#include "control_params.h"
#include "mid_level/force_in.h"

static const force_in_params_t prm = { .cutoff_n = SAFE_F_MAX_N };

void setUp(void) {}
void tearDown(void) {}

// ---- force_in_check (raw load-cell F) ----

static void test_normal_and_hard_presses_ok(void)
{
    TEST_ASSERT_EQUAL_INT(FORCE_IN_OK, force_in_check(0.0f, false, &prm));     // empty disc
    TEST_ASSERT_EQUAL_INT(FORCE_IN_OK, force_in_check(2.3f, false, &prm));     // hand resting (test A mean)
    TEST_ASSERT_EQUAL_INT(FORCE_IN_OK, force_in_check(5.95f, false, &prm));    // normal press
    TEST_ASSERT_EQUAL_INT(FORCE_IN_OK, force_in_check(13.34f, false, &prm));   // hardest logged press
    TEST_ASSERT_EQUAL_INT(FORCE_IN_OK, force_in_check(SAFE_F_MAX_N, false, &prm));  // at the cutoff: ok
}

static void test_negative_is_not_a_fault(void)
{
    // hand lifted after a tare with the hand on (test A run 2: -2.77 N). Loosened, Helen OK 2026-11-20.
    TEST_ASSERT_EQUAL_INT(FORCE_IN_OK, force_in_check(-2.77f, false, &prm));
    TEST_ASSERT_EQUAL_INT(FORCE_IN_OK, force_in_check(-100.0f, false, &prm));
}

static void test_not_finite_faults(void)
{
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_NOT_FINITE, force_in_check(NAN, false, &prm));
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_NOT_FINITE, force_in_check(INFINITY, false, &prm));
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_NOT_FINITE, force_in_check(-INFINITY, false, &prm));
}

static void test_saturated_faults_even_with_small_reading(void)
{
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_SATURATED, force_in_check(0.5f, true, &prm));
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_SATURATED, force_in_check(-1.0f, true, &prm));
}

static void test_cutoff(void)
{
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_CUTOFF, force_in_check(SAFE_F_MAX_N + 0.01f, false, &prm));
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_CUTOFF, force_in_check(300.0f, false, &prm));
}

static void test_first_failing_check_wins(void)
{
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_NOT_FINITE, force_in_check(NAN, true, &prm));
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_SATURATED, force_in_check(90.0f, true, &prm));
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_BAD_PARAMS, force_in_check(NAN, true, NULL));
}

static void test_bad_params_fault(void)
{
    const force_in_params_t zero = { .cutoff_n = 0.0f };
    const force_in_params_t nan_cut = { .cutoff_n = NAN };
    const force_in_params_t neg = { .cutoff_n = -1.0f };
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_BAD_PARAMS, force_in_check(1.0f, false, NULL));
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_BAD_PARAMS, force_in_check(1.0f, false, &zero));
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_BAD_PARAMS, force_in_check(1.0f, false, &nan_cut));
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_BAD_PARAMS, force_in_check(1.0f, false, &neg));
}

// ---- force_in_shape ----

static void test_shape_deadband(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, force_in_shape(0.0f, true, F_DEADBAND_N));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, force_in_shape(0.9f * F_DEADBAND_N, true, F_DEADBAND_N));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, force_in_shape(F_DEADBAND_N, true, F_DEADBAND_N));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, F_FULL_N - F_DEADBAND_N, force_in_shape(F_FULL_N, true, F_DEADBAND_N));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 9.34f, force_in_shape(13.34f, true, 4.0f));        // any dead-band value
}

static void test_shape_negative_is_zero(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, force_in_shape(-2.77f, true, F_DEADBAND_N));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, force_in_shape(-0.01f, true, 0.0f));
}

static void test_shape_no_touch_is_zero(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, force_in_shape(5.95f, false, F_DEADBAND_N));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, force_in_shape(20.0f, false, F_DEADBAND_N));
}

static void test_shape_bad_inputs_give_zero(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, force_in_shape(NAN, true, F_DEADBAND_N));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, force_in_shape(INFINITY, true, F_DEADBAND_N));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, force_in_shape(5.95f, true, NAN));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, force_in_shape(5.95f, true, -1.0f));
}

static void test_k_gives_full_range_at_normal_press(void)
{
    // steady state of the admittance: th - th_ref = F_cmd / K  ->  73 deg at a normal press
    float th = force_in_shape(F_FULL_N, true, F_DEADBAND_N) / ADM_K_F_N_RAD;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, ADM_THETA_RANGE_RAD, th);
}

// ---- force_in_touched ----

// ---- force_in_idle_ok (start check, 2026-11-25) ----

static void test_idle_ok_inside_limit(void)
{
    TEST_ASSERT_TRUE(force_in_idle_ok(0.0f, F_IDLE_MAX_N));        // fresh tare
    TEST_ASSERT_TRUE(force_in_idle_ok(0.024f, F_IDLE_MAX_N));      // test A drift
    TEST_ASSERT_TRUE(force_in_idle_ok(-0.08f, F_IDLE_MAX_N));      // lowest idle in logs 210559/214845
    TEST_ASSERT_TRUE(force_in_idle_ok(0.249f, F_IDLE_MAX_N));
}

static void test_idle_refused_drift_hand_and_bad(void)
{
    TEST_ASSERT_FALSE(force_in_idle_ok(F_IDLE_MAX_N, F_IDLE_MAX_N));   // at the limit: refused
    TEST_ASSERT_FALSE(force_in_idle_ok(0.46f, F_IDLE_MAX_N));          // highest idle in the logs (drift)
    TEST_ASSERT_FALSE(force_in_idle_ok(2.3f, F_IDLE_MAX_N));           // hand resting (test A mean)
    TEST_ASSERT_FALSE(force_in_idle_ok(-0.3f, F_IDLE_MAX_N));          // tared with a load on, then lifted
    TEST_ASSERT_FALSE(force_in_idle_ok(NAN, F_IDLE_MAX_N));
    TEST_ASSERT_FALSE(force_in_idle_ok(INFINITY, F_IDLE_MAX_N));
    TEST_ASSERT_FALSE(force_in_idle_ok(0.0f, 0.0f));                   // bad limit
    TEST_ASSERT_FALSE(force_in_idle_ok(0.0f, -1.0f));
    TEST_ASSERT_FALSE(force_in_idle_ok(0.0f, NAN));
    TEST_ASSERT_TRUE(F_IDLE_MAX_N < F_DEADBAND_N);                     // idle limit below where motion starts
}

static void test_touch_threshold(void)
{
    TEST_ASSERT_FALSE(force_in_touched(0, FSR_TOUCH_RAW));
    TEST_ASSERT_FALSE(force_in_touched(18, FSR_TOUCH_RAW));      // untouched max (test A)
    TEST_ASSERT_FALSE(force_in_touched(FSR_TOUCH_RAW, FSR_TOUCH_RAW));
    TEST_ASSERT_TRUE(force_in_touched(FSR_TOUCH_RAW + 1, FSR_TOUCH_RAW));
    TEST_ASSERT_TRUE(force_in_touched(3004, FSR_TOUCH_RAW));     // touched min (test A)
}

// ---- stale ----

static void test_stale_normal_updates_ok(void)
{
    // load cell: +1 sample every ~100 ms = every 100 loop ticks; slowest seen ~10/s
    force_in_stale_t s;
    uint32_t count = 0;
    force_in_stale_init(&s, count);
    for (int i = 1; i <= 5000; i++) {
        if (i % 100 == 0) {
            count += 1;
        }
        TEST_ASSERT_EQUAL_INT(FORCE_IN_OK, force_in_stale_step(&s, count, 200));
    }
}

static void test_stale_frozen_faults_at_limit(void)
{
    force_in_stale_t s;
    force_in_stale_init(&s, 1234);
    for (int i = 1; i < 200; i++) {
        TEST_ASSERT_EQUAL_INT(FORCE_IN_OK, force_in_stale_step(&s, 1234, 200));
    }
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_STALE, force_in_stale_step(&s, 1234, 200));  // 200th tick
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_STALE, force_in_stale_step(&s, 1234, 200));
}

static void test_stale_counter_wrap_is_a_change(void)
{
    force_in_stale_t s;
    force_in_stale_init(&s, 0xFFFFFFFFu);
    TEST_ASSERT_EQUAL_INT(FORCE_IN_OK, force_in_stale_step(&s, 0x00000000u, 200));
    TEST_ASSERT_EQUAL_UINT32(0u, s.ticks_same);
}

static void test_stale_bad_params(void)
{
    force_in_stale_t s;
    force_in_stale_init(&s, 0);
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_BAD_PARAMS, force_in_stale_step(&s, 0, 0));
    TEST_ASSERT_EQUAL_INT(FORCE_IN_FAULT_BAD_PARAMS, force_in_stale_step(NULL, 0, 200));
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_normal_and_hard_presses_ok);
    RUN_TEST(test_negative_is_not_a_fault);
    RUN_TEST(test_not_finite_faults);
    RUN_TEST(test_saturated_faults_even_with_small_reading);
    RUN_TEST(test_cutoff);
    RUN_TEST(test_first_failing_check_wins);
    RUN_TEST(test_bad_params_fault);
    RUN_TEST(test_shape_deadband);
    RUN_TEST(test_shape_negative_is_zero);
    RUN_TEST(test_shape_no_touch_is_zero);
    RUN_TEST(test_shape_bad_inputs_give_zero);
    RUN_TEST(test_k_gives_full_range_at_normal_press);
    RUN_TEST(test_idle_ok_inside_limit);
    RUN_TEST(test_idle_refused_drift_hand_and_bad);
    RUN_TEST(test_touch_threshold);
    RUN_TEST(test_stale_normal_updates_ok);
    RUN_TEST(test_stale_frozen_faults_at_limit);
    RUN_TEST(test_stale_counter_wrap_is_a_change);
    RUN_TEST(test_stale_bad_params);
    return UNITY_END();
}
