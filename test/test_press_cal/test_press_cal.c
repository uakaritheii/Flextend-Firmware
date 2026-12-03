// PC tests for lib/control/high_level/press_cal (step 3, 2026-11-25). Values from control_params.h.
// Press shapes are test inputs, sampled at the load cell's 10 readings/s.

#include <math.h>
#include <unity.h>
#include "control_params.h"
#include "high_level/press_cal.h"

static const press_cal_params_t prm = {
    .f_min_n = PRESS_CAL_F_MIN_N,
    .f_max_n = PRESS_CAL_F_MAX_N,
    .plateau_frac = PRESS_CAL_PLATEAU_FRAC,
    .min_samples = PRESS_CAL_MIN_SAMPLES,
};
static press_cal_t c;

void setUp(void) { press_cal_start(&c, &prm); }
void tearDown(void) {}

static void feed(const float *v, int n)
{
    for (int i = 0; i < n; i++) {
        press_cal_add(&c, v[i]);
    }
}

static void test_normal_press_gives_plateau_median(void)
{
    // rest, rise, ~6 N plateau for 1 s, release, rest (like a board press)
    const float v[] = { 0.0f, 0.1f, 2.0f, 4.5f, 5.8f, 6.1f, 6.0f, 5.9f, 6.2f, 6.0f, 6.1f, 5.9f, 6.0f, 3.0f, 0.5f, 0.0f, 0.0f };
    feed(v, (int)(sizeof v / sizeof v[0]));
    float f = 0.0f;
    TEST_ASSERT_EQUAL_INT(PRESS_CAL_OK, press_cal_result(&c, &f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 6.0f, f);           // rise and release ignored
}

static void test_light_press_ok_and_k_positive(void)
{
    const float v[] = { 0.0f, 1.2f, 1.5f, 1.6f, 1.5f, 1.4f, 0.2f };
    feed(v, 7);
    float f = 0.0f;
    TEST_ASSERT_EQUAL_INT(PRESS_CAL_OK, press_cal_result(&c, &f));
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 1.5f, f);
    TEST_ASSERT_TRUE(f - F_DEADBAND_N > 0.0f);           // K = (F_full - dead-band)/range > 0
}

static void test_no_press_refused(void)
{
    const float v[] = { 0.0f, 0.1f, 0.3f, 0.2f, 0.0f };   // idle noise / drift only
    feed(v, 5);
    float f = -1.0f;
    TEST_ASSERT_EQUAL_INT(PRESS_CAL_NO_PRESS, press_cal_result(&c, &f));
    TEST_ASSERT_EQUAL_FLOAT(-1.0f, f);                    // untouched on refusal
}

static void test_tap_too_short_refused(void)
{
    const float v[] = { 0.0f, 0.0f, 5.0f, 0.3f, 0.0f, 0.0f };   // one sample above half peak
    feed(v, 6);
    float f;
    TEST_ASSERT_EQUAL_INT(PRESS_CAL_TOO_SHORT, press_cal_result(&c, &f));
}

static void test_too_hard_refused(void)
{
    const float v[] = { 0.0f, 15.0f, 16.0f, 17.0f, 16.5f, 0.0f };   // board saw 17 N presses
    feed(v, 6);
    float f;
    TEST_ASSERT_EQUAL_INT(PRESS_CAL_TOO_HARD, press_cal_result(&c, &f));
}

static void test_bad_inputs(void)
{
    float f;
    TEST_ASSERT_EQUAL_INT(PRESS_CAL_BAD, press_cal_result(&c, &f));   // no samples
    press_cal_add(&c, 5.0f);
    press_cal_add(&c, NAN);
    press_cal_add(&c, 5.0f);
    TEST_ASSERT_EQUAL_INT(PRESS_CAL_BAD, press_cal_result(&c, &f));   // NaN spoils it
    press_cal_params_t bad = prm;
    bad.plateau_frac = 1.0f;
    press_cal_start(&c, &bad);
    press_cal_add(&c, 5.0f);
    TEST_ASSERT_EQUAL_INT(PRESS_CAL_BAD, press_cal_result(&c, &f));
    bad = prm;
    bad.f_min_n = bad.f_max_n;
    press_cal_start(&c, &bad);
    press_cal_add(&c, 5.0f);
    TEST_ASSERT_EQUAL_INT(PRESS_CAL_BAD, press_cal_result(&c, &f));
    TEST_ASSERT_EQUAL_INT(PRESS_CAL_BAD, press_cal_result(NULL, &f));
}

static void test_buffer_full_keeps_first_samples(void)
{
    for (int i = 0; i < 200; i++) {
        press_cal_add(&c, i < 64 ? 4.0f : 100.0f);      // samples past 64 ignored
    }
    float f;
    TEST_ASSERT_EQUAL_INT(PRESS_CAL_OK, press_cal_result(&c, &f));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 4.0f, f);
}

static void test_limits_from_header(void)
{
    TEST_ASSERT_TRUE(PRESS_CAL_F_MIN_N > F_DEADBAND_N);
    TEST_ASSERT_TRUE(PRESS_CAL_F_MAX_N < SAFE_F_MAX_N);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_normal_press_gives_plateau_median);
    RUN_TEST(test_light_press_ok_and_k_positive);
    RUN_TEST(test_no_press_refused);
    RUN_TEST(test_tap_too_short_refused);
    RUN_TEST(test_too_hard_refused);
    RUN_TEST(test_bad_inputs);
    RUN_TEST(test_buffer_full_keeps_first_samples);
    RUN_TEST(test_limits_from_header);
    return UNITY_END();
}
