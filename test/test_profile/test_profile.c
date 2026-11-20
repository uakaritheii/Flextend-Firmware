// PC tests for lib/control/high_level/profile (patient range).
// Hard range 4.52-73.00 deg = the admittance clamp (log 2026-11-20); span = PROFILE_MIN_SPAN_RAD.
// Angles below are test inputs.

#include <math.h>
#include <unity.h>
#include "control_params.h"
#include "high_level/profile.h"

#define RAD(d) ((d) * CTRL_PI / 180.0f)
#define HARD_MIN RAD(4.52f)
#define HARD_MAX RAD(73.0f)

static profile_t p;

void setUp(void) { TEST_ASSERT_TRUE(profile_init(&p, HARD_MIN, HARD_MAX, PROFILE_MIN_SPAN_RAD)); }
void tearDown(void) {}

static void test_empty_not_ready(void)
{
    TEST_ASSERT_FALSE(profile_ready(&p));
    TEST_ASSERT_TRUE(profile_set_min(&p, RAD(10.0f)));
    TEST_ASSERT_FALSE(profile_ready(&p));
    TEST_ASSERT_TRUE(profile_set_max(&p, RAD(60.0f)));
    TEST_ASSERT_TRUE(profile_ready(&p));
    TEST_ASSERT_EQUAL_FLOAT(RAD(10.0f), p.theta_min);
    TEST_ASSERT_EQUAL_FLOAT(RAD(60.0f), p.theta_max);
}

static void test_outside_hard_range_refused(void)
{
    TEST_ASSERT_FALSE(profile_set_min(&p, RAD(4.0f)));
    TEST_ASSERT_FALSE(profile_set_max(&p, RAD(74.0f)));
    TEST_ASSERT_FALSE(profile_set_min(&p, NAN));
    TEST_ASSERT_FALSE(profile_set_max(&p, INFINITY));
    TEST_ASSERT_FALSE(p.has_min || p.has_max);
    TEST_ASSERT_TRUE(profile_set_min(&p, HARD_MIN));   // edges allowed
    TEST_ASSERT_TRUE(profile_set_max(&p, HARD_MAX));
}

static void test_span_and_crossing_refused(void)
{
    TEST_ASSERT_TRUE(profile_set_min(&p, RAD(30.0f)));
    TEST_ASSERT_FALSE(profile_set_max(&p, RAD(35.0f)));   // span 5 < 10
    TEST_ASSERT_FALSE(profile_set_max(&p, RAD(20.0f)));   // crossed
    TEST_ASSERT_TRUE(profile_set_max(&p, RAD(40.0f) + 1e-4f));
    TEST_ASSERT_FALSE(profile_set_min(&p, RAD(35.0f)));   // would shrink the span below 10
    TEST_ASSERT_EQUAL_FLOAT(RAD(30.0f), p.theta_min);     // unchanged after a refusal
    // one end alone must leave room inside the hard range
    profile_clear(&p);
    TEST_ASSERT_FALSE(profile_set_min(&p, RAD(70.0f)));
    TEST_ASSERT_FALSE(profile_set_max(&p, RAD(8.0f)));
}

static void test_bad_params_refuse_all(void)
{
    TEST_ASSERT_FALSE(profile_init(&p, HARD_MIN, HARD_MAX, 0.0f));
    TEST_ASSERT_FALSE(profile_set_min(&p, RAD(10.0f)));
    TEST_ASSERT_FALSE(profile_init(&p, HARD_MAX, HARD_MIN, PROFILE_MIN_SPAN_RAD));
    TEST_ASSERT_FALSE(profile_set_max(&p, RAD(60.0f)));
    TEST_ASSERT_FALSE(profile_init(&p, NAN, HARD_MAX, PROFILE_MIN_SPAN_RAD));
    TEST_ASSERT_FALSE(profile_ready(&p));
    TEST_ASSERT_FALSE(profile_init(NULL, HARD_MIN, HARD_MAX, PROFILE_MIN_SPAN_RAD));
    TEST_ASSERT_FALSE(profile_ready(NULL));
}

static void test_clear(void)
{
    TEST_ASSERT_TRUE(profile_set_min(&p, RAD(10.0f)));
    TEST_ASSERT_TRUE(profile_set_max(&p, RAD(60.0f)));
    profile_clear(&p);
    TEST_ASSERT_FALSE(profile_ready(&p));
    TEST_ASSERT_TRUE(profile_set_max(&p, RAD(50.0f)));   // still usable after clear
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_empty_not_ready);
    RUN_TEST(test_outside_hard_range_refused);
    RUN_TEST(test_span_and_crossing_refused);
    RUN_TEST(test_bad_params_refuse_all);
    RUN_TEST(test_clear);
    return UNITY_END();
}
