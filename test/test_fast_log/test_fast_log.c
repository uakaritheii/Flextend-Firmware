// PC tests for lib/control/low_level/fast_log (step 2.3, 2026-11-25).

#include <math.h>
#include <unity.h>
#include "fast_log.h"

void setUp(void) {}
void tearDown(void) {}

static void test_idle_until_armed(void)
{
    fast_log_arm(0);
    TEST_ASSERT_FALSE(fast_log_armed());
    fast_log_push(100, 10.0f, 10.0f, 0.5f);
    TEST_ASSERT_EQUAL_UINT32(0, fast_log_count());
}

static void test_captures_n_then_stops(void)
{
    TEST_ASSERT_EQUAL_UINT32(5, fast_log_arm(5));
    for (int i = 0; i < 10; i++) {
        fast_log_push((uint16_t)(1000 + i), 10.0f + 0.01f * (float)i, 12.0f, i % 2 ? 0.55f : -0.49f);
    }
    TEST_ASSERT_FALSE(fast_log_armed());
    TEST_ASSERT_EQUAL_UINT32(5, fast_log_count());
    fast_log_rec_t r;
    TEST_ASSERT_TRUE(fast_log_get(4, &r));
    TEST_ASSERT_EQUAL_UINT16(1004, r.pot_raw);
    TEST_ASSERT_EQUAL_INT16(1004, r.x_10um);        // 10.04 mm
    TEST_ASSERT_EQUAL_INT16(1200, r.xr_10um);
    TEST_ASSERT_EQUAL_INT16(-490, r.duty_milli);
    TEST_ASSERT_TRUE(fast_log_get(1, &r));
    TEST_ASSERT_EQUAL_INT16(550, r.duty_milli);
    TEST_ASSERT_FALSE(fast_log_get(5, &r));         // past the end
    TEST_ASSERT_FALSE(fast_log_get(0, NULL));
}

static void test_arm_clamps_to_capacity_and_rearm_restarts(void)
{
    uint32_t cap = fast_log_capacity();
    TEST_ASSERT_EQUAL_UINT32(cap, fast_log_arm(cap + 1000u));
    for (uint32_t i = 0; i < cap + 10u; i++) {
        fast_log_push(1, 1.0f, 1.0f, 0.0f);
    }
    TEST_ASSERT_EQUAL_UINT32(cap, fast_log_count());
    fast_log_arm(3);
    TEST_ASSERT_EQUAL_UINT32(0, fast_log_count());
    TEST_ASSERT_TRUE(fast_log_armed());
}

static void test_conversions_saturate(void)
{
    TEST_ASSERT_EQUAL_INT16(INT16_MIN, fast_log_10um(NAN));
    TEST_ASSERT_EQUAL_INT16(INT16_MAX, fast_log_10um(1000.0f));
    TEST_ASSERT_EQUAL_INT16(-32767, fast_log_10um(-1000.0f));
    TEST_ASSERT_EQUAL_INT16(2461, fast_log_10um(24.61f));
    fast_log_arm(2);
    fast_log_push(0, 0.0f, 0.0f, 5.0f);             // u clamped to 1
    fast_log_push(0, 0.0f, 0.0f, NAN);              // NaN u logged as 0
    fast_log_rec_t r;
    fast_log_get(0, &r);
    TEST_ASSERT_EQUAL_INT16(1000, r.duty_milli);
    fast_log_get(1, &r);
    TEST_ASSERT_EQUAL_INT16(0, r.duty_milli);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_idle_until_armed);
    RUN_TEST(test_captures_n_then_stops);
    RUN_TEST(test_arm_clamps_to_capacity_and_rearm_restarts);
    RUN_TEST(test_conversions_saturate);
    return UNITY_END();
}
