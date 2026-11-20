// PC tests for lib/control/low_level/duty_guard (copy of C3's duty-cycle bucket).
// Bucket constants and fractions are the control_params.h values; drive patterns are test inputs.

#include <stdint.h>
#include <unity.h>
#include "control_params.h"
#include "duty_guard.h"

static duty_guard_t g;

// C3's bucket, copied line for line from actuator.c:262-273 (reference for the copy).
static uint32_t c3_heat;
static bool c3_update(uint32_t dt, bool driving)
{
    if (driving) {
        c3_heat += dt * 4;
    } else {
        c3_heat = c3_heat > dt ? c3_heat - dt : 0;
    }
    return c3_heat > (10000 * 4);   // true = OVERUSE
}

void setUp(void)
{
    duty_guard_init(&g, DUTY_FILL_PER_MS, DUTY_HEAT_MAX, DUTY_REST_FRAC, DUTY_RESUME_FRAC);
    c3_heat = 0;
}
void tearDown(void) {}

static void run(uint32_t ms, bool driving)
{
    for (uint32_t i = 0; i < ms; i++) {
        duty_guard_step(&g, 1u, driving);
    }
}

static void test_constants_match_c3(void)
{
    TEST_ASSERT_EQUAL_UINT32(4u, DUTY_FILL_PER_MS);
    TEST_ASSERT_EQUAL_UINT32(40000u, DUTY_HEAT_MAX);
    TEST_ASSERT_EQUAL_UINT32(20000u, g.rest_at);
    TEST_ASSERT_EQUAL_UINT32(8000u, g.resume_at);
    TEST_ASSERT_FALSE(g.resting);
}

static void test_heat_matches_c3_random(void)
{
    uint32_t s = 12345u;
    for (int i = 0; i < 200000; i++) {
        s = s * 1103515245u + 12345u;
        uint32_t dt = (s >> 16) % 3u;                 // 0, 1 or 2 ms between ticks
        bool driving = ((s >> 20) % 10u) < 3u;        // ~30 % on: heat climbs
        duty_guard_step(&g, dt, driving);
        c3_update(dt, driving);
        TEST_ASSERT_EQUAL_UINT32(c3_heat, g.heat);
    }
}

static void test_rest_at_half_and_hysteresis(void)
{
    run(4999u, true);                                 // 19996 units
    TEST_ASSERT_FALSE(g.resting);
    run(1u, true);                                    // 20000 = 50 %
    TEST_ASSERT_TRUE(g.resting);
    run(11999u, false);                               // 8001: still above 20 %
    TEST_ASSERT_TRUE(g.resting);
    run(1u, false);                                   // 8000 = 20 %
    TEST_ASSERT_FALSE(g.resting);
    run(1000u, true);                                 // 12000: between the two, not resting
    TEST_ASSERT_FALSE(g.resting);
}

static void test_bad_params_always_rest(void)
{
    duty_guard_init(&g, DUTY_FILL_PER_MS, DUTY_HEAT_MAX, 0.2f, 0.5f);   // crossed
    TEST_ASSERT_TRUE(duty_guard_step(&g, 1u, false));
    duty_guard_init(&g, 0u, DUTY_HEAT_MAX, 0.5f, 0.2f);                // fill 0
    TEST_ASSERT_TRUE(duty_guard_step(&g, 1u, false));
    duty_guard_init(&g, DUTY_FILL_PER_MS, DUTY_HEAT_MAX, 1.5f, 0.2f);   // > 1
    TEST_ASSERT_TRUE(duty_guard_step(&g, 1u, false));
    duty_guard_init(&g, DUTY_FILL_PER_MS, DUTY_HEAT_MAX, 0.0f / 0.0f, 0.2f);   // NaN
    for (int i = 0; i < 100; i++) {
        TEST_ASSERT_TRUE(duty_guard_step(&g, 1000u, false));
    }
}

static void test_saturates_not_wraps(void)
{
    duty_guard_step(&g, UINT32_MAX, true);
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, g.heat);
    duty_guard_step(&g, 5u, true);
    TEST_ASSERT_EQUAL_UINT32(UINT32_MAX, g.heat);
    TEST_ASSERT_TRUE(g.resting);
}

// Reserve: from the rest level, the worst-case return (DUTY_RETURN_ON_MS of nonstop driving, drain
// ignored) must stay below C3's fault level.
static void test_reserve_covers_worst_return(void)
{
    TEST_ASSERT_TRUE(g.rest_at + (uint32_t)DUTY_RETURN_ON_MS * DUTY_FILL_PER_MS < DUTY_HEAT_MAX);
    run(5000u, true);                                 // at the rest level
    TEST_ASSERT_TRUE(g.resting);
    run((uint32_t)DUTY_RETURN_ON_MS, true);
    TEST_ASSERT_TRUE(g.heat <= DUTY_HEAT_MAX);        // C3 faults only above DUTY_HEAT_MAX
}

// Back-to-back presses like log 261120-201132: on ~45 % of the time. Without a guard C3 faults;
// with the guard, resting starts first, and the rest (motor off) brings it back below 20 %.
static void test_back_to_back_presses_rest_before_c3_fault(void)
{
    uint32_t t_rest = 0, t_c3 = 0;
    for (uint32_t t = 1; t <= 300000u && (t_rest == 0u || t_c3 == 0u); t++) {
        bool driving = (t % 200u) < 90u;              // 45 % on, 200 ms cycle (test input)
        if (duty_guard_step(&g, 1u, driving) && t_rest == 0u) {
            t_rest = t;
        }
        if (c3_update(1u, driving) && t_c3 == 0u) {
            t_c3 = t;
        }
    }
    TEST_ASSERT_TRUE(t_rest > 0u && t_c3 > 0u);
    TEST_ASSERT_TRUE(t_rest < t_c3);

    // Now stop driving the moment resting starts (motor off): back below 20 % after <= 12 s.
    setUp();
    while (!duty_guard_step(&g, 1u, true)) {
    }
    TEST_ASSERT_EQUAL_UINT32(20000u, g.heat);
    run(11999u, false);
    TEST_ASSERT_TRUE(g.resting);
    run(1u, false);
    TEST_ASSERT_FALSE(g.resting);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_constants_match_c3);
    RUN_TEST(test_heat_matches_c3_random);
    RUN_TEST(test_rest_at_half_and_hysteresis);
    RUN_TEST(test_bad_params_always_rest);
    RUN_TEST(test_saturates_not_wraps);
    RUN_TEST(test_reserve_covers_worst_return);
    RUN_TEST(test_back_to_back_presses_rest_before_c3_fault);
    return UNITY_END();
}
