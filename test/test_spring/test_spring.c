// PC tests for lib/control/high_level/spring (progressive spring, 2026-12-02). Values from control_params.h
// section 11. Range 20-70 deg and the 5 N calibration press are test inputs (same as sim sc47).

#include <math.h>
#include <unity.h>
#include "control_params.h"
#include "high_level/spring.h"

#define DEG(d) ((d) * CTRL_PI / 180.0f)
#define TH_MIN DEG(20.0f)       // test input
#define TH_MAX DEG(70.0f)       // test input
#define F_CAL  5.0f             // test input: calibration press (N)
#define DT     (1.0f / LOOP_RATE_HZ)

static spring_params_t prm;
static spring_t s;

void setUp(void)
{
    prm = (spring_params_t){
        .theta_min_rad = TH_MIN,
        .theta_max_rad = TH_MAX,
        .f_start_n = SPRING_F_START_FRAC * F_CAL,
        .step = SPRING_STEP,
        .f_min_n = PRESS_CAL_F_MIN_N,
        .f_max_n = PRESS_CAL_F_MAX_N,
        .deadband_n = F_DEADBAND_N,
        .level_min = SPRING_LEVEL_MIN,
        .level_max = SPRING_LEVEL_MAX,
        .reps_per_set = SPRING_REPS_PER_SET,
        .up_reps = SPRING_UP_REPS,
        .down_reps = SPRING_DOWN_REPS,
        .sets = SPRING_SETS,
        .start_frac = SPRING_START_FRAC,
        .rearm_frac = SPRING_REARM_FRAC,
        .reach_frac = SPRING_REACH_FRAC,
        .set_rest_s = SPRING_SET_REST_S,
        .arrive_tol_rad = SESSION_ARRIVE_TOL_RAD,
        .dt_s = DT,
    };
}
void tearDown(void) {}

static float at(float frac) { return TH_MIN + frac * (TH_MAX - TH_MIN); }

// Rod target from min up to peak and back, in a few ticks per point. Returns OR of the events.
static uint32_t try_to(float peak, bool rest_mid)
{
    const float up[] = { 0.0f, 0.15f, 0.25f, 0.5f };
    uint32_t ev = 0u;
    for (unsigned i = 0; i < 4; i++) {
        ev |= spring_step(&s, at(fminf(up[i], peak)), false);
    }
    ev |= spring_step(&s, at(peak), rest_mid);
    ev |= spring_step(&s, at(0.5f * peak), false);
    ev |= spring_step(&s, at(0.0f), false);
    return ev;
}

static uint32_t run_set(uint32_t reached)
{
    uint32_t ev = 0u;
    for (uint32_t i = 0; i < SPRING_REPS_PER_SET; i++) {
        ev |= try_to(i < reached ? 0.95f : 0.6f, false);
    }
    return ev;
}

// Rest until the K change (finger at min). Returns ticks spent.
static uint32_t rest_out(void)
{
    uint32_t n = 0u;
    while (s.phase == SPRING_SET_REST && n < 100000u) {
        spring_step(&s, at(0.0f), false);
        n++;
    }
    return n;
}

static void test_f_full_and_k(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, 3.0f, spring_f_full(&prm, 0));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.3f, spring_f_full(&prm, 1));
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, PRESS_CAL_F_MAX_N, spring_f_full(&prm, 20));  // 3 x 6.7 = 20 N -> cap
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 3.0f * powf(1.1f, -10.0f), spring_f_full(&prm, -10)); // 1.16 N, above the 1.0 N floor
    spring_params_t lo = prm;
    lo.f_start_n = PRESS_CAL_F_MIN_N;
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, PRESS_CAL_F_MIN_N, spring_f_full(&lo, -1));   // floor
    TEST_ASSERT_TRUE(spring_init(&s, &prm, 0));
    // K = (3 - 0.5) / 50 deg: a 3 N press reaches the top of THIS range
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 2.5f / DEG(50.0f), spring_k(&s));
}

static void test_bad_params_and_level(void)
{
    TEST_ASSERT_FALSE(spring_init(&s, &prm, SPRING_LEVEL_MAX + 1));
    TEST_ASSERT_EQUAL_INT(SPRING_BAD, s.phase);
    TEST_ASSERT_FALSE(spring_force_allowed(&s));
    TEST_ASSERT_TRUE(isnan(spring_k(&s)));
    TEST_ASSERT_EQUAL_UINT32(0u, spring_step(&s, at(0.5f), false));
    spring_params_t b = prm;
    b.theta_max_rad = b.theta_min_rad;
    TEST_ASSERT_FALSE(spring_init(&s, &b, 0));
    b = prm; b.step = 1.0f;
    TEST_ASSERT_FALSE(spring_init(&s, &b, 0));
    b = prm; b.start_frac = b.rearm_frac;
    TEST_ASSERT_FALSE(spring_init(&s, &b, 0));
    b = prm; b.f_start_n = NAN;
    TEST_ASSERT_FALSE(spring_init(&s, &b, 0));
    b = prm; b.down_reps = b.up_reps + 1u;
    TEST_ASSERT_FALSE(spring_init(&s, &b, 0));
    b = prm; b.f_min_n = b.deadband_n;             // K could be 0
    TEST_ASSERT_FALSE(spring_init(&s, &b, 0));
    TEST_ASSERT_FALSE(spring_init(NULL, &prm, 0));
}

static void test_try_counting(void)
{
    TEST_ASSERT_TRUE(spring_init(&s, &prm, 0));
    TEST_ASSERT_TRUE(spring_force_allowed(&s));
    // twitch to 15 %: no try
    TEST_ASSERT_EQUAL_UINT32(0u, try_to(0.15f, false));
    TEST_ASSERT_EQUAL_UINT32(0u, s.tries);
    // 60 %: counted, not reached
    TEST_ASSERT_EQUAL_UINT32(SPRING_EV_TRY, try_to(0.6f, false));
    TEST_ASSERT_FALSE(s.last_try_reached);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.6f, s.last_try_peak_frac);
    // 90 %: reached
    TEST_ASSERT_EQUAL_UINT32(SPRING_EV_TRY, try_to(0.9f + 1e-4f, false));   // just over 90 % (exactly 0.9 rounds either way in float)
    TEST_ASSERT_TRUE(s.last_try_reached);
    TEST_ASSERT_EQUAL_UINT32(2u, s.tries);
    TEST_ASSERT_EQUAL_UINT32(1u, s.reached);
}

static void test_no_new_try_until_rearmed(void)
{
    TEST_ASSERT_TRUE(spring_init(&s, &prm, 0));
    spring_step(&s, at(0.0f), false);
    spring_step(&s, at(0.95f), false);          // try starts
    spring_step(&s, at(0.15f), false);          // between start and rearm: still the same try
    spring_step(&s, at(0.95f), false);
    TEST_ASSERT_EQUAL_UINT32(SPRING_EV_TRY, spring_step(&s, at(0.05f), false));
    TEST_ASSERT_EQUAL_UINT32(1u, s.tries);
}

static void test_start_above_rearm_needs_return_first(void)
{
    TEST_ASSERT_TRUE(spring_init(&s, &prm, 0));
    spring_step(&s, at(0.5f), false);           // started up in the range: not armed
    spring_step(&s, at(0.95f), false);
    TEST_ASSERT_FALSE(s.in_try);
    spring_step(&s, at(0.05f), false);          // comes back -> armed
    TEST_ASSERT_EQUAL_UINT32(SPRING_EV_TRY, try_to(0.95f, false));
}

static void test_duty_rest_spoils_try(void)
{
    TEST_ASSERT_TRUE(spring_init(&s, &prm, 0));
    TEST_ASSERT_EQUAL_UINT32(SPRING_EV_SPOILED, try_to(0.95f, true));
    TEST_ASSERT_EQUAL_UINT32(0u, s.tries);
    TEST_ASSERT_EQUAL_UINT32(SPRING_EV_TRY, try_to(0.95f, false));   // next one is clean
    TEST_ASSERT_EQUAL_UINT32(1u, s.reached);
}

static void test_nan_target_ignored(void)
{
    TEST_ASSERT_TRUE(spring_init(&s, &prm, 0));
    spring_step(&s, at(0.0f), false);
    spring_step(&s, at(0.95f), false);
    TEST_ASSERT_EQUAL_UINT32(0u, spring_step(&s, NAN, false));
    TEST_ASSERT_TRUE(s.in_try);
    TEST_ASSERT_EQUAL_UINT32(SPRING_EV_TRY, spring_step(&s, at(0.0f), false));
}

static void test_level_up_rest_k_change(void)
{
    TEST_ASSERT_TRUE(spring_init(&s, &prm, 0));
    float k0 = spring_k(&s);
    uint32_t ev = run_set(SPRING_UP_REPS);
    TEST_ASSERT_TRUE(ev & SPRING_EV_SET_DONE);
    TEST_ASSERT_EQUAL_INT(1, s.level);
    TEST_ASSERT_EQUAL_INT(1, s.last_set_dlevel);
    TEST_ASSERT_EQUAL_UINT32(SPRING_UP_REPS, s.last_set_reached);
    TEST_ASSERT_EQUAL_INT(SPRING_SET_REST, s.phase);
    TEST_ASSERT_FALSE(spring_force_allowed(&s));
    // rest: no K change while the finger is away from min, even after the time is up
    for (uint32_t i = 0; i < (uint32_t)(SPRING_SET_REST_S / DT) + 10u; i++) {
        TEST_ASSERT_EQUAL_UINT32(0u, spring_step(&s, at(0.3f), false));
    }
    TEST_ASSERT_EQUAL_INT(SPRING_SET_REST, s.phase);
    TEST_ASSERT_EQUAL_UINT32(SPRING_EV_K_CHANGE, spring_step(&s, at(0.0f), false));
    TEST_ASSERT_EQUAL_INT(SPRING_ACTIVE, s.phase);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, (3.3f - F_DEADBAND_N) / (3.0f - F_DEADBAND_N), (spring_k(&s) / k0));
}

static void test_rest_lasts_set_rest_s(void)
{
    TEST_ASSERT_TRUE(spring_init(&s, &prm, 0));
    run_set(6u);                                // 6/10: stays
    TEST_ASSERT_EQUAL_INT(0, s.level);
    TEST_ASSERT_EQUAL_INT(0, s.last_set_dlevel);
    uint32_t n = rest_out();
    TEST_ASSERT_UINT32_WITHIN(1u, (uint32_t)(SPRING_SET_REST_S * LOOP_RATE_HZ), n);
}

static void test_level_down_and_caps(void)
{
    TEST_ASSERT_TRUE(spring_init(&s, &prm, 0));
    run_set(SPRING_DOWN_REPS - 1u);
    TEST_ASSERT_EQUAL_INT(-1, s.level);
    // at the top cap: no level up (F_full wouldn't change)
    TEST_ASSERT_TRUE(spring_init(&s, &prm, SPRING_LEVEL_MAX));
    run_set(SPRING_REPS_PER_SET);
    TEST_ASSERT_EQUAL_INT(SPRING_LEVEL_MAX, s.level);
    TEST_ASSERT_EQUAL_INT(0, s.last_set_dlevel);
    // F_full clamped to the max well below level_max: level stops where F_full stops growing
    TEST_ASSERT_TRUE(spring_init(&s, &prm, 15));            // 3 x 4.18 = 12.5 N
    run_set(SPRING_REPS_PER_SET);
    TEST_ASSERT_EQUAL_INT(16, s.level);                     // 13.8 -> clamped 13.35, still a rise
    rest_out();
    run_set(SPRING_REPS_PER_SET);
    TEST_ASSERT_EQUAL_INT(16, s.level);                     // 13.35 -> 13.35: no change
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, PRESS_CAL_F_MAX_N, s.f_full_n);
}

static void test_last_set_done(void)
{
    TEST_ASSERT_TRUE(spring_init(&s, &prm, 0));
    uint32_t ev = 0u;
    for (uint32_t k = 0; k < SPRING_SETS; k++) {
        ev = run_set(SPRING_REPS_PER_SET);
        if (k + 1u < SPRING_SETS) {
            rest_out();
        }
    }
    TEST_ASSERT_TRUE(ev & SPRING_EV_DONE);
    TEST_ASSERT_EQUAL_INT(SPRING_DONE, s.phase);
    TEST_ASSERT_EQUAL_INT((int)SPRING_SETS, s.level);        // +1 after every set, last one too
    TEST_ASSERT_FALSE(spring_force_allowed(&s));
    TEST_ASSERT_EQUAL_UINT32(0u, try_to(0.95f, false));      // nothing counts after DONE
}

static void test_header_values(void)
{
    TEST_ASSERT_TRUE(SPRING_REARM_FRAC < SPRING_START_FRAC && SPRING_START_FRAC < SPRING_REACH_FRAC);
    TEST_ASSERT_TRUE(SPRING_DOWN_REPS <= SPRING_UP_REPS && SPRING_UP_REPS <= SPRING_REPS_PER_SET);
    TEST_ASSERT_TRUE(SPRING_LEVEL_MIN <= 0 && 0 <= SPRING_LEVEL_MAX);
    TEST_ASSERT_TRUE(SPRING_STEP > 1.0f);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_f_full_and_k);
    RUN_TEST(test_bad_params_and_level);
    RUN_TEST(test_try_counting);
    RUN_TEST(test_no_new_try_until_rearmed);
    RUN_TEST(test_start_above_rearm_needs_return_first);
    RUN_TEST(test_duty_rest_spoils_try);
    RUN_TEST(test_nan_target_ignored);
    RUN_TEST(test_level_up_rest_k_change);
    RUN_TEST(test_rest_lasts_set_rest_s);
    RUN_TEST(test_level_down_and_caps);
    RUN_TEST(test_last_set_done);
    RUN_TEST(test_header_values);
    return UNITY_END();
}
