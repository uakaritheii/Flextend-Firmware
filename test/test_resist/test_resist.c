// PC tests for lib/control/high_level/resist (rod not following the command).
// Window, lag, min progress, slowest normal progress and loop rate from control_params.h.
// Motion patterns are test inputs (ideal signals, not board data): check runs.

#include <math.h>
#include <unity.h>
#include "control_params.h"
#include "high_level/resist.h"

#define RAD(d) ((d) * CTRL_PI / 180.0f)
#define DT (1.0f / LOOP_RATE_HZ)
#define WIN_TICKS ((int)lroundf(RESIST_WINDOW_S * LOOP_RATE_HZ))   // [derived] 500
#define TH0 RAD(20.0f)          // [test input] start angle
#define AHEAD RAD(10.0f)        // [test input] command ahead of measured (> lag)

static resist_t r;
static resist_params_t prm;

void setUp(void)
{
    prm = (resist_params_t){
        .window_s = RESIST_WINDOW_S, .lag_rad = RESIST_LAG_RAD,
        .min_progress_rad = RESIST_MIN_PROGRESS_RAD, .keep_rad = RESIST_KEEP_RAD, .dt_s = DT,
    };
    TEST_ASSERT_TRUE(resist_init(&r, &prm));
}
void tearDown(void) {}

// Ticks until the first fire (1-based), or -1 within max_ticks. cmd/meas from the pattern at tick i.
typedef void (*pattern_t)(int i, float *cmd, float *meas);

static int first_fire(pattern_t pat, int max_ticks, int *fires)
{
    int first = -1;
    int n = 0;
    for (int i = 0; i < max_ticks; i++) {
        float cmd, meas;
        pat(i, &cmd, &meas);
        if (resist_step(&r, cmd, meas)) {
            n++;
            if (first < 0) {
                first = i + 1;
            }
        }
    }
    if (fires != NULL) {
        *fires = n;
    }
    return first;
}

// Slowest normal progress: RESIST_SLOWEST_DEG per window (rod at its speed limit on the flattest segment).
static float slow_rate_rad_s(void) { return RAD(RESIST_SLOWEST_DEG) / RESIST_WINDOW_S; }

static void pat_normal_up(int i, float *cmd, float *meas)
{
    *meas = TH0 + slow_rate_rad_s() * (float)i * DT;
    *cmd = *meas + AHEAD;
}

static void pat_normal_down(int i, float *cmd, float *meas)
{
    *meas = RAD(70.0f) - slow_rate_rad_s() * (float)i * DT;
    *cmd = *meas - AHEAD;
}

static void pat_stuck_up(int i, float *cmd, float *meas)
{
    (void)i;
    *meas = TH0;
    *cmd = TH0 + AHEAD;
}

static void pat_stuck_down(int i, float *cmd, float *meas)
{
    (void)i;
    *meas = TH0;
    *cmd = TH0 - AHEAD;
}

// Half the min progress per window: resisted.
static void pat_slow_up(int i, float *cmd, float *meas)
{
    *meas = TH0 + 0.5f * RESIST_MIN_PROGRESS_RAD / RESIST_WINDOW_S * (float)i * DT;
    *cmd = *meas + AHEAD;
}

static void pat_within_lag(int i, float *cmd, float *meas)
{
    (void)i;
    *meas = TH0;
    *cmd = TH0 + 0.9f * RESIST_LAG_RAD;
}

// Pot noise +-4 deg alternating each tick [test input] on top of the slowest normal progress.
static void pat_noisy_normal(int i, float *cmd, float *meas)
{
    float th = TH0 + slow_rate_rad_s() * (float)i * DT;
    *meas = th + ((i % 2) ? RAD(4.0f) : -RAD(4.0f));
    *cmd = th + RESIST_LAG_RAD + AHEAD;     // gap stays > lag with the noise
}

// Stuck rod, command wobbling so the gap swings 3-5 deg (PI start-stop, review): crosses below the
// 4 deg lag but stays above the 2.8 deg keep gap -> still fires (hysteresis).
static void pat_stuck_wobble(int i, float *cmd, float *meas)
{
    *meas = TH0;
    *cmd = TH0 + RAD(4.0f) + RAD(1.0f) * sinf(2.0f * CTRL_PI * 2.0f * (float)i * DT);   // [test input] 2 Hz
}

// Rod settled at the PI dead-band edge after an approach: gap 1.48 deg, no progress -> never fires.
static void pat_settled(int i, float *cmd, float *meas)
{
    float approach = (float)i < 2000.0f ? RAD(10.0f) * (1.0f - (float)i / 2000.0f) : 0.0f;   // 2 s approach
    *cmd = TH0 + RAD(10.0f);
    *meas = *cmd - fmaxf(approach, RAD(PID_DEADBAND_MM * MECH_SLOPE_MAX_DEG_PER_MM));
}

static void test_hysteresis_wobble_fires(void)
{
    int fires = 0;
    int first = first_fire(pat_stuck_wobble, 5000, &fires);
    TEST_ASSERT_TRUE(first > 0 && first <= 2 * WIN_TICKS + 10);   // counting starts a tick or two in
    prm.keep_rad = 0.0f;                    // no hysteresis: the swings below the lag keep resetting
    TEST_ASSERT_TRUE(resist_init(&r, &prm));
    TEST_ASSERT_EQUAL_INT(-1, first_fire(pat_stuck_wobble, 5000, &fires));
}

static void test_settled_rod_never_fires(void)
{
    int fires = 0;
    TEST_ASSERT_EQUAL_INT(-1, first_fire(pat_settled, 20000, &fires));
}

static void test_keep_above_lag_refused(void)
{
    prm.keep_rad = prm.lag_rad * 1.01f;
    TEST_ASSERT_FALSE(resist_init(&r, &prm));
    prm.keep_rad = -0.1f;
    TEST_ASSERT_FALSE(resist_init(&r, &prm));
}

static void test_normal_motion_never_fires(void)
{
    int fires;
    TEST_ASSERT_EQUAL_INT(-1, first_fire(pat_normal_up, 20000, &fires));    // 20 s
    TEST_ASSERT_EQUAL_INT(0, fires);
    TEST_ASSERT_TRUE(resist_init(&r, &prm));
    TEST_ASSERT_EQUAL_INT(-1, first_fire(pat_normal_down, 20000, &fires));
    TEST_ASSERT_EQUAL_INT(0, fires);
}

static void test_stuck_rod_fires_after_two_windows(void)
{
    int fires;
    int t = first_fire(pat_stuck_up, 2 * WIN_TICKS + 5, &fires);
    TEST_ASSERT_INT_WITHIN(2, 2 * WIN_TICKS, t);
    TEST_ASSERT_EQUAL_INT(1, fires);
    // fires once, then starts over: next one ~2 windows later
    TEST_ASSERT_TRUE(resist_init(&r, &prm));
    first_fire(pat_stuck_up, 10 * WIN_TICKS, &fires);   // 5 s
    TEST_ASSERT_INT_WITHIN(1, 5, fires);
}

static void test_stuck_rod_negative_direction(void)
{
    int t = first_fire(pat_stuck_down, 4 * WIN_TICKS, NULL);
    TEST_ASSERT_INT_WITHIN(2, 2 * WIN_TICKS, t);
}

static void test_slow_rod_fires(void)
{
    int t = first_fire(pat_slow_up, 4 * WIN_TICKS, NULL);
    TEST_ASSERT_INT_WITHIN(2, 2 * WIN_TICKS, t);
}

static void test_within_lag_never_fires(void)
{
    int fires;
    TEST_ASSERT_EQUAL_INT(-1, first_fire(pat_within_lag, 20000, &fires));
    TEST_ASSERT_EQUAL_INT(0, fires);
    TEST_ASSERT_EQUAL_INT(0, r.dir);
}

static void test_noise_with_normal_progress_never_fires(void)
{
    int fires;
    TEST_ASSERT_EQUAL_INT(-1, first_fire(pat_noisy_normal, 20000, &fires));
    TEST_ASSERT_EQUAL_INT(0, fires);
}

// Command switches sides after 1.5 windows: the windows start over, so the next fire is 2 windows
// after the switch, not 1.
static void test_side_switch_restarts(void)
{
    int sw = 3 * WIN_TICKS / 2;
    for (int i = 0; i < sw; i++) {
        TEST_ASSERT_FALSE(resist_step(&r, TH0 + AHEAD, TH0));
    }
    int t = -1;
    for (int i = 0; i < 4 * WIN_TICKS && t < 0; i++) {
        if (resist_step(&r, TH0 - AHEAD, TH0)) {
            t = i + 1;
        }
    }
    TEST_ASSERT_INT_WITHIN(2, 2 * WIN_TICKS, t);
    TEST_ASSERT_EQUAL_INT(0, r.dir);        // reset after the event
}

// Non-finite input resets: the next fire is 2 full windows after it.
static void test_non_finite_resets(void)
{
    const float bad[3] = {NAN, INFINITY, -INFINITY};
    for (int k = 0; k < 3; k++) {
        TEST_ASSERT_TRUE(resist_init(&r, &prm));
        for (int i = 0; i < 3 * WIN_TICKS / 2; i++) {
            TEST_ASSERT_FALSE(resist_step(&r, TH0 + AHEAD, TH0));
        }
        TEST_ASSERT_TRUE(r.have_prev);
        TEST_ASSERT_FALSE(k == 1 ? resist_step(&r, bad[k], TH0) : resist_step(&r, TH0 + AHEAD, bad[k]));
        TEST_ASSERT_FALSE(r.have_prev);
        TEST_ASSERT_EQUAL_UINT32(0u, r.n);
        int t = first_fire(pat_stuck_up, 4 * WIN_TICKS, NULL);
        TEST_ASSERT_INT_WITHIN(2, 2 * WIN_TICKS, t);
    }
}

static void test_bad_params(void)
{
    resist_params_t b;
    b = prm; b.window_s = 0.0f;
    TEST_ASSERT_FALSE(resist_init(&r, &b));
    TEST_ASSERT_EQUAL_INT(-1, first_fire(pat_stuck_up, 10 * WIN_TICKS, NULL));   // never fires
    b = prm; b.lag_rad = -1.0f;
    TEST_ASSERT_FALSE(resist_init(&r, &b));
    b = prm; b.min_progress_rad = NAN;
    TEST_ASSERT_FALSE(resist_init(&r, &b));
    b = prm; b.min_progress_rad = 0.0f;
    TEST_ASSERT_FALSE(resist_init(&r, &b));
    b = prm; b.dt_s = 0.0f;
    TEST_ASSERT_FALSE(resist_init(&r, &b));
    b = prm; b.window_s = INFINITY;
    TEST_ASSERT_FALSE(resist_init(&r, &b));
    TEST_ASSERT_EQUAL_INT(-1, first_fire(pat_stuck_up, 10 * WIN_TICKS, NULL));
    TEST_ASSERT_FALSE(resist_init(&r, NULL));
    TEST_ASSERT_EQUAL_INT(-1, first_fire(pat_stuck_up, 10 * WIN_TICKS, NULL));
    TEST_ASSERT_FALSE(resist_init(NULL, &prm));
    TEST_ASSERT_FALSE(resist_step(NULL, TH0 + AHEAD, TH0));
    resist_reset(NULL);                     // no crash
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_normal_motion_never_fires);
    RUN_TEST(test_stuck_rod_fires_after_two_windows);
    RUN_TEST(test_stuck_rod_negative_direction);
    RUN_TEST(test_slow_rod_fires);
    RUN_TEST(test_within_lag_never_fires);
    RUN_TEST(test_noise_with_normal_progress_never_fires);
    RUN_TEST(test_side_switch_restarts);
    RUN_TEST(test_non_finite_resets);
    RUN_TEST(test_bad_params);
    RUN_TEST(test_hysteresis_wobble_fires);
    RUN_TEST(test_settled_rod_never_fires);
    RUN_TEST(test_keep_above_lag_refused);
    return UNITY_END();
}
