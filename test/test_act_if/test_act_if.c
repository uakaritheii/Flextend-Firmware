// PC tests for lib/control/low_level/act_if. C3's driver and the register stop are faked.
// Pot calibration and margin are the measured values in control_params.h (test B, 2026-11-20).

#include <math.h>
#include <unity.h>
#include "act_if.h"
#include "control_params.h"

const actuator_cal_t actuator_cal_placeholder = { 205, 3890, 50.0f };   // copy of C3's (actuator.c:35)
static const actuator_cal_t *fake_cal;
static int fake_init_calls, fake_set_calls, fake_hw_stop_calls;
static int16_t fake_duty;
static uint16_t fake_raw;

void actuator_init(const actuator_cal_t *cal) { fake_cal = cal; fake_init_calls++; }
void actuator_set_duty(int16_t duty) { fake_duty = duty; fake_set_calls++; }
uint16_t actuator_read_raw(void) { return fake_raw; }
void act_hw_stop(void) { fake_hw_stop_calls++; }

static uint16_t raw_at_mm(float mm)
{
    return (uint16_t)lroundf(POT_CAL_RAW_A + (mm - POT_CAL_MM_A) / POT_MM_PER_COUNT);
}

// Sets the output with the rod mid-range and returns the duty sent to C3's driver.
static int16_t duty_for(float u)
{
    act_set_output(u, 10.0f);
    return fake_duty;
}

void setUp(void)
{
    fake_cal = NULL;
    fake_init_calls = fake_set_calls = fake_hw_stop_calls = 0;
    fake_duty = 12345;              // not a valid duty, so a missing call shows
    fake_raw = raw_at_mm(10.0f);
    act_init();
    fake_set_calls = 0;
}

void tearDown(void) {}

static void test_u_to_duty_scale_sign_rounding(void)
{
    TEST_ASSERT_EQUAL_INT16(0, duty_for(0.0f));
    TEST_ASSERT_EQUAL_INT16(300, duty_for(0.3f));      // + = extend
    TEST_ASSERT_EQUAL_INT16(-300, duty_for(-0.3f));
    TEST_ASSERT_EQUAL_INT16(1000, duty_for(1.0f));
    TEST_ASSERT_EQUAL_INT16(-1000, duty_for(-1.0f));
    TEST_ASSERT_EQUAL_INT16(1, duty_for(0.0012f));
}

static void test_u_clamped(void)
{
    TEST_ASSERT_EQUAL_INT16(1000, duty_for(1.5f));
    TEST_ASSERT_EQUAL_INT16(-1000, duty_for(-2.0f));
    TEST_ASSERT_EQUAL_INT16(1000, duty_for(INFINITY));
    TEST_ASSERT_EQUAL_INT16(-1000, duty_for(-INFINITY));
}

static void test_u_nan_is_zero(void)
{
    TEST_ASSERT_EQUAL_INT16(0, duty_for(NAN));
    TEST_ASSERT_EQUAL_INT16(0, duty_for(-NAN));
}

static void test_counts_to_mm_both_wirings(void)
{
    const actuator_cal_t fwd = { 200, 3800, 50.0f }, rev = { 3800, 200, 50.0f };
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, act_counts_to_mm(200, &fwd));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 50.0f, act_counts_to_mm(3800, &fwd));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 25.0f, act_counts_to_mm(2000, &fwd));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 0.0f, act_counts_to_mm(3800, &rev));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 50.0f, act_counts_to_mm(200, &rev));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 25.0f, act_counts_to_mm(2000, &rev));
}

static void test_counts_to_mm_not_clamped_and_equal_ends_nan(void)
{
    const actuator_cal_t cal = { 200, 3800, 50.0f }, flat = { 1000, 1000, 50.0f };
    TEST_ASSERT_TRUE(act_counts_to_mm(0, &cal) < 0.0f);
    TEST_ASSERT_TRUE(act_counts_to_mm(4095, &cal) > 50.0f);
    TEST_ASSERT_FLOAT_IS_NAN(act_counts_to_mm(1000, &flat));
}

static void test_init_uses_params_and_ends_off(void)
{
    TEST_ASSERT_EQUAL_INT(1, fake_init_calls);
    TEST_ASSERT_EQUAL_PTR(&actuator_cal_placeholder, fake_cal);   // C3's own cal: its limits unchanged
    TEST_ASSERT_EQUAL_INT16(0, fake_duty);
}

static void test_pos_mm_from_raw_uses_params(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 5.6f, act_pos_mm_from_raw(371));       // the two caliper points
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 25.2f, act_pos_mm_from_raw(1940));
    TEST_ASSERT_FLOAT_WITHIN(0.1f, 80.1f, 1.0f / POT_MM_PER_COUNT);        // counts per mm
    TEST_ASSERT_FLOAT_WITHIN(0.01f, 0.97f, act_pos_mm_from_raw(0));        // pot ~0 at the physical end
}

static void test_stop_latches_until_init(void)
{
    duty_for(0.5f);
    act_stop();
    TEST_ASSERT_EQUAL_INT(1, fake_hw_stop_calls);
    TEST_ASSERT_EQUAL_INT16(0, duty_for(0.5f));        // ignored while stopped
    act_init();                                        // the only way out
    TEST_ASSERT_EQUAL_INT16(500, duty_for(0.5f));
}

static void test_stop_before_init_is_safe(void)
{
    fake_init_calls = 0;
    act_stop();
    TEST_ASSERT_EQUAL_INT(1, fake_hw_stop_calls);
    TEST_ASSERT_EQUAL_INT(0, fake_init_calls);
    TEST_ASSERT_EQUAL_INT(0, fake_set_calls);
    act_init();
}

static void test_limit_values(void)
{
    // C3's soft limits, raw from its integer raw_at_pct() on the placeholder: 389 and 1936.
    TEST_ASSERT_FLOAT_WITHIN(0.02f, act_pos_mm_from_raw(389), ACT_RETRACT_LIMIT_MM);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, act_pos_mm_from_raw(1936), ACT_EXTEND_LIMIT_MM);
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, ACT_RETRACT_LIMIT_MM + 0.55f, X_CMD_MIN_MM);   // C3 limit above CAD straight
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, ACT_EXTEND_LIMIT_MM - 0.55f, X_CMD_MAX_MM);    // C3 limit below CAD flexed
    TEST_ASSERT_TRUE(X_CMD_MIN_MM > MECH_X_STRAIGHT_MM);      // never past straight (P1)
    TEST_ASSERT_TRUE(X_CMD_MAX_MM < MECH_X_FLEXED_MM);
    TEST_ASSERT_TRUE(X_CMD_MIN_MM > ACT_RETRACT_LIMIT_MM);    // inside both of C3's limits
    TEST_ASSERT_TRUE(X_CMD_MAX_MM < ACT_EXTEND_LIMIT_MM);
}

static void test_pot_fault_window_uses_header_values(void)
{
    // review fix 2026-11-20: wiper to GND / VCC must land outside the pot fault window
    TEST_ASSERT_TRUE(act_pos_mm_from_raw(0) < POT_FAULT_MIN_MM);
    TEST_ASSERT_TRUE(act_pos_mm_from_raw(4095) > POT_FAULT_MAX_MM);
    TEST_ASSERT_TRUE(POT_FAULT_MIN_MM < X_CMD_MIN_MM);
    TEST_ASSERT_TRUE(POT_FAULT_MAX_MM > X_CMD_MAX_MM);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 3.33f, POT_FAULT_MIN_MM);
    TEST_ASSERT_FLOAT_WITHIN(0.02f, 27.66f, POT_FAULT_MAX_MM);
    TEST_ASSERT_TRUE(act_pos_mm_from_raw(2028) < POT_FAULT_MAX_MM);   // test B overshoot at 100 % duty
}

static void test_median5(void)
{
    const uint16_t a[5] = { 1000, 1002, 1001, 999, 1003 };
    const uint16_t spike[5] = { 1000, 1001, 1124, 999, 1002 };   // one +124 spike (~1.5 mm)
    const uint16_t two[5] = { 1000, 1124, 1124, 999, 1001 };     // two spikes: still rejected
    const uint16_t low[5] = { 1000, 0, 1001, 999, 1002 };        // one dropout
    TEST_ASSERT_EQUAL_UINT16(1001, act_median5(a));
    TEST_ASSERT_EQUAL_UINT16(1001, act_median5(spike));
    TEST_ASSERT_EQUAL_UINT16(1001, act_median5(two));
    TEST_ASSERT_EQUAL_UINT16(1000, act_median5(low));
}

static void test_filter_rejects_spike_and_follows_real_change(void)
{
    fake_raw = 1000;
    act_pos_filter_reset();
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, act_pos_mm_from_raw(1000), act_pos_mm_update());
    fake_raw = 1124;                                   // one-tick spike
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, act_pos_mm_from_raw(1000), act_pos_mm_update());
    fake_raw = 1000;
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, act_pos_mm_from_raw(1000), act_pos_mm_update());
    fake_raw = 0;                                      // wiper to GND for good: seen after 3 ticks
    act_pos_mm_update();
    act_pos_mm_update();
    float x = act_pos_mm_update();
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, act_pos_mm_from_raw(0), x);
    TEST_ASSERT_TRUE(x < POT_FAULT_MIN_MM);            // -> pot fault in pid_pos
}

static void test_speed_limit_uses_steepest_segment(void)
{
    const float xs[MECH_TABLE_N] = MECH_TABLE_X_MM;
    const float ts[MECH_TABLE_N] = MECH_TABLE_THETA_DEG;
    float steepest = 0.0f;
    for (int i = 0; i + 1 < MECH_TABLE_N; i++) {
        float s = (ts[i + 1] - ts[i]) / (xs[i + 1] - xs[i]);
        steepest = s > steepest ? s : steepest;
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, steepest, MECH_SLOPE_MAX_DEG_PER_MM);
    TEST_ASSERT_FLOAT_WITHIN(1e-3f, 8.4667f / 4.9432f, SAFE_X_RATE_MAX_MM_S);   // 508/60 deg/s over 4.94 deg/mm
}

static void test_guard_at_both_limits(void)
{
    act_set_output(0.5f, X_CMD_MAX_MM + 0.1f);
    TEST_ASSERT_EQUAL_INT16(0, fake_duty);             // further out: blocked
    act_set_output(-0.5f, X_CMD_MAX_MM + 0.1f);
    TEST_ASSERT_EQUAL_INT16(-500, fake_duty);          // back in: allowed
    act_set_output(-0.5f, X_CMD_MIN_MM - 0.1f);
    TEST_ASSERT_EQUAL_INT16(0, fake_duty);
    act_set_output(0.5f, X_CMD_MIN_MM - 0.1f);
    TEST_ASSERT_EQUAL_INT16(500, fake_duty);
}

static void test_guard_far_outside(void)
{
    act_set_output(1.0f, 40.0f);
    TEST_ASSERT_EQUAL_INT16(0, fake_duty);
    act_set_output(-1.0f, act_pos_mm_from_raw(0));     // 0.97 mm, far below the clamp
    TEST_ASSERT_EQUAL_INT16(0, fake_duty);
    act_set_output(1.0f, NAN);                         // bad position: no drive
    TEST_ASSERT_EQUAL_INT16(0, fake_duty);
}

static void test_inside_both_ways(void)
{
    act_set_output(0.4f, 19.17f);                      // 60 deg target
    TEST_ASSERT_EQUAL_INT16(400, fake_duty);
    act_set_output(-0.4f, 19.17f);
    TEST_ASSERT_EQUAL_INT16(-400, fake_duty);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_u_to_duty_scale_sign_rounding);
    RUN_TEST(test_u_clamped);
    RUN_TEST(test_u_nan_is_zero);
    RUN_TEST(test_counts_to_mm_both_wirings);
    RUN_TEST(test_counts_to_mm_not_clamped_and_equal_ends_nan);
    RUN_TEST(test_init_uses_params_and_ends_off);
    RUN_TEST(test_pos_mm_from_raw_uses_params);
    RUN_TEST(test_stop_latches_until_init);
    RUN_TEST(test_stop_before_init_is_safe);
    RUN_TEST(test_limit_values);
    RUN_TEST(test_median5);
    RUN_TEST(test_filter_rejects_spike_and_follows_real_change);
    RUN_TEST(test_pot_fault_window_uses_header_values);
    RUN_TEST(test_speed_limit_uses_steepest_segment);
    RUN_TEST(test_guard_at_both_limits);
    RUN_TEST(test_guard_far_outside);
    RUN_TEST(test_inside_both_ways);
    return UNITY_END();
}
