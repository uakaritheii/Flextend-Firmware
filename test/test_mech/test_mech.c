// PC tests for lib/control/mid_level/mech (CAD table map, both ways).

#include <math.h>
#include <unity.h>
#include "control_params.h"
#include "mid_level/mech.h"

#define DEG(r) ((r) * 180.0f / CTRL_PI)
#define RAD(d) ((d) * CTRL_PI / 180.0f)

static const float tx[MECH_TABLE_N] = MECH_TABLE_X_MM;
static const float tth[MECH_TABLE_N] = MECH_TABLE_THETA_DEG;

void setUp(void) {}
void tearDown(void) {}

static void test_table_points_exact(void)
{
    for (int i = 0; i < MECH_TABLE_N; i++) {
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, tth[i], DEG(mech_theta_from_x(tx[i])));
        TEST_ASSERT_FLOAT_WITHIN(1e-4f, tx[i], mech_x_from_theta(RAD(tth[i])));
    }
}

static void test_between_points_linear(void)
{
    // halfway on the 10-12.5 mm segment (30-38 deg) -> 34 deg
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 34.0f, DEG(mech_theta_from_x(11.25f)));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 11.25f, mech_x_from_theta(RAD(34.0f)));
    // 73 deg (P2 limit) is on the 71-80 deg segment: 22.5 + 2/9 * 2.5 mm
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 22.5f + 2.0f / 9.0f * 2.5f, mech_x_from_theta(SAFE_THETA_MAX_RAD));
}

static void test_round_trip(void)
{
    for (float x = MECH_X_STRAIGHT_MM; x <= MECH_X_FLEXED_MM; x += 0.1f) {
        TEST_ASSERT_FLOAT_WITHIN(1e-3f, x, mech_x_from_theta(mech_theta_from_x(x)));
    }
}

static void test_ends_held_outside(void)
{
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, 0.0f, mech_theta_from_x(0.0f));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 82.0f, DEG(mech_theta_from_x(50.0f)));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, MECH_X_STRAIGHT_MM, mech_x_from_theta(RAD(-10.0f)));
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, MECH_X_FLEXED_MM, mech_x_from_theta(RAD(120.0f)));
}

static void test_nan_in_nan_out(void)
{
    TEST_ASSERT_TRUE(isnan(mech_theta_from_x(NAN)));
    TEST_ASSERT_TRUE(isnan(mech_x_from_theta(NAN)));
}

static void test_table_rising_and_slope_max(void)
{
    // the map and the speed limit both assume a rising table with its steepest segment first
    float smax = 0.0f, smin = 1e9f;
    for (int i = 1; i < MECH_TABLE_N; i++) {
        TEST_ASSERT_TRUE(tx[i] > tx[i - 1]);
        TEST_ASSERT_TRUE(tth[i] > tth[i - 1]);
        float s = (tth[i] - tth[i - 1]) / (tx[i] - tx[i - 1]);
        if (s > smax) {
            smax = s;
        }
        if (s < smin) {
            smin = s;
        }
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, MECH_SLOPE_MAX_DEG_PER_MM, smax);
    TEST_ASSERT_FLOAT_WITHIN(1e-5f, MECH_SLOPE_MIN_DEG_PER_MM, smin);   // resistance check's slowest progress
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_table_points_exact);
    RUN_TEST(test_between_points_linear);
    RUN_TEST(test_round_trip);
    RUN_TEST(test_ends_held_outside);
    RUN_TEST(test_nan_in_nan_out);
    RUN_TEST(test_table_rising_and_slope_max);
    return UNITY_END();
}
