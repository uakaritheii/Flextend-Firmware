// PC tests for lib/control/mid_level/adm (force-unit admittance).
// Gains from control_params.h (K_F 1.54 N/rad, 1 Hz, zeta 1); clamp and forces are test inputs.

#include <math.h>
#include <unity.h>
#include "control_params.h"
#include "mid_level/adm.h"

#define RAD(d) ((d) * CTRL_PI / 180.0f)
#define DT (1.0f / LOOP_RATE_HZ)

static adm_params_t prm;
static adm_t a;
static const float TH_MIN = RAD(4.52f);    // test input: check-run clamp bottom (sc45)

void setUp(void)
{
    prm = (adm_params_t){
        .k_n_rad = ADM_K_F_N_RAD,
        .wn_rad_s = ADM_WN_RAD_S,
        .zeta = ADM_ZETA,
        .theta_min_rad = TH_MIN,
        .theta_max_rad = SAFE_THETA_MAX_RAD,
        .dt_s = DT,
    };
}
void tearDown(void) {}

static void run(float f, int n)
{
    for (int i = 0; i < n; i++) {
        adm_step(&a, f);
    }
}

static void test_init_matches_header_formulas(void)
{
    TEST_ASSERT_TRUE(adm_init(&a, &prm, TH_MIN));
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, ADM_M_F(ADM_K_F_N_RAD), a.m_f);
    TEST_ASSERT_FLOAT_WITHIN(1e-6f, ADM_B_F(ADM_K_F_N_RAD), a.b_f);
    TEST_ASSERT_EQUAL_FLOAT(TH_MIN, a.theta_ref);
    TEST_ASSERT_EQUAL_FLOAT(TH_MIN, a.theta_d);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, a.omega_d);
}

static void test_start_outside_clamped_and_no_move_at_zero_force(void)
{
    TEST_ASSERT_TRUE(adm_init(&a, &prm, 0.0f));           // below the clamp
    TEST_ASSERT_EQUAL_FLOAT(TH_MIN, a.theta_ref);
    TEST_ASSERT_TRUE(adm_init(&a, &prm, RAD(30.0f)));     // inside: hold here
    run(0.0f, 1000);
    TEST_ASSERT_EQUAL_FLOAT(RAD(30.0f), a.theta_d);       // exactly, not just close
}

static void test_steady_offset_is_F_over_K(void)
{
    adm_init(&a, &prm, TH_MIN);
    run(1.0f, 10000);                                     // 10 s at 1 N
    TEST_ASSERT_FLOAT_WITHIN(1e-4f, 1.0f / ADM_K_F_N_RAD, a.theta_d - TH_MIN);   // 37.2 deg
}

static void test_settle_time_and_no_overshoot(void)
{
    adm_init(&a, &prm, TH_MIN);
    float target = 1.0f / ADM_K_F_N_RAD;
    float t_settle = -1.0f, peak = 0.0f;
    for (int i = 1; i <= 5000; i++) {
        float off = adm_step(&a, 1.0f) - TH_MIN;
        if (off > peak) {
            peak = off;
        }
        bool inside = fabsf(off - target) <= 0.02f * target;
        if (inside && t_settle < 0.0f) {
            t_settle = i * DT;
        } else if (!inside) {
            t_settle = -1.0f;
        }
    }
    // [derived] critically damped 2 % settle = 5.834 / wn = 0.929 s (sc45: 0.929 s)
    TEST_ASSERT_FLOAT_WITHIN(0.005f, 5.834f / ADM_WN_RAD_S, t_settle);
    TEST_ASSERT_TRUE(peak <= target + 1e-6f);             // zeta = 1: no overshoot

    float low = 1.0f;                                     // release: never below th_ref
    for (int i = 0; i < 5000; i++) {
        float off = adm_step(&a, 0.0f) - TH_MIN;
        if (off < low) {
            low = off;
        }
    }
    TEST_ASSERT_TRUE(low >= -1e-6f);
}

static void test_clamp_at_73_and_no_windup(void)
{
    adm_init(&a, &prm, TH_MIN);
    run(2.4f, 5000);                       // equation without clamp: 4.52 + 2.4/K = 93.9 deg
    TEST_ASSERT_EQUAL_FLOAT(SAFE_THETA_MAX_RAD, a.theta_d);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, a.omega_d);
    float before = a.theta_d;
    run(1.96f, 1);                         // 1.96 N holds 77.7 deg: stays clamped
    TEST_ASSERT_EQUAL_FLOAT(before, a.theta_d);
    run(0.0f, 20);                         // release: leaves the clamp at once (no stored windup)
    TEST_ASSERT_TRUE(a.theta_d < before);
}

static void test_never_outside_clamp(void)
{
    adm_init(&a, &prm, TH_MIN);
    const float f[] = { 2.45f, 0.0f, 2.45f, 0.0f };
    for (int k = 0; k < 4; k++) {
        for (int i = 0; i < 3000; i++) {
            float th = adm_step(&a, f[k]);
            TEST_ASSERT_TRUE(th >= TH_MIN && th <= SAFE_THETA_MAX_RAD);
        }
    }
}

static void test_non_finite_force_faults_and_holds(void)
{
    adm_init(&a, &prm, TH_MIN);
    run(1.0f, 500);
    float th = a.theta_d;
    adm_step(&a, NAN);
    TEST_ASSERT_EQUAL_INT(ADM_FAULT_NOT_FINITE, a.fault);
    TEST_ASSERT_EQUAL_FLOAT(th, a.theta_d);
    run(1.0f, 100);                        // latched
    TEST_ASSERT_EQUAL_FLOAT(th, a.theta_d);
    TEST_ASSERT_EQUAL_INT(ADM_FAULT_NOT_FINITE, a.fault);
}

static void test_bad_params_and_start(void)
{
    adm_params_t p;
    TEST_ASSERT_FALSE(adm_init(&a, NULL, TH_MIN));
    TEST_ASSERT_EQUAL_INT(ADM_FAULT_BAD_PARAMS, a.fault);
    p = prm; p.k_n_rad = 0.0f;
    TEST_ASSERT_FALSE(adm_init(&a, &p, TH_MIN));
    p = prm; p.wn_rad_s = NAN;
    TEST_ASSERT_FALSE(adm_init(&a, &p, TH_MIN));
    p = prm; p.zeta = -1.0f;
    TEST_ASSERT_FALSE(adm_init(&a, &p, TH_MIN));
    p = prm; p.dt_s = 0.0f;
    TEST_ASSERT_FALSE(adm_init(&a, &p, TH_MIN));
    p = prm; p.theta_min_rad = p.theta_max_rad;
    TEST_ASSERT_FALSE(adm_init(&a, &p, TH_MIN));
    TEST_ASSERT_EQUAL_INT(ADM_FAULT_BAD_PARAMS, a.fault);
    TEST_ASSERT_EQUAL_FLOAT(0.0f, adm_step(&a, 1.0f));    // faulted: th_d stays at its zeroed value
    TEST_ASSERT_FALSE(adm_init(&a, &prm, NAN));
    TEST_ASSERT_EQUAL_INT(ADM_FAULT_NOT_FINITE, a.fault);
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_init_matches_header_formulas);
    RUN_TEST(test_start_outside_clamped_and_no_move_at_zero_force);
    RUN_TEST(test_steady_offset_is_F_over_K);
    RUN_TEST(test_settle_time_and_no_overshoot);
    RUN_TEST(test_clamp_at_73_and_no_windup);
    RUN_TEST(test_never_outside_clamp);
    RUN_TEST(test_non_finite_force_faults_and_holds);
    RUN_TEST(test_bad_params_and_start);
    return UNITY_END();
}
