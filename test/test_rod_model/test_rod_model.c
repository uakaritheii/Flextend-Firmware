// Steps 2.1-2.2 (2026-11-25): what drives the rod hunting, and which low-level controller can we defend?
// Closed loop: the real pid_pos.c + a rod model built from bench test B (CONTROL_LOG 2026-11-20).
// CHECK RUN: the rod model is a simple fit to test B, not a validated plant (the first-order fit was
// rejected for the 100 % coast; at the 0.49-0.60 duties used here it matches test B's numbers).
//
// Rod model [test input, from test B]:
//   - stuck until |u| reaches the start-up duty: extend 0.55, retract 0.49 [measurement, test B]
//   - once moving keeps going while |u| > U_KEEP 0.45 [measurement: speed line crosses 0 at ~0.45]
//   - steady speed v_ss = 45 mm/s x (|u| - 0.45) [measurement: 6.2-6.9 mm/s at 0.60, ~45 mm/s per unit]
//   - speed follows v_ss with lag TAU [derived: coast 0.10-0.47 mm at 0.60 (6.75 mm/s) -> 15-70 ms;
//     50 ms used, 20 and 70 ms also run]
//   - pot noise sigma 0.019 mm [measurement, test B], fixed seed
//   - hypothesis 2: the pot reads SHIFT mm off while the motor drives (electrical; test B saw bigger
//     spikes with the motor on: 155 vs 93 counts). Size unknown: swept.
// Findings (CONTROL_LOG 2026-11-25, steps 2.1-2.2) are pinned by the asserts at the bottom.

#include <math.h>
#include <stdio.h>
#include <unity.h>
#include "pid_pos.h"
#include "control_params.h"

#define DT 0.001f
#define U_START_EXT_ROD 0.55f
#define U_START_RET_ROD 0.49f
#define U_KEEP 0.45f
#define V_PER_U 45.0f

typedef struct {
    float x, v;
    bool moving;
} rod_t;

static unsigned rng;
static float noise(void)
{
    float s = 0.0f;    // sum of 4 uniforms (Irwin-Hall, var 4/12), scaled to sigma 0.019 mm
    for (int i = 0; i < 4; i++) {
        rng = rng * 1103515245u + 12345u;
        s += (float)((rng >> 8) & 0xFFFF) / 65535.0f - 0.5f;
    }
    return s / sqrtf(4.0f / 12.0f) * 0.019f;
}

static void rod_step(rod_t *r, float u, float tau)
{
    float a = fabsf(u);
    float need = r->moving ? U_KEEP : (u > 0 ? U_START_EXT_ROD : U_START_RET_ROD);
    float v_ss = 0.0f;
    if (u != 0.0f && a >= need) {
        v_ss = (u > 0 ? 1.0f : -1.0f) * V_PER_U * (a - U_KEEP);
        r->moving = true;
    }
    r->v += (v_ss - r->v) * DT / tau;
    if (v_ss == 0.0f && fabsf(r->v) < 0.05f) {
        r->v = 0.0f;
        r->moving = false;
    }
    r->x += r->v * DT;
}

typedef struct {
    const char *name;
    float ki;
    float u_start_ext;
    float kp;               // 0 = PID_KP
} variant_t;

static const variant_t VARS[] = {
    { "PI as before (Ki 0.5, start 0.49)", PID_KI, 0.0f },
    { "P only, start 0.49", 0.0f, 0.0f },
    { "PI, start 0.55 out / 0.49 in", PID_KI, U_START_EXT_ROD },
    { "P only, start 0.55 out / 0.49 in", 0.0f, U_START_EXT_ROD },
};
#define N_VARS (sizeof VARS / sizeof VARS[0])

typedef struct {
    float lag_max;          // max |x_r - x| while the target ramps (true rod position)
    float wrong_way_s;      // time driving against the ramp direction while ramping
    float settle_s;         // after the ramp ends: time until |x - target| < dead-band for good
    float hold_on_frac;     // motor-on share during the 5 s hold
    int hold_flips;         // u sign changes during the hold
    float hold_err_max;     // max |x - target| during the hold
} result_t;

static result_t run(const variant_t *var, float x0, float target, float tau, float shift)
{
    pid_pos_params_t p = {
        .x_min_mm = X_CMD_MIN_MM, .x_max_mm = X_CMD_MAX_MM,
        .kp = var->kp > 0.0f ? var->kp : PID_KP, .ki = var->ki,
        .deadband_mm = PID_DEADBAND_MM, .u_max = PID_U_MAX, .u_start = PID_U_START,
        .u_start_ext = var->u_start_ext,
        .rate_max_mm_s = SAFE_X_RATE_MAX_MM_S,
        .pot_min_mm = POT_FAULT_MIN_MM, .pot_max_mm = POT_FAULT_MAX_MM, .dt_s = DT,
    };
    pid_pos_t st;
    rod_t r = { .x = x0 };
    rng = 12345u;
    pid_pos_init(&st, &p, r.x);
    result_t res = {0};
    float dir = target > x0 ? 1.0f : -1.0f;
    float t_ramp = fabsf(target - x0) / SAFE_X_RATE_MAX_MM_S;
    float last_u = 0.0f, prev_u = 0.0f, t_last_out = t_ramp;
    int on = 0, n_hold = 0;
    for (int k = 0; (float)k * DT < t_ramp + 6.0f; k++) {
        float t = (float)k * DT;
        float xm = r.x + noise() + (prev_u != 0.0f ? shift : 0.0f);
        float u = pid_pos_step(&st, target, xm);
        if (t < t_ramp) {
            float lag = fabsf(st.x_r - r.x);
            if (lag > res.lag_max) res.lag_max = lag;
            if (u * dir < 0.0f) res.wrong_way_s += DT;
        } else {
            if (fabsf(r.x - target) >= PID_DEADBAND_MM) t_last_out = t;
            if (t > t_ramp + 1.0f) {
                n_hold++;
                if (u != 0.0f) on++;
                if ((u > 0 && last_u < 0) || (u < 0 && last_u > 0)) res.hold_flips++;
                float e = fabsf(r.x - target);
                if (e > res.hold_err_max) res.hold_err_max = e;
            }
        }
        if (u != 0.0f) last_u = u;
        prev_u = u;
        rod_step(&r, u, tau);
    }
    res.settle_s = t_last_out - t_ramp;
    res.hold_on_frac = n_hold ? (float)on / (float)n_hold : 0.0f;
    return res;
}

void setUp(void) {}
void tearDown(void) {}

static void print_row(const char *name, float tau, float shift, const char *dirn, result_t r)
{
    printf("%-34s %4s %4.0f %5.1f %8.3f %8.3f %8.3f %7.1f%% %6d %8.3f\n", name, dirn, (double)(tau * 1000.0f),
           (double)shift, (double)r.lag_max, (double)r.wrong_way_s, (double)r.settle_s,
           (double)(r.hold_on_frac * 100.0f), r.hold_flips, (double)r.hold_err_max);
}

static void test_print_tables(void)
{
    const float taus[] = { 0.02f, 0.05f, 0.07f };
    printf("\nROD MODEL CHECK RUN (test B fit). out = 8 -> 16 mm, in = 16 -> 8 mm, ramp %.2f mm/s, hold 5 s\n",
           (double)SAFE_X_RATE_MAX_MM_S);
    printf("%-34s %4s %4s %5s %8s %8s %8s %8s %6s %8s\n", "variant", "dir", "tau", "shift", "lag_mm",
           "wrong_s", "settle_s", "hold_on", "flips", "hold_err");
    printf("-- hypothesis 1 (controller only, no pot shift) --\n");
    for (unsigned v = 0; v < N_VARS; v++) {
        for (int i = 0; i < 3; i++) {
            print_row(VARS[v].name, taus[i], 0.0f, "out", run(&VARS[v], 8.0f, 16.0f, taus[i], 0.0f));
            print_row(VARS[v].name, taus[i], 0.0f, "in", run(&VARS[v], 16.0f, 8.0f, taus[i], 0.0f));
        }
    }
    printf("-- hypothesis 2 (pot reads off while driving), tau 50 ms --\n");
    const float shifts[] = { 0.3f, 0.6f, 1.0f, 2.0f };
    for (unsigned v = 0; v < N_VARS; v++) {
        for (int i = 0; i < 4; i++) {
            print_row(VARS[v].name, 0.05f, shifts[i], "out", run(&VARS[v], 8.0f, 16.0f, 0.05f, shifts[i]));
        }
    }
    printf("-- Kp sweep, P only, start 0.55 out / 0.49 in, tau 50 ms, no shift --\n");
    const float kps[] = { 0.25f, 0.5f, 1.0f, 2.0f, 4.0f };
    for (int i = 0; i < 5; i++) {
        variant_t v = { "P only, Kp sweep", 0.0f, U_START_EXT_ROD, kps[i] };
        char nm[40];
        snprintf(nm, sizeof nm, "P only, Kp %.2f /mm", (double)kps[i]);
        print_row(nm, 0.05f, 0.0f, "out", run(&v, 8.0f, 16.0f, 0.05f, 0.0f));
        print_row(nm, 0.05f, 0.0f, "in", run(&v, 16.0f, 8.0f, 0.05f, 0.0f));
    }
    TEST_PASS();
}

// Hypothesis 1 rejected: with no pot shift none of the controllers hunts (all tau, both directions).
static void test_no_hunting_without_pot_shift(void)
{
    const float taus[] = { 0.02f, 0.05f, 0.07f };
    for (unsigned v = 0; v < N_VARS; v++) {
        for (int i = 0; i < 3; i++) {
            for (int d = 0; d < 2; d++) {
                result_t r = d ? run(&VARS[v], 16.0f, 8.0f, taus[i], 0.0f) : run(&VARS[v], 8.0f, 16.0f, taus[i], 0.0f);
                TEST_ASSERT_TRUE(r.hold_on_frac < 0.01f);
                TEST_ASSERT_TRUE(r.hold_flips <= 1);
                TEST_ASSERT_TRUE(r.hold_err_max < PID_DEADBAND_MM);
            }
        }
    }
}

// Hypothesis 2 reproduces the board signature for every controller: a 1 mm pot shift while driving
// gives a motor on for most of the hold and constant sign flips, whatever the gains.
static void test_pot_shift_hunts_for_every_controller(void)
{
    for (unsigned v = 0; v < N_VARS; v++) {
        result_t r = run(&VARS[v], 8.0f, 16.0f, 0.05f, 1.0f);
        TEST_ASSERT_TRUE(r.hold_on_frac > 0.5f);
        TEST_ASSERT_TRUE(r.hold_flips > 100);
    }
}

// Chosen controller (P only, start 0.55 out / 0.49 in) tracks the ramp at least as well as the old PI.
static void test_chosen_tracks_as_well_as_old(void)
{
    for (int d = 0; d < 2; d++) {
        float x0 = d ? 16.0f : 8.0f, x1 = d ? 8.0f : 16.0f;
        result_t old = run(&VARS[0], x0, x1, 0.05f, 0.0f);
        result_t now = run(&VARS[3], x0, x1, 0.05f, 0.0f);
        TEST_ASSERT_TRUE(now.lag_max <= old.lag_max + 0.05f);
        TEST_ASSERT_TRUE(now.settle_s <= old.settle_s + 0.1f);
        TEST_ASSERT_TRUE(now.wrong_way_s <= old.wrong_way_s + 1e-6f);
    }
}

int main(void)
{
    UNITY_BEGIN();
    RUN_TEST(test_print_tables);
    RUN_TEST(test_no_hunting_without_pot_shift);
    RUN_TEST(test_pot_shift_hunts_for_every_controller);
    RUN_TEST(test_chosen_tracks_as_well_as_old);
    return UNITY_END();
}
