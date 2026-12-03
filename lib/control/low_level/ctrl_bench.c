// Bench main for the control loop, used instead of C3's main.c in [env:control_bench] only.
// Keys: g start position mode, a start admittance mode, or switch to it from position mode with the rod
// stopped (no reset); g in admittance with the hand off = back to position mode, rod held (knuckle presses the load-cell disc;
// hand OFF it between presses; FSR only if ADM_USE_TOUCH_GATE), 1/2/3 target 8/12/16 mm and h hold here (position mode only), s or space stop
// (reset to clear). Keep the load-cell disc EMPTY at power-up/reset: it tares then (~1.6 s).
// f: calibration press (before start, position mode, or after a session is DONE): one comfortable press in
// 4 s sets this person's full-press force (K, assist target). RAM only. p prints it with the profile.
// l arms the fast log (3 s, every tick); after it, s to stop, then d prints it (FL lines; sims/fastlog_analyse.py).
// z re-tares (disc EMPTY; before start or in position mode only). a / b / t are refused while the
// resting force is >= F_IDLE_MAX_N (tare drift or a hand on the disc): hand off, or z, then retry.
// Patient profile (position mode): e / r jog the rod out (finger bends) / in (finger straightens) by
// JOG_STEP_DEG, n set min and m set max at the measured angle (refused while the rod moves), p print,
// c clear. RAM only: lost at reset.
// b: begin a session from position mode (or after one is done) (needs a READY profile; reps per
// control_params.h section 10). t: same, triggered: every rep waits at min for a press.
// Session end prints a summary line (reps, resistance events, mean effort, best peak, robot share).
// Output: status line every 200 ms (unchanged), plus "###" event lines when something happens
// (duty window, rep, force, assisting, retracting, turn-around, limits, faults). Events come from
// comparing status in the main loop: nothing is printed from the control interrupt.
// Run with the actuator NOT on a hand, rod mid-stroke, someone at the 12 V switch.

#if defined(CONTROL_BENCH) && defined(STM32G474xx)

#include <math.h>
#include <stdio.h>
#include "stm32g4xx_hal.h"
#include "ctrl_loop.h"
#include "control_params.h"
#include "load_cell.h"
#include "mid_level/mech.h"
#include "high_level/profile.h"
#include "fast_log.h"
#include "high_level/press_cal.h"
#include "mid_level/force_in.h"

#define BENCH_TARGET_1_MM 8.0f      // [test input] inside the 6.38-24.61 mm clamp
#define BENCH_TARGET_2_MM 12.0f     // [test input]
#define BENCH_TARGET_3_MM 16.0f     // [test input]
#define BENCH_PRINT_RUN_MS  200u    // [design] status line while running (readable, still shows the motion)
#define BENCH_PRINT_IDLE_MS 2000u   // [design] status line while stopped / faulted (Helen: 100 ms was unreadable)
#define BENCH_BLINK_MS    500u      // [design]
#define BENCH_EVENT_F_HYST_N 0.1f   // [design] event text only: "force released" below dead-band minus this,
                                    // so noise near the 0.5 N dead-band doesn't flood the event lines

_Static_assert(JOG_STEP_DEG > PID_DEADBAND_MM * MECH_SLOPE_MAX_DEG_PER_MM, "jog step inside the PI dead-band");

static profile_t prof;
static float cmd_x_mm = NAN;        // last target sent from here (NaN = none yet)
static float jog_theta = NAN;       // jog angle (rad); NaN = start from the measured angle

static long mdeg(float rad) { return (long)(rad * (180000.0f / CTRL_PI)); }

// Hard range = the admittance clamp, same expression as ctrl_loop.c (adm_params): change both.
static float hard_min_rad(void) { return fmaxf(mech_theta_from_x(X_CMD_MIN_MM), SAFE_THETA_REST_RAD); }
static float hard_max_rad(void) { return fminf(mech_theta_from_x(X_CMD_MAX_MM), SAFE_THETA_MAX_RAD); }

static void send_target(float x_mm)
{
    cmd_x_mm = x_mm;
    ctrl_set_target_mm(x_mm);
}

static bool position_running(const ctrl_status_t *st)
{
    return st->running && st->fault == CTRL_OK && st->mode == CTRL_MODE_POSITION;
}

// Why a position-mode key can't run now, and what to do (message text only, Helen 2026-11-25).
static const char *not_position_why(const ctrl_status_t *st)
{
    if (st->fault != CTRL_OK) {
        return "motor stopped (fault): press RESET on the board";
    }
    if (!st->running) {
        return "start position mode first (g)";
    }
    return st->mode == CTRL_MODE_ADMITTANCE ? "admittance mode runs: hand off the disc, then g for position mode"
                                            : "session runs: STOP (s) + RESET to change mode";
}

// Why g / a can't start now (a free start, not a switch).
static const char *start_refused_why(const ctrl_status_t *st)
{
    if (st->fault != CTRL_OK) {
        return "motor stopped (fault): press RESET on the board";
    }
    if (st->running) {
        return st->mode == CTRL_MODE_POSITION ? "position mode already runs"
                                              : "a mode already runs: STOP (s) + RESET to change mode";
    }
    return "load cell taring or not alive: wait ~2 s after reset";
}

static void jog(float dir)
{
    ctrl_status_t st;
    ctrl_get_status(&st);
    if (!position_running(&st)) {
        printf(">>> jog refused: %s\r\n", not_position_why(&st));
        return;
    }
    if (!isfinite(jog_theta)) {
        jog_theta = mech_theta_from_x(st.x_mm);
    }
    jog_theta = fminf(fmaxf(jog_theta + dir * JOG_STEP_RAD, hard_min_rad()), hard_max_rad());
    send_target(mech_x_from_theta(jog_theta));
    printf(">>> jog rod %s to %ld mdeg (%ld um)\r\n", dir > 0.0f ? "OUT" : "IN", mdeg(jog_theta),
           (long)(cmd_x_mm * 1000.0f));
}

// Rod settled: position mode, motor not driven, and at the last target (inside the PI dead-band).
static bool settled(const ctrl_status_t *st)
{
    return position_running(st) && st->u == 0.0f &&
           (!isfinite(cmd_x_mm) || fabsf(st->x_mm - cmd_x_mm) <= PID_DEADBAND_MM);
}

static void set_end(bool is_max)
{
    ctrl_status_t st;
    ctrl_get_status(&st);
    if (!position_running(&st)) {
        printf(">>> set %s refused: %s\r\n", is_max ? "max" : "min", not_position_why(&st));
        return;
    }
    if (!settled(&st)) {
        printf(">>> set %s refused: wait until the rod stops at the target\r\n", is_max ? "max" : "min");
        return;
    }
    float th = mech_theta_from_x(st.x_mm);
    bool ok = is_max ? profile_set_max(&prof, th) : profile_set_min(&prof, th);
    printf(">>> set %s %ld mdeg: %s\r\n", is_max ? "max" : "min", mdeg(th),
           ok ? "OK" : "REFUSED (outside the hard range or span too small)");
    if (ok) {
        printf("### [%lds] LIMIT SET: %s = %ld mdeg%s\r\n", (long)(HAL_GetTick() / 1000u), is_max ? "max" : "min",
               mdeg(th), profile_ready(&prof) ? " (profile READY: b to begin)" : "");
    }
}

// Session step in rod words (Helen): index = session_phase_t value. 7 = wait at min for duty budget.
static const char *const ph_names[] = { "ROD-IN  ", "HOLD-MIN", "ROD-OUT ", "HOLD-MAX", "REST-MIN",
                                        "DONE    ", "BAD     ", "DUTY-MIN", "RESIST  ", "RES-STOP" };

static const char *phase_name(session_phase_t ph)
{
    unsigned i = (unsigned)ph;
    return i < sizeof ph_names / sizeof ph_names[0] ? ph_names[i] : "?       ";
}

// "###" event lines: compare this status with the last one, print what changed. Main loop only.
static void print_events(const ctrl_status_t *st)
{
    static bool first = true;
    static ctrl_status_t prev;
    static bool force_on;
    static uint32_t sum_n;                  // session summary: finished reps seen (assist updates)
    static float sum_effort, best_peak;
    static long t_start;
    if (first) {
        prev = *st;
        first = false;
        return;
    }
    long now_s = (long)(HAL_GetTick() / 1000u);
    bool session = st->running && st->mode == CTRL_MODE_SESSION;

    if (st->running && !prev.running) {
        printf("### [%lds] %s mode running\r\n", now_s,
               st->mode == CTRL_MODE_POSITION ? "POSITION" : st->mode == CTRL_MODE_ADMITTANCE ? "ADMITTANCE" : "SESSION");
    } else if (st->running && st->mode != prev.mode) {
        printf("### [%lds] switched to %s mode\r\n", now_s, st->mode == CTRL_MODE_SESSION ? "SESSION" : "other");
    }
    // New session (from position mode, or b/t again after DONE): reset the summary.
    if (session && (prev.mode != CTRL_MODE_SESSION ||
                    (prev.session_phase == SESSION_DONE && st->session_phase != SESSION_DONE))) {
        sum_n = 0u;
        sum_effort = 0.0f;
        best_peak = 0.0f;
        t_start = now_s;
        printf("### [%lds] session type: %s\r\n", now_s,
               st->session_triggered ? "TRIGGERED (press at min to start each rep)" : "AUTOMATED (reps run on their own)");
    }

    if (st->fault != CTRL_OK && prev.fault == CTRL_OK) {
        printf("### [%lds] FAULT %d (pid %d, actuator %d, force %d, adm %d): MOTOR OFF, reset to clear\r\n", now_s,
               (int)st->fault, (int)st->pid_fault, (int)st->act_fault, (int)st->force_fault, (int)st->adm_fault);
        if (st->fault == CTRL_FAULT_RESIST) {
            printf("### [%lds] STOPPED: rod resisted %lu times in a row. Check the hand before going on\r\n", now_s,
                   (unsigned long)RESIST_MAX_IN_A_ROW);
        }
    }

    if (st->duty_rest && !prev.duty_rest) {
        printf("### [%lds] DUTY WINDOW: motor resting (heat %lu%%), presses ignored until %d%%\r\n", now_s,
               (unsigned long)st->duty_heat_pct, (int)(DUTY_RESUME_FRAC * 100.0f));
    } else if (!st->duty_rest && prev.duty_rest) {
        printf("### [%lds] duty window over (heat %lu%%): motor available\r\n", now_s, (unsigned long)st->duty_heat_pct);
    }

    if (session && (st->session_phase != prev.session_phase || prev.mode != CTRL_MODE_SESSION)) {
        session_phase_t from = prev.session_phase;
        switch (st->session_phase) {
        case SESSION_FLEX:
            if (from == SESSION_EXTEND && prev.mode == CTRL_MODE_SESSION && st->session_no_count) {
                printf("### [%lds] press turned the retract around near the top: ROD OUT again, no new rep "
                       "(came down less than %d%%)\r\n", now_s, (int)(SESSION_TURN_COUNT_FRAC * 100.0f + 0.5f));
            } else if (from == SESSION_EXTEND && prev.mode == CTRL_MODE_SESSION) {
                printf("### [%lds] press turned the retract around: ROD OUT again (rep %lu)\r\n", now_s,
                       (unsigned long)st->session_reps + 1u);
            } else {
                printf("### [%lds] rep %lu of %lu: ROD OUT, robot drives to %ld mdeg (%ld%% of range); press to go further\r\n",
                       now_s, (unsigned long)st->session_reps + 1u, (unsigned long)SESSION_REPS,
                       mdeg(st->session_robot_top_rad), (long)(st->session_assist * 100.0f + 0.5f));
            }
            break;
        case SESSION_HOLD_TOP:
            if (st->session_no_count) {
                printf("### [%lds] back at the top (rep %lu not counted again), holding %ld ms\r\n", now_s,
                       (unsigned long)st->session_reps, (long)(SESSION_HOLD_TOP_S * 1000.0f));
            } else {
                printf("### [%lds] rep %lu counted: robot top reached, holding %ld ms (longer while you press)\r\n",
                       now_s, (unsigned long)st->session_reps, (long)(SESSION_HOLD_TOP_S * 1000.0f));
            }
            break;
        case SESSION_EXTEND:
            printf("### [%lds] RETRACTING: ROD IN (finger straightening to min); press to turn around\r\n", now_s);
            break;
        case SESSION_HOLD_BOTTOM:
            if (st->session_triggered) {
                printf("### [%lds] at min: PRESS the disc to start the next rep (lift the hand first)\r\n", now_s);
            } else {
                printf("### [%lds] at min, holding %ld ms\r\n", now_s, (long)(SESSION_HOLD_BOTTOM_S * 1000.0f));
            }
            break;
        case SESSION_RESIST:
            printf("### [%lds] RESISTANCE: rod not following, holding here %ld ms, then back to min (rep not counted; %lu so far)\r\n",
                   now_s, (long)(RESIST_HOLD_S * 1000.0f), (unsigned long)st->session_resist_total);
            break;
        case SESSION_RESIST_STOP:
            printf("### [%lds] RESISTANCE %lu times in a row: stopping\r\n", now_s, (unsigned long)RESIST_MAX_IN_A_ROW);
            break;
        case SESSION_DUTY_WAIT:
            printf("### [%lds] duty window: going back to min and waiting\r\n", now_s);
            break;
        case SESSION_DONE:
            printf("### [%lds] SESSION DONE: %lu reps; b / t = new session\r\n", now_s, (unsigned long)st->session_reps);
            printf("### SUMMARY: %lu reps in %ld s, %lu resistance events, mean effort %ld mN (target %ld), best peak %ld mdeg, "
                   "robot share now %ld%%\r\n", (unsigned long)st->session_reps, now_s - t_start,
                   (unsigned long)st->session_resist_total,
                   sum_n > 0u ? (long)(sum_effort / (float)sum_n * 1000.0f) : 0L, (long)(AAN_F_TARGET_N * 1000.0f),
                   mdeg(best_peak), (long)(st->session_assist * 100.0f + 0.5f));
            break;
        case SESSION_DUTY_HOLD:
            printf("### [%lds] DUTY WINDOW (planned): waiting at min until the next rep fits (heat %lu%%), presses ignored\r\n",
                   now_s, (unsigned long)st->duty_heat_pct);
            break;
        default:
            printf("### [%lds] session step %s\r\n", now_s, phase_name(st->session_phase));
            break;
        }
    }

    // Assist-as-needed update after each rep's max hold.
    if (session && st->session_aan_updates != prev.session_aan_updates) {
        sum_n++;
        sum_effort += st->session_last_effort_n;
        best_peak = fmaxf(best_peak, st->session_last_peak_rad);
        bool ff_measured = false;
        float ff = ctrl_get_f_full(&ff_measured);
        long target_mn = (long)((ff_measured ? ff : AAN_F_TARGET_N) * 1000.0f);   // same rule as ctrl_loop.c
        if (AAN_ENABLE) {
            printf("### [%lds] ADAPTIVE RANGE (experimental): your effort %ld mN (target %ld), peak %ld mdeg; robot share %ld%% -> %ld%%\r\n",
                   now_s, (long)(st->session_last_effort_n * 1000.0f), target_mn,
                   mdeg(st->session_last_peak_rad), (long)(st->session_last_assist * 100.0f + 0.5f),
                   (long)(st->session_assist * 100.0f + 0.5f));
        } else {
            printf("### [%lds] rep effort: mean press %ld mN (full press %ld), peak %ld mdeg; robot drives the full range\r\n",
                   now_s, (long)(st->session_last_effort_n * 1000.0f), target_mn, mdeg(st->session_last_peak_rad));
        }
    }

    // Force on the disc (raw load cell, with a little hysteresis for the text only).
    if (st->running && st->mode != CTRL_MODE_POSITION) {
        if (!force_on && st->f_n > F_DEADBAND_N) {
            force_on = true;
            const char *what = st->duty_rest ? "IGNORED (duty window)"
                             : !session ? "ASSISTING: rod out"
                             : st->session_phase == SESSION_FLEX ? "ASSISTING: rod out past the robot top, toward your max"
                             : st->session_phase == SESSION_EXTEND ? "during retract: hold it to turn around"
                             : st->session_phase == SESSION_HOLD_TOP ? "ASSISTING: taking the finger to your max (hold waits)"
                             : st->session_phase == SESSION_HOLD_BOTTOM ? "at min: starts the next rep"
                             : st->session_phase == SESSION_RESIST ? "IGNORED (resistance hold)"
                             : "IGNORED (not taking force now)";
            printf("### [%lds] FORCE DETECTED %ld mN: %s\r\n", now_s, (long)(st->f_n * 1000.0f), what);
        } else if (force_on && st->f_n < F_DEADBAND_N - BENCH_EVENT_F_HYST_N) {
            force_on = false;
            printf("### [%lds] force released\r\n", now_s);
        }
    } else {
        force_on = false;
    }
    prev = *st;
}

static void print_profile(void)
{
    printf(">>> profile: min %s%ld  max %s%ld mdeg  (hard %ld..%ld, span >= %ld)  %s\r\n",
           prof.has_min ? "" : "unset ", prof.has_min ? mdeg(prof.theta_min) : 0L,
           prof.has_max ? "" : "unset ", prof.has_max ? mdeg(prof.theta_max) : 0L,
           mdeg(prof.hard_min), mdeg(prof.hard_max), mdeg(prof.min_span),
           profile_ready(&prof) ? "READY" : "not ready");
    bool measured;
    float ff = ctrl_get_f_full(&measured);
    printf(">>> full press: %ld mN (%s)\r\n", (long)(ff * 1000.0f), measured ? "measured, f" : "default F_FULL_N; f to measure");
}

// Calibration press (key f): main loop only, one reading per new load-cell sample, for PRESS_CAL_WINDOW_MS.
static press_cal_t pcal;
static bool pcal_on;
static uint32_t pcal_t0, pcal_last_count;

static void press_cal_begin(void)
{
    if (control_get_F_taring() || !control_get_F_alive() || !ctrl_force_idle_ok()) {
        printf(">>> calibration press: load cell taring/not alive or resting force not under %ld mN (hand off, z)\r\n",
               (long)(F_IDLE_MAX_N * 1000.0f));
        return;
    }
    const press_cal_params_t p = {
        .f_min_n = PRESS_CAL_F_MIN_N, .f_max_n = PRESS_CAL_F_MAX_N,
        .plateau_frac = PRESS_CAL_PLATEAU_FRAC, .min_samples = PRESS_CAL_MIN_SAMPLES,
    };
    press_cal_start(&pcal, &p);
    pcal_on = true;
    pcal_t0 = HAL_GetTick();
    pcal_last_count = control_get_F_count();
    printf(">>> calibration press: in the next %lu s press the disc ONCE, a comfortable firm press (~1 s), then let go\r\n",
           (unsigned long)(PRESS_CAL_WINDOW_MS / 1000u));
}

static void press_cal_poll(void)
{
    if (!pcal_on) {
        return;
    }
    uint32_t cnt = control_get_F_count();
    if (cnt != pcal_last_count) {
        pcal_last_count = cnt;
        press_cal_add(&pcal, control_get_F());
    }
    if (HAL_GetTick() - pcal_t0 < PRESS_CAL_WINDOW_MS) {
        return;
    }
    pcal_on = false;
    float f = 0.0f;
    press_cal_status_t s = press_cal_result(&pcal, &f);
    if (s != PRESS_CAL_OK) {
        static const char *why[] = { "ok", "no press seen (or under the minimum)", "press too short (hold ~1 s)",
                                     "press too hard (over the maximum)", "bad reading, try again" };
        printf(">>> calibration press REFUSED: %s. Range %ld-%ld mN. Kept %ld mN\r\n", why[s],
               (long)(PRESS_CAL_F_MIN_N * 1000.0f), (long)(PRESS_CAL_F_MAX_N * 1000.0f),
               (long)(ctrl_get_f_full(NULL) * 1000.0f));
    } else if (ctrl_set_f_full(f)) {
        printf(">>> calibration press: full press = %ld mN -> this force bends to the max; used from the next start\r\n",
               (long)(f * 1000.0f));
    } else {
        printf(">>> calibration press: %ld mN measured but not applied (force mode running: admittance -> g with the hand off; session -> DONE or stop)\r\n",
               (long)(f * 1000.0f));
    }
}

UART_HandleTypeDef hlpuart1;

static void board_init(void)
{
    // LED PA5 and LPUART1 on PA2/PA3 (ST-LINK serial), same setup as C3's main.c.
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_LPUART1_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_5;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    HAL_GPIO_Init(GPIOA, &gpio);
    gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Alternate = GPIO_AF12_LPUART1;
    HAL_GPIO_Init(GPIOA, &gpio);

    hlpuart1.Instance = LPUART1;
    hlpuart1.Init.BaudRate = 115200;
    hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
    hlpuart1.Init.StopBits = UART_STOPBITS_1;
    hlpuart1.Init.Parity = UART_PARITY_NONE;
    hlpuart1.Init.Mode = UART_MODE_TX_RX;
    hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    HAL_UART_Init(&hlpuart1);
}

int _write(int file, char *ptr, int len)
{
    (void)file;
    HAL_UART_Transmit(&hlpuart1, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}

// One key if one has arrived, never waits. Clears overrun / noise / framing first: with timeout 0,
// HAL_UART_Receive() returns before its overrun check, so a stuck ORE would stop all keys
// (seen on the config bench 2026-11-20). Keys matter here: space = stop.
static int get_key(uint8_t *key)
{
    __HAL_UART_CLEAR_FLAG(&hlpuart1, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF);
    return HAL_UART_Receive(&hlpuart1, key, 1, 0) == HAL_OK;
}

// Prints the fast log (~5 s at 115200 baud, blocks the main loop). Only with the motor latched off or the
// loop not running: a blocked main loop would starve the load cell (stale fault) and delay the stop key.
static void dump_fast_log(void)
{
    ctrl_status_t st;
    ctrl_get_status(&st);
    if (st.running && st.fault == CTRL_OK) {
        printf(">>> fast log: stop first (s), then d\r\n");
        return;
    }
    if (fast_log_armed()) {
        printf(">>> fast log: still capturing (%lu so far)\r\n", (unsigned long)fast_log_count());
        return;
    }
    uint32_t n = fast_log_count();
    printf("FL BEGIN %lu dt_us %lu cols i,pot_raw,x_10um,xr_10um,duty_milli\r\n", (unsigned long)n,
           (unsigned long)(1000000.0f / LOOP_RATE_HZ));
    for (uint32_t i = 0; i < n; i++) {
        fast_log_rec_t r;
        fast_log_get(i, &r);
        printf("FL,%lu,%u,%d,%d,%d\r\n", (unsigned long)i, (unsigned)r.pot_raw, (int)r.x_10um, (int)r.xr_10um,
               (int)r.duty_milli);
    }
    printf("FL END\r\n");
}

// Message text only: true if the idle force is the only reason a start was refused (review 2026-11-25:
// don't send someone to re-tare when the real reason is taring, a fault, or the wrong mode).
static bool idle_is_the_reason(bool session)
{
    ctrl_status_t st;
    ctrl_get_status(&st);
    bool mode_ok = session ? (st.running && (st.mode == CTRL_MODE_POSITION ||
                                             (st.mode == CTRL_MODE_SESSION && st.session_phase == SESSION_DONE)))
                           : !st.running;
    return mode_ok && st.fault == CTRL_OK && !control_get_F_taring() && control_get_F_alive() &&
           !ctrl_force_idle_ok();
}

static void print_idle_refused(void)
{
    printf(">>> can't start: resting force %ld mN, must be under %ld mN. Hand OFF the disc; if still high, "
           "z to re-tare (position mode or before start)\r\n",
           (long)(control_get_F() * 1000.0f), (long)(F_IDLE_MAX_N * 1000.0f));
}

// Keys 1/2/3/h: position mode only. Elsewhere the target was ignored but the bench said "target 16 mm"
// (Helen 2026-11-25): now refused with the reason. x_mm NaN = hold where the rod is.
static void bench_target(float x_mm, const char *what)
{
    ctrl_status_t st;
    ctrl_get_status(&st);
    if (!position_running(&st)) {
        printf(">>> %s refused: %s\r\n", what, not_position_why(&st));
        return;
    }
    send_target(isfinite(x_mm) ? x_mm : st.x_mm);
    jog_theta = NAN;
    printf(">>> %s\r\n", what);
}

static void handle_key(uint8_t key)
{
    ctrl_status_t st;
    switch (key) {
    case 'g':
        ctrl_get_status(&st);
        if (st.running && st.fault == CTRL_OK && st.mode == CTRL_MODE_ADMITTANCE) {
            // Switch back from admittance, no reset (Helen OK 2026-11-25): hand off the disc first.
            if (ctrl_position_from_admittance()) {
                jog_theta = NAN;
                cmd_x_mm = NAN;
                printf(">>> position mode (from admittance, holding here): jog / targets / a / b / t\r\n");
            } else {
                ctrl_get_status(&st);
                if (st.fault != CTRL_OK) {
                    printf(">>> position refused: %s\r\n", not_position_why(&st));
                } else if (control_get_F_taring() || !control_get_F_alive()) {
                    printf(">>> position refused: load cell taring or not alive, wait and retry\r\n");
                } else {
                    printf(">>> position refused: resting force %ld mN, must be under %ld mN. Hand OFF the "
                           "disc, then g\r\n", (long)(control_get_F() * 1000.0f), (long)(F_IDLE_MAX_N * 1000.0f));
                }
            }
        } else if (ctrl_start(CTRL_MODE_POSITION)) {
            printf(">>> position mode started\r\n");
        } else {
            ctrl_get_status(&st);
            printf(">>> can't start: %s\r\n", start_refused_why(&st));
        }
        break;
    case 'a':
        ctrl_get_status(&st);
        if (position_running(&st)) {
            // Switch from position mode, no reset (Helen OK 2026-11-25). Status read again after a refusal:
            // a failed setup latches a fault, and only RESET clears that (review 2026-11-25).
            if (ctrl_admittance_from_position()) {
                jog_theta = NAN;
                cmd_x_mm = NAN;
                printf(">>> admittance mode started (from position, no reset): press the disc, hand OFF it "
                       "between presses. g (hand off) = back to position\r\n");
            } else {
                ctrl_get_status(&st);
                if (st.fault != CTRL_OK) {
                    printf(">>> admittance refused: %s\r\n", not_position_why(&st));
                } else if (control_get_F_taring() || !control_get_F_alive()) {
                    printf(">>> admittance refused: load cell taring or not alive, wait and retry\r\n");
                } else if (!ctrl_force_idle_ok()) {
                    print_idle_refused();
                } else {
                    // The loop's settled test (ramp done, motor off) is the only one left.
                    printf(">>> admittance refused: rod still moving, wait until it stops, then a\r\n");
                }
            }
        } else if (ctrl_start(CTRL_MODE_ADMITTANCE)) {
            printf(ADM_USE_TOUCH_GATE ? ">>> admittance mode started: finger on FSR, press the disc\r\n"
                                      : ">>> admittance mode started: press the disc, hand OFF it between presses\r\n");
        } else if (idle_is_the_reason(false)) {
            print_idle_refused();
        } else {
            ctrl_get_status(&st);
            printf(">>> can't start: %s\r\n", start_refused_why(&st));
        }
        break;
    case 'f':
        press_cal_begin();
        break;
    case 'l':
        ctrl_get_status(&st);
        if (!st.running || st.fault != CTRL_OK) {
            // Nothing is captured while stopped, so arming now would only wipe the last capture (review).
            printf(">>> fast log: not armed (loop not running or stopped). Last capture kept: d to print\r\n");
            break;
        }
        printf(">>> fast log armed: next %lu ticks (%lu ms). Stop (s) after it, then d to print\r\n",
               (unsigned long)fast_log_arm(fast_log_capacity()), (unsigned long)fast_log_capacity());
        break;
    case 'd':
        dump_fast_log();
        break;
    case 'z':
        printf(ctrl_retare() ? ">>> re-tare started (~1.6 s): keep the disc EMPTY and the hand still\r\n"
                             : ">>> re-tare refused: rod still moving (wait), or admittance running (hand off, g first) / session running (stop + reset)\r\n");
        break;
    case '1': bench_target(BENCH_TARGET_1_MM, "target 8 mm"); break;
    case '2': bench_target(BENCH_TARGET_2_MM, "target 12 mm"); break;
    case '3': bench_target(BENCH_TARGET_3_MM, "target 16 mm"); break;
    case 'h': bench_target(NAN, "hold here"); break;
    case 'e':
        jog(+1.0f);                         // rod out = finger bends
        break;
    case 'r':
        jog(-1.0f);                         // rod in = finger straightens
        break;
    case 'n': set_end(false); break;
    case 'm': set_end(true); break;
    case 'p': print_profile(); break;
    case 'c':
        profile_clear(&prof);
        printf(">>> profile cleared\r\n");
        break;
    case 'b':
    case 't':
        if (!ctrl_set_profile(&prof)) {
            printf(">>> session: profile not READY (p), or a session is running\r\n");
        } else if (ctrl_session_from_position(key == 't')) {
            printf(">>> %s session started: %lu reps; press the disc to %s\r\n", key == 't' ? "TRIGGERED" : "automated",
                   (unsigned long)SESSION_REPS, key == 't' ? "start each rep / assist" : "assist / turn a return around");
        } else if (idle_is_the_reason(true)) {
            print_idle_refused();
        } else {
            ctrl_get_status(&st);
            bool from_ok = st.running && st.fault == CTRL_OK &&
                           (st.mode == CTRL_MODE_POSITION ||
                            (st.mode == CTRL_MODE_SESSION && st.session_phase == SESSION_DONE));
            printf(">>> session: can't start: %s\r\n",
                   from_ok ? "load cell taring or not alive, wait and retry" : not_position_why(&st));
        }
        break;
    case 's':
    case ' ':
        ctrl_stop();
        printf(">>> STOPPED (reset to clear)\r\n");
        break;
    default:
        break;
    }
}

int main(void)
{
    HAL_Init();
    board_init();
    bool ok = ctrl_init();
    bool prof_ok = profile_init(&prof, hard_min_rad(), hard_max_rad(), PROFILE_MIN_SPAN_RAD);
    printf("\r\n>>> Control bench: g position, a admittance, 1/2/3 = 8/12/16 mm, h hold, z re-tare, s stop. init %s\r\n",
           ok ? "OK" : "FAULT");
    printf(">>> profile (position mode): e/r jog rod out/in %ld mdeg, n set min, m set max, p print, c clear, b begin session, t triggered session, f calibration press. %s\r\n",
           mdeg(JOG_STEP_RAD), prof_ok ? "OK" : "PROFILE PARAMS BAD");
#if DEMO_NO_DUTY_GUARD
    printf(">>> DEMO BUILD: duty protection OFF (no duty window, C3 limit %lu s). Presentation only; feel the "
           "motor between runs. Normal use: flash control_bench\r\n", (unsigned long)(DUTY_HEAT_MAX_MS / 1000u));
#endif

    uint32_t last_print = HAL_GetTick();
    uint32_t last_blink = last_print;
    bool running = false;
    while (1) {
        uint32_t now = HAL_GetTick();
        load_cell_update();                 // HX711 bit-bang: main loop only, never blocks
        press_cal_poll();                   // calibration press window (key f), if running
        uint8_t key;
        if (get_key(&key)) {
            handle_key(key);
        }
        {
            ctrl_status_t ev;
            ctrl_get_status(&ev);
            print_events(&ev);              // "###" lines, only when something changed
        }
        if (now - last_print >= (running ? BENCH_PRINT_RUN_MS : BENCH_PRINT_IDLE_MS)) {
            last_print = now;
            ctrl_status_t st;
            ctrl_get_status(&st);
            running = st.running && st.fault == CTRL_OK;
            // whole numbers: printf here has no float support
            const char *ph = st.mode != CTRL_MODE_SESSION ? "-       " : phase_name(st.session_phase);
            printf("%c x %6ld um  target %6ld um  u %+5ld  F %6ld mN  Fcmd %5ld mN  %s  th_d %6ld  ref %6ld mdeg  %s rep %2lu  "
                   "duty %3lu%%%s  fault %d/%d/%d/%d/%d  irq %lu/%lu of %lu cyc%s\r\n",
                   st.mode == CTRL_MODE_SESSION ? 'S' : st.mode == CTRL_MODE_ADMITTANCE ? 'A' : 'P',
                   (long)(st.x_mm * 1000.0f), (long)(st.target_mm * 1000.0f), (long)(st.u * 1000.0f),
                   (long)(st.f_n * 1000.0f), (long)(st.f_cmd_n * 1000.0f), !ADM_USE_TOUCH_GATE ? "     " : st.touched ? "TOUCH" : "  -  ",
                   mdeg(st.theta_d_rad), mdeg(st.theta_ref_rad), ph, (unsigned long)st.session_reps,
                   (unsigned long)st.duty_heat_pct, st.duty_rest ? " REST" : "     ",
                   (int)st.fault, (int)st.pid_fault, (int)st.act_fault,
                   (int)st.force_fault, (int)st.adm_fault,
                   (unsigned long)st.cycles_last, (unsigned long)st.cycles_max,
                   (unsigned long)st.cycles_period, st.running ? "" : "  (not running)");
        }
        if (now - last_blink >= BENCH_BLINK_MS) {
            last_blink += BENCH_BLINK_MS;
            HAL_GPIO_TogglePin(GPIOA, GPIO_PIN_5);
        }
    }
}

#endif
