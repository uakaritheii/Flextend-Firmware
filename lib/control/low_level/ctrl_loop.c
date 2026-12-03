#if defined(STM32G474xx)

#include "ctrl_loop.h"

#include <math.h>
#include "act_if.h"
#include "duty_guard.h"
#include "fast_log.h"
#include "ctrl_core.h"
#include "control_params.h"
#if ADM_USE_TOUCH_GATE
#include "force_sensor.h"
#endif
#include "load_cell.h"
#include "mid_level/mech.h"
#include "stm32g4xx_hal.h"

#define CTRL_TIM_TICK_HZ 1000000u   // [design] TIM7 count rate, same as C3's TIM6

// IWDG (RM0440): LSI 32 kHz / 32 = 1 ms per count.
#define IWDG_KEY_START   0xCCCCu
#define IWDG_KEY_ACCESS  0x5555u
#define IWDG_KEY_REFRESH 0xAAAAu
#define IWDG_PR_DIV32    3u
#define IWDG_RLR_MAX     4095u

// A bad setting stops the build.
_Static_assert(LOOP_RATE_HZ > 0, "LOOP_RATE_HZ must be > 0");
_Static_assert(PID_KP >= 0 && PID_KI >= 0, "gains must be >= 0");
_Static_assert(PID_DEADBAND_MM >= 0, "dead-band must be >= 0");
_Static_assert(PID_U_MAX > 0 && PID_U_MAX <= 1, "PID_U_MAX must be in (0, 1]");
_Static_assert(PID_U_START >= 0 && PID_U_START < PID_U_MAX, "PID_U_START must be in [0, PID_U_MAX)");
_Static_assert(PID_U_START_EXT > 0 && PID_U_START_EXT < PID_U_MAX, "PID_U_START_EXT must be in (0, PID_U_MAX)");
_Static_assert(X_CMD_MARGIN_MM >= 0, "margin must be >= 0");
_Static_assert(X_CMD_MIN_MM < X_CMD_MAX_MM, "target limits crossed");
_Static_assert(SAFE_X_RATE_MAX_MM_S > 0, "speed limit must be > 0");
_Static_assert(POT_FAULT_BAND_MM > 0, "pot fault band must be > 0");
_Static_assert(POT_FAULT_MIN_MM < X_CMD_MIN_MM && POT_FAULT_MAX_MM > X_CMD_MAX_MM, "pot fault window must contain the clamp");
_Static_assert(POT_FAULT_MIN_MM > POT_MM_FROM_RAW(0), "raw 0 (wiper to GND) must be a pot fault");
_Static_assert(POT_FAULT_MAX_MM < POT_MM_FROM_RAW(ADC_FULL_SCALE), "raw 4095 (wiper to VCC) must be a pot fault");
_Static_assert(ADM_K_F_N_RAD > 0 && ADM_WN_HZ > 0 && ADM_ZETA > 0, "admittance K, wn, zeta must be > 0");
_Static_assert(SAFE_THETA_REST_RAD < SAFE_THETA_MAX_RAD, "joint limits crossed");
_Static_assert(SAFE_F_MAX_N > 0, "force cutoff must be > 0");
_Static_assert(F_DEADBAND_N >= 0, "force dead-band must be >= 0");
_Static_assert(F_FULL_N > F_DEADBAND_N, "a normal press must be above the dead-band (else K <= 0)");
_Static_assert(SAFE_F_MAX_N > F_FULL_N, "a normal press must be below the cutoff");
_Static_assert(F_IDLE_MAX_N > 0 && F_IDLE_MAX_N < F_DEADBAND_N, "idle limit must be in (0, dead-band): else drift can start motion");
_Static_assert(PRESS_CAL_F_MIN_N > F_DEADBAND_N && PRESS_CAL_F_MAX_N < SAFE_F_MAX_N && PRESS_CAL_F_MIN_N < PRESS_CAL_F_MAX_N,
               "calibration press range must be above the dead-band (K > 0) and below the cutoff");
_Static_assert(F_FULL_N >= PRESS_CAL_F_MIN_N && F_FULL_N <= PRESS_CAL_F_MAX_N, "default F_FULL_N must be a valid calibration value");
_Static_assert(ADM_USE_TOUCH_GATE == 0 || ADM_USE_TOUCH_GATE == 1, "ADM_USE_TOUCH_GATE must be 0 or 1");
#if ADM_USE_TOUCH_GATE
_Static_assert(FSR_TOUCH_RAW > 0 && FSR_TOUCH_RAW < ADC_FULL_SCALE, "touch threshold must be inside the ADC range");
#endif
_Static_assert(SAFE_F_STALE_MS > FORCE_PERIOD_MS, "stale limit must be longer than one force period");
_Static_assert(SAFE_F_STALE_MS * LOOP_RATE_HZ / 1000.0f >= 1.0f, "stale limit shorter than one loop tick");
_Static_assert(DEMO_NO_DUTY_GUARD == 0 || DEMO_NO_DUTY_GUARD == 1, "DEMO_NO_DUTY_GUARD must be 0 or 1");
_Static_assert(DUTY_HEAT_MAX_MS >= 10000u, "duty bucket smaller than C3's 10 s");
_Static_assert(DUTY_RESUME_FRAC >= 0 && DUTY_RESUME_FRAC < DUTY_REST_FRAC && DUTY_REST_FRAC <= 1, "duty guard levels crossed");
_Static_assert(DUTY_REST_FRAC * DUTY_HEAT_MAX + DUTY_RETURN_ON_MS * DUTY_FILL_PER_MS < DUTY_HEAT_MAX,
               "duty guard: no reserve left for the return to rest before C3's OVERUSE fault");
_Static_assert(SESSION_OMEGA_REF_RAD_S > 0 && SESSION_OMEGA_REF_RAD_S <= SAFE_OMEGA_MAX_RAD_S,
               "session th_ref speed must be in (0, joint speed limit]");
_Static_assert(SESSION_REPS >= 1u, "session needs at least one rep");
_Static_assert(SESSION_HOLD_TOP_S >= 0 && SESSION_HOLD_BOTTOM_S >= 0, "session holds must be >= 0");
_Static_assert(SESSION_PRESS_MS >= FORCE_PERIOD_MS, "press time shorter than one load-cell sample");
_Static_assert(SESSION_ARRIVE_TOL_DEG > PID_DEADBAND_MM * MECH_SLOPE_MAX_DEG_PER_MM,
               "arrive tolerance inside the PI dead-band: a settled rod might never count as arrived");
_Static_assert(SESSION_REP_HEAT_MARGIN >= 1.0f, "rep heat margin must be >= 1 (headroom, not a discount)");
_Static_assert(AAN_F >= 0 && AAN_F < 1 && AAN_G > 0, "assist-as-needed: f in [0, 1), g > 0");
_Static_assert(AAN_A_MIN > 0 && AAN_A_MIN <= AAN_A_INIT && AAN_A_INIT <= 1, "assist-as-needed: 0 < a_min <= a_init <= 1");
_Static_assert(AAN_F_TARGET_N > 0 && AAN_HOLD_PRESS_MAX_S >= 0, "assist-as-needed: target > 0, extra hold >= 0");
_Static_assert(AAN_ENABLE == 0 || AAN_ENABLE == 1, "AAN_ENABLE must be 0 or 1");
_Static_assert(SESSION_TURN_COUNT_FRAC >= 0 && SESSION_TURN_COUNT_FRAC <= 1, "turn-around count fraction must be in [0, 1]");
_Static_assert(RESIST_WINDOW_S * LOOP_RATE_HZ >= 10.0f, "resistance window too short to average");
_Static_assert(RESIST_LAG_DEG > PID_DEADBAND_MM * MECH_SLOPE_MAX_DEG_PER_MM,
               "resistance lag inside the PI dead-band: a settled rod could look resisted");
_Static_assert(RESIST_MIN_PROGRESS_DEG > 0 && RESIST_MIN_PROGRESS_DEG < 0.5f * RESIST_SLOWEST_DEG,
               "resistance progress threshold must be under half the slowest normal progress");
_Static_assert(RESIST_KEEP_DEG > PID_DEADBAND_MM * MECH_SLOPE_MAX_DEG_PER_MM && RESIST_KEEP_DEG <= RESIST_LAG_DEG,
               "resistance keep gap must be above a settled rod's gap (PI dead-band) and <= the lag");
_Static_assert(RESIST_HOLD_S >= 0 && RESIST_MAX_IN_A_ROW >= 1u, "resistance hold >= 0, stop count >= 1");

static const pid_pos_params_t ctrl_params = {
    .x_min_mm = X_CMD_MIN_MM,
    .x_max_mm = X_CMD_MAX_MM,
    .kp = PID_KP,
    .ki = PID_KI,
    .deadband_mm = PID_DEADBAND_MM,
    .u_max = PID_U_MAX,
    .u_start = PID_U_START,
    .u_start_ext = PID_U_START_EXT,
    .rate_max_mm_s = SAFE_X_RATE_MAX_MM_S,
    .pot_min_mm = POT_FAULT_MIN_MM,
    .pot_max_mm = POT_FAULT_MAX_MM,
    .dt_s = 1.0f / LOOP_RATE_HZ,
};

static const force_in_params_t force_params = {
    .cutoff_n = SAFE_F_MAX_N,
};

static adm_params_t adm_params;             // th_d clamp needs the CAD table: filled in ctrl_init()
static uint32_t stale_max_ticks;            // SAFE_F_STALE_MS in loop ticks

static TIM_HandleTypeDef htim7;
static pid_pos_t pid;
static ctrl_core_t core;                    // admittance + session + resistance state (ctrl_core.c, pure)
static force_in_stale_t stale;
static bool ses_triggered;                  // set by ctrl_session_from_position()
static float prof_min_rad, prof_max_rad;    // copy of a READY profile (ctrl_set_profile)
static bool prof_ok;
static float f_full_n = F_FULL_N;           // person's full-press force (calibration press), default F_FULL_N
static bool f_full_measured;
static duty_guard_t duty;
static uint32_t duty_last_ms;
static uint32_t cycles_period;

static volatile ctrl_mode_t mode;
static volatile float target_mm = NAN;      // NaN = keep the last target
static volatile ctrl_fault_t fault;
static volatile actuator_fault_t act_fault;
static volatile force_in_fault_t force_fault;
static volatile bool running;
static volatile float last_x, last_u, last_f, last_f_cmd, last_theta_d;
static volatile bool last_touched;
static volatile bool last_duty_rest;
static volatile uint32_t last_duty_heat;
static volatile uint32_t cycles_last, cycles_max;
static volatile float last_theta_ref;

static void set_fault(ctrl_fault_t f)
{
    act_stop();
    uint32_t primask = __get_PRIMASK();     // keep the first cause, also when called from main
    __disable_irq();
    if (fault == CTRL_OK) {
        fault = f;
    }
    __set_PRIMASK(primask);
}

static void watchdog_start(void)
{
    uint32_t reload = (uint32_t)ceilf(SAFE_WDG_TIMEOUT_MS);
    reload = reload > IWDG_RLR_MAX ? IWDG_RLR_MAX : (reload < 1u ? 1u : reload);
    IWDG->KR = IWDG_KEY_START;
    IWDG->KR = IWDG_KEY_ACCESS;
    IWDG->PR = IWDG_PR_DIV32;
    IWDG->RLR = reload;
    while (IWDG->SR != 0u) {
    }
    IWDG->KR = IWDG_KEY_REFRESH;
}

bool ctrl_init(void)
{
    if (running) {
        return false;                       // re-init would clear a fault and re-arm
    }
    fault = CTRL_OK;
    act_fault = ACTUATOR_OK;
    force_fault = FORCE_IN_OK;
    act_init();
    // Our clamp is built from a copy of C3's placeholder cal (control_params.h section 5). If C3 changes
    // theirs, the clamp would no longer match C3's soft limits: refuse to run (review fix 2026-11-20).
    // C3's 5 % / 47 % are private to actuator.c and can't be checked here.
    if (actuator_cal_placeholder.raw_retracted != (uint16_t)ACT_PLACEHOLDER_RAW_RETRACTED ||
        actuator_cal_placeholder.raw_extended != (uint16_t)ACT_PLACEHOLDER_RAW_EXTENDED) {
        set_fault(CTRL_FAULT_CONFIG);
        return false;
    }
#if ADM_USE_TOUCH_GATE
    force_init(&force_cal_placeholder);     // FSR: touch only (raw count), its N table is not used
#endif
    load_cell_init(&load_cell_cal_placeholder);   // [source] C3 bench cal 21870 counts/N; tares now: disc EMPTY

    // th_d clamp (Helen, 2026-11-18): the tighter of the rod clamp (in joint angle) and 0-73 deg.
    // A crossed clamp makes adm_init() fail in ctrl_start().
    adm_params = (adm_params_t){
        .k_n_rad = ADM_K_F_N_RAD,
        .wn_rad_s = ADM_WN_RAD_S,
        .zeta = ADM_ZETA,
        .theta_min_rad = fmaxf(mech_theta_from_x(X_CMD_MIN_MM), SAFE_THETA_REST_RAD),
        .theta_max_rad = fminf(mech_theta_from_x(X_CMD_MAX_MM), SAFE_THETA_MAX_RAD),
        .dt_s = 1.0f / LOOP_RATE_HZ,
    };
    stale_max_ticks = (uint32_t)lroundf(SAFE_F_STALE_MS * LOOP_RATE_HZ / 1000.0f);

    CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;     // cycle counter for the overrun check
    DWT->CYCCNT = 0;
    DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
    cycles_period = (uint32_t)lroundf((float)SystemCoreClock / LOOP_RATE_HZ);

    act_pos_filter_reset();
    float x = act_pos_mm_update();
    last_x = x;
    if (!pid_pos_init(&pid, &ctrl_params, x)) {
        set_fault(CTRL_FAULT_PID);
        return false;
    }

    // Assumes the APB1 timer clock = SystemCoreClock, like C3's drivers.
    __HAL_RCC_TIM7_CLK_ENABLE();
    htim7.Instance = TIM7;
    htim7.Init.Prescaler = SystemCoreClock / CTRL_TIM_TICK_HZ - 1u;
    htim7.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim7.Init.Period = (uint32_t)lroundf((float)CTRL_TIM_TICK_HZ / LOOP_RATE_HZ) - 1u;
    htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_Base_Init(&htim7);
    HAL_NVIC_SetPriority(TIM7_DAC_IRQn, CTRL_IRQ_PRIORITY, 0);
    return true;
}

// Admittance / session setup at rod position x (mm). False = fault set (except: caller checks taring).
static bool force_mode_setup(ctrl_mode_t m, float x)
{
    // th_ref = th_d = rod angle now, clamped (Helen, 2026-11-20). Nothing moves at start, unless the
    // rod is outside the clamp (e.g. between C3's retract limit 5.83 mm and X_CMD_MIN 6.38 mm): then
    // it moves to the clamp edge, <= 0.55 mm at the 1.72 mm/s rate limit (review 2026-11-20).
    // Session: clamp = profile inside the hard clamp (can only narrow it), so a press never
    // passes the person's theta_max. A rod outside the profile moves to its edge at the rate limit.
    adm_params_t ap = adm_params;
    // K from this person's full-press force (calibration press) if measured, else F_FULL_N [derived, same formula
    // as ADM_K_F_N_RAD]. ctrl_set_f_full() keeps it inside [PRESS_CAL_F_MIN_N, PRESS_CAL_F_MAX_N], so K > 0.
    ap.k_n_rad = (f_full_n - F_DEADBAND_N) / ADM_THETA_RANGE_RAD;
    if (m == CTRL_MODE_SESSION) {
        ap.theta_min_rad = fmaxf(ap.theta_min_rad, prof_min_rad);
        ap.theta_max_rad = fminf(ap.theta_max_rad, prof_max_rad);
    }
    float th0 = mech_theta_from_x(x);
    if (!adm_init(&core.adm, &ap, th0)) {
        set_fault(CTRL_FAULT_ADM);
        return false;
    }
    if (m == CTRL_MODE_SESSION) {
        // [derived] first rep cost estimate (bucket units): rod travel out and back over the profile,
        // motor on at DUTY_ROD_SPEED_ON_MM_S, DUTY_FILL_PER_MS per ms on (drain while stopped ignored,
        // so it errs high). Replaced by the measured net rise after the first rep.
        const float rep_heat_init = 2.0f * fabsf(mech_x_from_theta(ap.theta_max_rad) -
                                                 mech_x_from_theta(ap.theta_min_rad)) /
                                    DUTY_ROD_SPEED_ON_MM_S * 1000.0f * (float)DUTY_FILL_PER_MS;
        const session_params_t sp = {
            .theta_min_rad = ap.theta_min_rad,
            .theta_max_rad = ap.theta_max_rad,
            .omega_ref_rad_s = SESSION_OMEGA_REF_RAD_S,
            .reps = SESSION_REPS,
            .hold_top_s = SESSION_HOLD_TOP_S,
            .hold_bottom_s = SESSION_HOLD_BOTTOM_S,
            .press_s = SESSION_PRESS_MS / 1000.0f,
            .arrive_tol_rad = SESSION_ARRIVE_TOL_RAD,
            .dt_s = 1.0f / LOOP_RATE_HZ,
#if DEMO_NO_DUTY_GUARD
            .heat_rest = 100.0f * (float)DUTY_HEAT_MAX,   // presentation build: every rep "fits", no duty wait
#else
            .heat_rest = DUTY_REST_FRAC * (float)DUTY_HEAT_MAX,   // [derived] same level as the guard
#endif
            .rep_heat_init = rep_heat_init,
            .rep_heat_margin = SESSION_REP_HEAT_MARGIN,
            .aan_f = AAN_F,
            .aan_g = AAN_G,
            .aan_f_target_n = f_full_measured ? f_full_n : AAN_F_TARGET_N,   // target = this person's press
            .aan_a_min = AAN_A_MIN,
            .aan_a_init = AAN_A_INIT,
            .aan_on = AAN_ENABLE != 0,
            .hold_press_max_s = AAN_HOLD_PRESS_MAX_S,
            .triggered = ses_triggered,
            .turn_count_frac = SESSION_TURN_COUNT_FRAC,
            .resist_hold_s = RESIST_HOLD_S,
            .resist_max = RESIST_MAX_IN_A_ROW,
        };
        const resist_params_t rp = {
            .window_s = RESIST_WINDOW_S,
            .lag_rad = RESIST_LAG_RAD,
            .min_progress_rad = RESIST_MIN_PROGRESS_RAD,
            .keep_rad = RESIST_KEEP_RAD,
            .dt_s = 1.0f / LOOP_RATE_HZ,
        };
        if (!session_init(&core.ses, &sp, th0) || !resist_init(&core.res, &rp)) {
            set_fault(CTRL_FAULT_SESSION);
            return false;
        }
    }
    ctrl_core_reset_history(&core);         // no press, F_cmd 0, last th_d = th_d now
    last_f_cmd = 0.0f;
    last_theta_d = core.adm.theta_d;
    last_theta_ref = core.adm.theta_ref;
    force_in_stale_init(&stale, control_get_F_count());
    return true;
}

bool ctrl_start(ctrl_mode_t m)
{
    if (fault != CTRL_OK || running) {
        return false;
    }
    if (m != CTRL_MODE_POSITION && m != CTRL_MODE_ADMITTANCE && m != CTRL_MODE_SESSION) {
        return false;
    }
    if (m == CTRL_MODE_SESSION && !prof_ok) {
        return false;                       // not a fault: set the profile first
    }
    // Restart at where the rod is now, so a rod moved by hand since init isn't driven back.
    act_pos_filter_reset();
    float x = act_pos_mm_update();
    last_x = x;
    target_mm = NAN;
    if (!pid_pos_init(&pid, &ctrl_params, x)) {
        set_fault(CTRL_FAULT_PID);
        return false;
    }
    last_f = 0.0f;
    last_f_cmd = 0.0f;
    last_touched = false;
    last_theta_d = 0.0f;
    last_theta_ref = 0.0f;
    if (m == CTRL_MODE_ADMITTANCE || m == CTRL_MODE_SESSION) {
        // Not a fault, just "not yet": the tare (~1.6 s after init) must finish and readings arrive.
        if (control_get_F_taring() || !control_get_F_alive() || !ctrl_force_idle_ok()) {
            return false;
        }
        if (!force_mode_setup(m, x)) {
            return false;
        }
    }
    duty_guard_init(&duty, DUTY_FILL_PER_MS, DUTY_HEAT_MAX, DUTY_REST_FRAC, DUTY_RESUME_FRAC);
    duty_last_ms = HAL_GetTick();           // C3's bucket is ~0 here: ctrl_start only from a fresh reset, motor off
    last_duty_rest = false;
    last_duty_heat = 0u;
    mode = m;
    watchdog_start();
    running = true;
    HAL_NVIC_EnableIRQ(TIM7_DAC_IRQn);
    HAL_TIM_Base_Start_IT(&htim7);
    return true;
}

bool ctrl_force_idle_ok(void)
{
    return force_in_idle_ok(control_get_F(), F_IDLE_MAX_N);
}

bool ctrl_retare(void)
{
    // A force mode faults on taring (offset changing under it), so only when force isn't read:
    // before ctrl_start, in position mode, or after a fault (motor already off).
    if (running && fault == CTRL_OK && mode != CTRL_MODE_POSITION) {
        return false;
    }
    // Position mode: only with the rod settled (ramp done, motor off), so a finger moving with the rod
    // can't load the disc during the 1.6 s average (review 2026-11-25).
    if (running && fault == CTRL_OK && (pid.x_r != pid.x_c || last_u != 0.0f)) {
        return false;
    }
    load_cell_tare();                       // main loop only, like load_cell_update()
    return true;
}

void ctrl_set_target_mm(float x_mm)
{
    target_mm = x_mm;
}

// Position -> session without a reset (the profile is set by jogging in position mode, and a reset
// would lose it). Also a new session after one is DONE. Keeps the PI and the duty guard as they are
// (C3's bucket is not 0 any more). th_ref = th_d = the angle of the ramped target now: no target jump.
bool ctrl_session_from_position(bool triggered)
{
    bool from_done = mode == CTRL_MODE_SESSION && core.ses.phase == SESSION_DONE;
    if (fault != CTRL_OK || !running || !(mode == CTRL_MODE_POSITION || from_done) || !prof_ok) {
        return false;
    }
    if (control_get_F_taring() || !control_get_F_alive() || !ctrl_force_idle_ok()) {
        return false;
    }
    HAL_NVIC_DisableIRQ(TIM7_DAC_IRQn);     // a few us; watchdog is 5 ms
    ses_triggered = triggered;
    bool ok = force_mode_setup(CTRL_MODE_SESSION, pid.x_r);
    if (ok) {
        target_mm = NAN;
        mode = CTRL_MODE_SESSION;
    }
    HAL_NVIC_EnableIRQ(TIM7_DAC_IRQn);
    return ok;
}

// Position -> admittance without a reset (Helen OK 2026-11-25), built like ctrl_session_from_position.
// Same start checks as ctrl_start(ADMITTANCE), plus [design 2026-11-25] the rod must be settled (ramp done,
// motor off; same test as ctrl_retare), so no half-done position move is handed over. Anchored at the
// ramped target x_r (= where the rod is when settled): th_ref = th_d = that angle, nothing jumps.
// Keeps the PI and the duty guard. Back to position: ctrl_position_from_admittance (hand off).
bool ctrl_admittance_from_position(void)
{
    if (fault != CTRL_OK || !running || mode != CTRL_MODE_POSITION) {
        return false;
    }
    if (pid.x_r != pid.x_c || last_u != 0.0f) {
        return false;                       // rod still moving
    }
    if (control_get_F_taring() || !control_get_F_alive() || !ctrl_force_idle_ok()) {
        return false;
    }
    HAL_NVIC_DisableIRQ(TIM7_DAC_IRQn);     // a few us; watchdog is 5 ms
    bool ok = false;
    // Re-check under the mask: the ISR may have moved the rod or faulted since the checks above.
    if (fault == CTRL_OK && mode == CTRL_MODE_POSITION && pid.x_r == pid.x_c && last_u == 0.0f) {
        ok = force_mode_setup(CTRL_MODE_ADMITTANCE, pid.x_r);
        if (ok) {
            target_mm = NAN;
            mode = CTRL_MODE_ADMITTANCE;
        }
    }
    HAL_NVIC_EnableIRQ(TIM7_DAC_IRQn);
    return ok;
}

static void hold_pid_here(void);

// Admittance -> position without a reset (Helen OK 2026-11-25). Only with the hand off the disc (idle |F|, the
// same check as every force-mode start), so a press being followed is never cut off. Holds the rod where it
// is (hold_pid_here: x_r = x_c = measured x, inside the dead-band -> motor off, coast <= ~0.5 mm, test B);
// the P8 isn't back-drivable, so it stays there. [design 2026-11-25] no "settled" wait: this only stops
// motion, and after a press the admittance can ease back to th_ref for a while. Keeps the PI and duty guard.
// Force isn't read in position mode (as usual); the next a / b / t runs every force start check again.
bool ctrl_position_from_admittance(void)
{
    if (fault != CTRL_OK || !running || mode != CTRL_MODE_ADMITTANCE) {
        return false;
    }
    if (control_get_F_taring() || !control_get_F_alive() || !ctrl_force_idle_ok()) {
        return false;
    }
    HAL_NVIC_DisableIRQ(TIM7_DAC_IRQn);     // a few us; watchdog is 5 ms
    bool ok = false;
    if (fault == CTRL_OK && mode == CTRL_MODE_ADMITTANCE) {     // re-check under the mask
        hold_pid_here();
        target_mm = NAN;
        mode = CTRL_MODE_POSITION;
        last_f = 0.0f;                      // status copies only (position mode shows 0, like ctrl_start)
        last_f_cmd = 0.0f;
        last_touched = false;
        last_theta_d = 0.0f;
        last_theta_ref = 0.0f;
        ok = true;
    }
    HAL_NVIC_EnableIRQ(TIM7_DAC_IRQn);
    return ok;
}

bool ctrl_set_profile(const profile_t *p)
{
    if ((running && mode == CTRL_MODE_SESSION && core.ses.phase != SESSION_DONE) || !profile_ready(p)) {
        return false;
    }
    prof_min_rad = p->theta_min;
    prof_max_rad = p->theta_max;
    prof_ok = true;
    return true;
}

bool ctrl_set_f_full(float f_n)
{
    // Same rule as the profile: not while a force mode uses K (only before start, in position mode, or DONE).
    bool force_running = running && fault == CTRL_OK &&
                         (mode == CTRL_MODE_ADMITTANCE || (mode == CTRL_MODE_SESSION && core.ses.phase != SESSION_DONE));
    if (force_running || !isfinite(f_n) || f_n < PRESS_CAL_F_MIN_N || f_n > PRESS_CAL_F_MAX_N) {
        return false;
    }
    f_full_n = f_n;
    f_full_measured = true;
    return true;
}

float ctrl_get_f_full(bool *measured)
{
    if (measured != NULL) {
        *measured = f_full_measured;
    }
    return f_full_n;
}

void ctrl_stop(void)
{
    set_fault(CTRL_FAULT_USER_STOP);
}

void ctrl_get_status(ctrl_status_t *out)
{
    // One consistent snapshot: mask only the control interrupt for the copy (a few us; watchdog
    // 5 ms). Re-enable only if it was on (before ctrl_start it must stay off).
    uint32_t irq_was_on = NVIC_GetEnableIRQ(TIM7_DAC_IRQn);
    NVIC_DisableIRQ(TIM7_DAC_IRQn);
    __DSB();
    __ISB();
    out->fault = fault;
    out->pid_fault = pid.fault;
    out->act_fault = act_fault;
    out->force_fault = force_fault;
    out->adm_fault = core.adm.fault;
    out->mode = mode;
    out->running = running;
    out->x_mm = last_x;
    out->target_mm = pid.x_r;              // the target being followed now (ramped)
    out->u = last_u;
    out->f_n = last_f;
    out->f_cmd_n = last_f_cmd;
    out->touched = last_touched;
    out->duty_rest = last_duty_rest;
    out->duty_heat_pct = (uint32_t)((uint64_t)last_duty_heat * 100u / DUTY_HEAT_MAX);
    out->theta_d_rad = last_theta_d;
    out->theta_ref_rad = last_theta_ref;
    out->session_phase = core.ses.phase;
    out->session_reps = core.ses.reps_done;
    out->session_assist = core.ses.a;
    out->session_last_assist = core.ses.last_a;
    out->session_last_effort_n = core.ses.last_effort_n;
    out->session_last_peak_rad = core.ses.last_peak_rad;
    out->session_aan_updates = core.ses.aan_updates;
    out->session_robot_top_rad = session_robot_top(&core.ses);
    out->session_triggered = core.ses.p.triggered;
    out->session_resist_total = core.ses.resist_total;
    out->session_no_count = core.ses.no_count;
    out->cycles_last = cycles_last;
    out->cycles_max = cycles_max;
    out->cycles_period = cycles_period;
    if (irq_was_on) {
        NVIC_EnableIRQ(TIM7_DAC_IRQn);
    }
}

// Resistance: stop pushing now. ctrl_core_step() already restarted the admittance at the measured angle
// (th_d = th_ref, rate 0); here the PI's followed target jumps back to where the rod is (no ramp left to
// run, integrator cleared). Only shortens the commanded travel.
static void hold_pid_here(void)
{
    // x_r = where the rod is, NOT clamped (like pid_pos_init): a clamped x_r outside the limits would be
    // an unramped step. x_c clamped: the ramp then brings x_r inside at the rate limit (review).
    pid.x_c = fminf(fmaxf(last_x, ctrl_params.x_min_mm), ctrl_params.x_max_mm);
    pid.x_r = last_x;
    pid.integ = 0.0f;
}

// Admittance mode: load-cell F -> checks -> shaping (dead-band; FSR touch if ADM_USE_TOUCH_GATE) -> th_d -> rod target.
// False = fault set, motor off.
// rest = duty guard resting: force checks still run, but F_cmd = 0, so th_d goes back to th_ref.
// Session mode: th_ref from session_step() first (press = last tick's shaped F > 0; one tick late is
// nothing next to the 200 ms press time); F_cmd = 0 also in the session's DUTY_WAIT and DONE.
static bool admittance_target(float *x_cmd_mm, bool rest)
{
    // Stale first: a frozen F still looks like a valid number to force_in_check().
    force_in_fault_t ff = force_in_stale_step(&stale, control_get_F_count(), stale_max_ticks);
    float f = control_get_F();
    last_f = f;
    if (ff == FORCE_IN_OK && control_get_F_taring()) {
        ff = FORCE_IN_FAULT_TARING;         // offset changing under us: don't trust F
    }
    if (ff == FORCE_IN_OK) {
        ff = force_in_check(f, control_get_F_saturated(), &force_params);
    }
    if (ff != FORCE_IN_OK) {
        force_fault = ff;
        set_fault(CTRL_FAULT_FORCE);
        return false;
    }
#if ADM_USE_TOUCH_GATE
    bool touched = force_in_touched(control_get_touch_raw(), FSR_TOUCH_RAW);
#else
    bool touched = true;                    // gate off (Helen 2026-11-20): load cell + dead-band only
#endif
    // Mid + high level: same pure code as the PC tests (ctrl_core.c).
    const ctrl_core_in_t in = {
        .f_n = f,
        .touched = touched,
        .rest = rest,
        .session = mode == CTRL_MODE_SESSION,
        .meas_rad = mech_theta_from_x(last_x),  // last tick's filtered x
        .heat = duty.heat,
        .deadband_n = F_DEADBAND_N,
    };
    ctrl_core_out_t out;
    ctrl_core_result_t r = ctrl_core_step(&core, &in, &out);
    if (out.hold) {
        hold_pid_here();
    }
    switch (r) {
    case CTRL_CORE_OK:
        break;
    case CTRL_CORE_FAULT_RESIST:
        set_fault(CTRL_FAULT_RESIST);           // motor off where it is (P8 holds unpowered)
        return false;
    case CTRL_CORE_FAULT_SESSION:
        set_fault(CTRL_FAULT_SESSION);
        return false;
    case CTRL_CORE_FAULT_ADM:
    default:
        set_fault(CTRL_FAULT_ADM);
        return false;
    }
    // Status copies only on the success path, as before the ctrl_core move (review 2026-11-25).
    last_touched = touched;
    last_f_cmd = core.last_f_cmd;
    last_theta_ref = core.adm.theta_ref;
    last_theta_d = out.theta_d;
    *x_cmd_mm = mech_x_from_theta(out.theta_d);
    return true;
}

static void ctrl_tick(void)
{
    uint32_t t0 = DWT->CYCCNT;

    if (fault == CTRL_OK) {
        // Duty guard: same inputs as C3's bucket (its duty before its update, ms from HAL_GetTick).
        uint32_t now_ms = HAL_GetTick();
        bool rest = duty_guard_step(&duty, now_ms - duty_last_ms, actuator_get_duty() != 0);
#if DEMO_NO_DUTY_GUARD
        rest = false;                       // presentation build only: heat still counted and shown, never rests
#endif
        duty_last_ms = now_ms;
        last_duty_rest = rest;
        last_duty_heat = duty.heat;
        actuator_update();                  // C3's checks, same context as act_set_output()
        actuator_fault_t af = actuator_get_fault();
        if (af != ACTUATOR_OK) {
            act_fault = af;
            set_fault(CTRL_FAULT_ACTUATOR);
        } else {
            float x_cmd = target_mm;
            if (mode == CTRL_MODE_POSITION && rest) {
                // Duty guard resting in position mode: freeze where the ramped target is now and drop
                // main's target, so nothing moves on until a new command after the rest.
                x_cmd = pid.x_r;
                target_mm = NAN;
            }
            bool ok = (mode == CTRL_MODE_POSITION) || admittance_target(&x_cmd, rest);
            if (ok) {
                float x = act_pos_mm_update();      // median of the last 5 pot readings
                float u = pid_pos_step(&pid, x_cmd, x);
                if (pid.fault != PID_POS_OK) {
                    set_fault(CTRL_FAULT_PID);
                    u = 0.0f;
                } else {
                    act_set_output(u, x);
                }
                last_x = x;
                last_u = u;
                // Duty actually sent (after the guard), a few stores; nothing unless armed.
                fast_log_push(act_pos_raw_last(), x, pid.x_r, (float)actuator_get_duty() / (float)ACTUATOR_DUTY_MAX);
            } else {
                last_u = 0.0f;
            }
        }
    }

    IWDG->KR = IWDG_KEY_REFRESH;            // refreshed only here

    uint32_t cyc = DWT->CYCCNT - t0;
    cycles_last = cyc;
    if (cyc > cycles_max) {
        cycles_max = cyc;
    }
    if (cyc > cycles_period) {
        set_fault(CTRL_FAULT_OVERRUN);
    }
}

void TIM7_DAC_IRQHandler(void)
{
    if (TIM7->SR & TIM_SR_UIF) {
        TIM7->SR = ~TIM_SR_UIF;
        ctrl_tick();
    }
}

// The startup default is an endless loop that leaves the PWM running.
void HardFault_Handler(void)
{
    act_hw_stop();
    while (1) {
    }
}

#endif
