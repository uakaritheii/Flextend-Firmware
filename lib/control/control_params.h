// Flextend control tunables: every gain, limit and rate in one place.
//
// Tags: [datasheet] [source] (link) [derived] (formula) [design] (who, why) [measurement] (bench test, date)
// [test input] [TBD] (who sets it).
// A TBD value is an undeclared name (TBD_...): code that uses it won't compile, and the error
// names the missing value. To fill one in, replace TBD_... with the number and change the tag.
// Units are in the names. Finger values are healthy-adult placeholders: results are check runs only.
// Mirrored in seniorproj/sims/flextend_params.py: change both.

#ifndef CONTROL_PARAMS_H
#define CONTROL_PARAMS_H

#define CTRL_PI 3.14159265358979f   // [derived] pi

// 1. Actuator: Actuonix P8-P, 50 mm, 50:1, 12 V, through an L298N (C3's lib/actuator)
//    https://cdn.robotshop.com/media/F/Fir/RB-Fir-259/pdf/actuonix-p8-datasheet.pdf
#define P8_STROKE_MM            50.0f   // [datasheet] C3 to confirm from the label (actuator.c:32-34)
#define P8_SPEED_NOLOAD_MM_S    30.0f   // [datasheet] check against the motor fit
#define P8_FORCE_MAX_N          35.0f   // [datasheet] far above finger forces: software force limit needed
#define P8_BACKDRIVE_N          10.0f   // [datasheet] holds position when unpowered
#define P8_BACKLASH_MM          0.3f    // [datasheet] a dead-band smaller than this may hunt
#define P8_DUTY_MAX             0.20f   // [datasheet] <= 20 % duty cycle (enforced by C3's driver)
#define P8_STALL_CURRENT_A      0.45f   // [source] https://www.robotshop.com/products/actuonix-p8-p-micro-linear-actuator-100mm-1651-12-volts
// PWM is 20 kHz, set in C3's actuator.c:12-13 [design, C3]. Not repeated here.

// 2. Pot -> rod position (PA1 = ADC2 ch 2, C3's driver)
#define ADC_FULL_SCALE          4095    // [derived] 12-bit ADC
// Two-point calibration, bench test B 2026-11-20 (Helen, calipers, exposed rod length; CONTROL_LOG.md).
// mm = stroke from the P8's physical end (7 mm exposed rod). 80.1 counts/mm -> 50 mm = 4005 counts.
// Control code only (act_if.c). C3's driver keeps its placeholder cal, so its soft limits don't move
// (Helen 2026-11-20); a cal through 0 mm would need raw -78, which C3's uint16 struct can't hold.
#define POT_CAL_RAW_A           371     // [measurement] median of 15, at C3's retract limit
#define POT_CAL_MM_A            5.6f    // [measurement] 12.6 mm exposed - 7 mm at the physical end
#define POT_CAL_RAW_B           1940    // [measurement] median of 15, at C3's extend limit
#define POT_CAL_MM_B            25.2f   // [measurement] 32.2 mm exposed - 7 mm
#define POT_MM_PER_COUNT        ((POT_CAL_MM_B - POT_CAL_MM_A) / (float)(POT_CAL_RAW_B - POT_CAL_RAW_A))  // [derived] 0.01249 mm (80.1 counts/mm)
#define POT_MM_FROM_RAW(raw)    (POT_CAL_MM_A + ((float)(raw) - (float)POT_CAL_RAW_A) * POT_MM_PER_COUNT)  // [derived]

// 3. Low-level position loop (lib/control/low_level): PI, no D term (Helen, 2026-11-18: try PI
//    first; the 50:1 P8 damps itself). If D is added later, filter the pot before it.
#define LOOP_RATE_HZ            1000.0f               // [design] C3's requirement: >= 1 kHz, jitter <= 10 us (2026-11-18)
#define CTRL_IRQ_PRIORITY       2                     // [design] below force DMA (1), above SysTick (15)
// 2026-11-25 (step 2.2, test/test_rod_model, check run on a test-B rod model): the loop is a dead-band
// on/off controller in practice. Kp 0.25-4 /mm changes the ramp lag only 0.31-0.35 mm; the I term changes
// nothing once each direction has its measured start duty, so it is off. The motor fit for tuning was
// rejected (CONTROL_LOG 2026-11-20), so nothing here depends on it.
#define PID_KP                  0.5f    // [design] 2026-11-25: full duty at 1.2 mm error (4x dead-band). Model sweep: Kp
                                        // barely matters (lag 0.31-0.35 mm for 0.25-4); the lower end keeps duty gentle
#define PID_KI                  0.0f    // [design] 2026-11-25: off. Was 0.5 (untuned). Model: no change in lag, hold or
                                        // settling with the per-direction start duty; one less unjustified number
#define PID_DEADBAND_MM         0.30f   // [derived] max(3 sigma pot = 0.06 mm, P8_BACKLASH_MM 0.3), test B 2026-11-20, Helen OK
#define PID_U_START             0.49f   // [measurement] retract start-up duty in test B (0.49-0.51):
                                        // minimum-duty compensation in pid_pos (Helen OK 2026-11-20). Lowest value so it never overdrives.
#define PID_U_START_EXT         0.55f   // [measurement] extend start-up duty in test B (0.55, 0.55). 2026-11-25: with one shared
                                        // 0.49 a small extend error gave ~0.52 and waited (model: extend lag 0.58 -> 0.31 mm)
#define PID_U_MAX               0.60f   // [derived] lowest tested duty that moves both ways (start-up 0.49-0.55), coast
                                        // <= 0.47 mm; 0.7+ coasts 1-4.7 mm. Test B 2026-11-20, Helen OK.
// ~6.5 mm/s at 0.60 (test B). Without PID_U_START the PI output below ~0.5 did not move the rod (start-stop
// motion on the board, 2026-11-20).
// The target speed limit SAFE_X_RATE_MAX_MM_S is in section 9.
// The motor model for tuning (K_v, tau_m, u_dead) lives in the sims only (flextend_params.py).

// 4. Mechanism: rod x (mm) -> finger flexion theta (deg), Fusion CAD (Helen, 2026-11-18).
//    theta = 25 deg - CAD link angle. Linear interpolation both ways. To confirm: link angle =
//    MCP angle (C2), and CAD 0 mm = pot 0 mm (C3 calibration test 1).
#define MECH_TABLE_N            11      // [derived] number of points
#define MECH_TABLE_X_MM         { 2.977f, 5.0f, 7.5f, 10.0f, 12.5f, 15.0f, 17.5f, 20.0f, 22.5f, 25.0f, 25.59f }  // [source] Fusion CAD
#define MECH_TABLE_THETA_DEG    { 0.0f, 10.0f, 20.0f, 30.0f, 38.0f, 46.0f, 54.0f, 63.0f, 71.0f, 80.0f, 82.0f }  // [derived] 25 - CAD link angle
#define MECH_X_STRAIGHT_MM      2.977f  // [design] team, CAD: finger straight
#define MECH_X_FLEXED_MM        25.59f  // [design] team, CAD: fully flexed (82 deg), above C3's extend limit

// 5. Rod limits (P3). The command clamp and both position guards use the overlap of Helen's CAD range
//    (MECH_X_STRAIGHT_MM .. MECH_X_FLEXED_MM) and C3's soft limits, moved inward by a margin
//    (Helen 2026-11-18; overlap with C3's limits 2026-11-20). Margin >= max(dead-band + 3 sigma, coast).
//    ASSUMPTION (Helen 2026-11-20, option A, C2 to confirm): CAD mm = pot mm (0 = P8 physical end).
//    Then CAD straight (2.977 mm) is below C3's retract limit (5.8 mm): the demo reaches ~15-73 deg.
// C3's driver soft limits: % of ITS placeholder cal (205..3890 raw, actuator.c:35), converted to mm with
// the measured cal above. C3's raw_at_pct() uses integer maths (389 / 1936); the float here differs < 1 count.
#define ACT_PLACEHOLDER_RAW_RETRACTED 205.0f   // [source] C3, actuator.c:35 (what act_init() passes C3)
#define ACT_PLACEHOLDER_RAW_EXTENDED  3890.0f  // [source] C3, actuator.c:35
#define ACT_RETRACT_LIMIT_PCT   5.0f    // [source] C3, actuator.c:18
#define ACT_EXTEND_LIMIT_PCT    47.0f   // [source] C3, actuator.c:19
#define ACT_LIMIT_RAW(pct)      (ACT_PLACEHOLDER_RAW_RETRACTED + (ACT_PLACEHOLDER_RAW_EXTENDED - ACT_PLACEHOLDER_RAW_RETRACTED) * (pct) / 100.0f)  // [derived]
#define ACT_RETRACT_LIMIT_MM    POT_MM_FROM_RAW(ACT_LIMIT_RAW(ACT_RETRACT_LIMIT_PCT))  // [derived] 5.83 mm (raw 389)
#define ACT_EXTEND_LIMIT_MM     POT_MM_FROM_RAW(ACT_LIMIT_RAW(ACT_EXTEND_LIMIT_PCT))   // [derived] 25.16 mm (raw 1937)
#define X_CMD_MARGIN_MM         0.55f   // [derived] max(0.30 + 3 sigma 0.06, coast at 0.60 = 0.47 + 0.06), test B, Helen OK
// Pot fault window (review fix, Helen OK 2026-11-20): with the measured cal, raw 0 (wiper to GND) reads
// 0.97 mm, so the old "outside 0..50 mm" check could not fire on the low side. Now: x outside C3's
// soft limits +- a band -> pot fault. Raw 0 (0.97 mm) and raw 4095 (52 mm) both fault.
#define POT_FAULT_BAND_MM       2.5f    // [design] Helen OK: max pot spike 1.9 mm (155 counts, test B) + coast at
                                        // U_MAX 0.47 mm, rounded up. Can shrink once the pot is median-filtered.
#define POT_FAULT_MIN_MM        (ACT_RETRACT_LIMIT_MM - POT_FAULT_BAND_MM)  // [derived] 3.33 mm
#define POT_FAULT_MAX_MM        (ACT_EXTEND_LIMIT_MM + POT_FAULT_BAND_MM)   // [derived] 27.66 mm
#define CTRL_FMAX(a, b)         ((a) > (b) ? (a) : (b))
#define CTRL_FMIN(a, b)         ((a) < (b) ? (a) : (b))
#define X_CMD_MIN_MM            (CTRL_FMAX(MECH_X_STRAIGHT_MM, ACT_RETRACT_LIMIT_MM) + X_CMD_MARGIN_MM)  // [derived] 6.38 mm
#define X_CMD_MAX_MM            (CTRL_FMIN(MECH_X_FLEXED_MM, ACT_EXTEND_LIMIT_MM) - X_CMD_MARGIN_MM)    // [derived] 24.61 mm

// 6. Finger model, MCP: tau = J th'' + b th' + k_p th - tau_user (Tsakonas 2023, Eq. 10,
//    https://doi.org/10.1049/htl2.12070). Placeholders until measured on users.
//    Not used by the control while the force sensor is a separate pad (Helen, 2026-11-20):
//    the finger is not in the force path. Comes back when the sensor is on the finger.
#define FINGER_KP_NOM_NM_RAD    0.0366f   // [source] Tsakonas 2023 Table 7
#define FINGER_KP_STIFF_NM_RAD  0.21f     // [source] top of 0.016-0.21, https://www.frontiersin.org/articles/10.3389/fbioe.2020.592637/full
#define FINGER_B_NMS_RAD        0.0011f   // [source] Tsakonas 2023 Table 8 scaling law
#define FINGER_J_KGM2           5.54e-5f  // [derived] 3 cylinders + parallel-axis theorem

// 7. Mid level: FORCE-TO-ANGLE map in admittance form (2026-11-25 naming: the disc is NOT between finger and
//    device, so this is a command from a press, not interaction admittance; it becomes admittance when the
//    planned finger sensor is in the force path). Force = load cell on a bench disc (knuckle press),
//    touch gate = FSR, OFF since 2026-11-20 (Helen: no FSR for now; ADM_USE_TOUCH_GATE). Shaping:
//      F_cmd = max(0, F - F_DEADBAND_N)                       (gate off: force_in_shape with touched = true)
//      F_cmd = touched ? max(0, F - F_DEADBAND_N) : 0          (gate on)
//      M_F th_d'' + B_F th_d' + K_F (th_d - th_ref) = F_cmd
//    Press = F > 0 = flex = extend the rod. Lifted hand (or no touch, gate on) -> F_cmd = 0 -> back
//    to th_ref. Gate off: a hand RESTING on the disc above the dead-band flexes the finger.
//    M_F and B_F are computed at run time from K (assist-as-needed changes K).
//    F values from bench test A (2026-11-20, one session, Helen's hand): demo values, not general.
#define ADM_WN_HZ               1.0f    // [design] Helen. Reason (2026-11-25): it smooths the load cell's 10 Hz steps into a
                                        // continuous target: a critically damped 2nd order at 1 Hz passes 10 Hz at
                                        // ~1/(1 + (10/1)^2) = 1 % [derived]. Faster than the rod anyway (rod ~10 s, th_d < 1 s).
#define ADM_ZETA                1.0f    // [design] Helen: critically damped (no overshoot past what the press asks)
#define ADM_THETA_RANGE_RAD     (SAFE_THETA_MAX_RAD - SAFE_THETA_REST_RAD)  // [derived] 73 deg = 1.274 rad
#define F_DEADBAND_N            0.5f    // [design] Helen 2026-11-20 ("move with less force"): >> noise 0.002 N and drift 0.024 N (test A),
                                        // below any deliberate press. Was 4.0 N (above resting hand weight). Kept at 0.5 N with the
                                        // touch gate off (Helen 2026-11-20, option 1 of 3): hand OFF the disc between presses, or tare
                                        // with the hand resting.
#define F_FULL_N                2.5f    // [design] Helen 2026-11-20: full flexion at a light press (~250 g). Was 5.95 N (test A press)
#define F_IDLE_MAX_N            (0.5f * F_DEADBAND_N)  // [design] 2026-11-25: admittance/session start is refused unless the
                                        // resting reading |F| < this (re-tare with key z). 0.25 N keeps >= 0.25 N between the
                                        // idle reading and the start of motion; ~10x the test A drift 0.024 N. Idle reached
                                        // 0.46 N in logs 210559/214845 (tare drift): that start would now be refused.
#define ADM_USE_TOUCH_GATE      0       // [design] Helen 2026-11-20: FSR not used for intent for now. 1 = gate back on
#define FSR_TOUCH_RAW           1000    // [derived] untouched <= 18 raw, touched >= 3004 raw (test A), Helen OK. Gate on only
#define ADM_K_F_N_RAD           ((F_FULL_N - F_DEADBAND_N) / ADM_THETA_RANGE_RAD)  // [derived] 1.57 N/rad: 73 deg at F_FULL_N, ~36.5 deg per N above the dead-band
#define ADM_WN_RAD_S            (2.0f * CTRL_PI * ADM_WN_HZ)                // [derived] 6.28 rad/s
#define ADM_M_F(K)              ((K) / (ADM_WN_RAD_S * ADM_WN_RAD_S))      // [derived] M_F = K/wn^2; 0.0398 N s^2/rad at K_F 1.57
#define ADM_B_F(K)              (2.0f * ADM_ZETA * (K) / ADM_WN_RAD_S)     // [derived] B_F = 2 zeta sqrt(K M_F) = 2 zeta K/wn; 0.500 N s/rad at K_F 1.57
// Calibration press (high_level/press_cal, 2026-11-25): F_full per person replaces F_FULL_N for K (and the
// assist-as-needed target) once measured; F_FULL_N stays the default until then. RAM only, like the profile.
#define PRESS_CAL_WINDOW_MS     4000u   // [design] long enough for one press and release at the load cell's 10/s
#define PRESS_CAL_PLATEAU_FRAC  0.5f    // [design] readings >= half the peak = the steady part of the press
#define PRESS_CAL_MIN_SAMPLES   3u      // [design] >= 0.3 s on the plateau (3 load-cell readings): a tap is refused
#define PRESS_CAL_F_MIN_N       (2.0f * F_DEADBAND_N)  // [design] 1.0 N: at least half of the press is above the dead-band
#define PRESS_CAL_F_MAX_N       (0.5f * SAFE_F_MAX_N)  // [design] 13.35 N: a normal press stays 2x below the force cutoff

// 8. High level: assist-as-needed in the session (2026-11-20). Robot share a_j of the person's range:
//    robot top = theta_min + a_j (theta_max - theta_min); presses (admittance) take the finger the rest
//    of the way to theta_max. After each rep:  a_{j+1} = clamp(f a_j + g e_j, AAN_A_MIN, 1),
//    e_j = (AAN_F_TARGET_N - mean shaped F during rod-out + max hold) / AAN_F_TARGET_N, clamped to [-1, 1]
//    (effort from the pad, Helen option b). Forgetting-factor rule as in Emken/Reinkensmeyer-style
//    assist-as-needed, https://bme.unc.edu/wp-content/uploads/sites/917/2023/09/Optimizing_Compliant_Model-Based_Robotic_Assistance_to_Promote_Neurorehabilitation.pdf
//    With g = 1 - f: no effort (e = 1) keeps a = 1 (robot does it all); effort at target (e = 0) takes
//    a down by (1 - f) per rep to AAN_A_MIN; half effort settles at a = 0.5.
//    Replaces the earlier K-adapting draft (K, g per rad, K_min, K_max): not used anywhere.
#define THETA_TARGET_RAD        (60.0f * CTRL_PI / 180.0f)  // [source] inside 33-73 deg functional MCP range (Hume 1990)
#define T_MOVE_S                3.0f    // [test input] minimum-jerk move, https://pubmed.ncbi.nlm.nih.gov/4020415/
// 2026-11-25: OFF by default. The "effort" is a press on a separate disc, not finger effort, and the motor does
// all the finger motion either way, so lowering the robot share doesn't withdraw physical help; the cited rule
// adapts from tracking error, not a pad force. Triggered mode (session) is the defended active mode until the
// planned finger-to-device force sensor exists. 1 = experimental "adaptive range" (all values below apply).
#define AAN_ENABLE              0       // [design] 2026-11-25 (delegated; to confirm with the advisor)
#define AAN_F                   0.9f    // [design] Helen, draft, to discuss with advisor: forgetting factor
#define AAN_G                   (1.0f - AAN_F)  // [derived] so e = 1 every rep keeps a at 1 (steady state g/(1 - f) = 1)
#define AAN_F_TARGET_N          F_FULL_N  // [design] 2026-11-20: the light press that already means full flexion
                                          // (2.5 N, Helen). Change with the advisor / patient data
#define AAN_A_MIN               0.3f    // [design] 2026-11-20: the robot always drives at least 30 % of the range
#define AAN_A_INIT              1.0f    // [design] 2026-11-20: first rep fully robot-driven (no effort known yet)
#define AAN_HOLD_PRESS_MAX_S    5.0f    // [design] 2026-11-20: max hold waits up to this long while the person still
                                        // presses below max (rod at 1.72 mm/s covers ~8.6 mm in 5 s)

// 9. Safety limits. Never loosen one without a plan, Helen's OK and a log entry.
//    The four joint/force limits below are ENGINEERING choices from published references for a
//    prototype tested on healthy volunteers (Helen, 2026-11-18). Not medically validated.
#define SAFE_THETA_REST_RAD     0.0f      // [design] Helen: P1 anatomical MCP >= 0; theta is measured from CAD straight (assumption a)
#define SAFE_THETA_MAX_RAD      (73.0f * CTRL_PI / 180.0f)  // [design] Helen: top of 33-73 deg functional MCP range (Hume 1990)
#define SAFE_F_MAX_N            26.7f     // [derived] 2 x hardest press 13.34 N (test A 2026-11-20), Helen OK. Was 2.45 N (FSR).
// Force cutoff: raw load-cell F > SAFE_F_MAX_N -> fault, motor off, touched or not. It guards the INPUT
// (leaned on, knocked, loose wire), not the finger (the disc is a command, not in the finger's force
// path). Above C3's calibrated range (610 g = 5.98 N): C3 asked for 1-3 kg points. Finger protection =
// rod limits (section 5), 73 deg clamp on th_d, speed limit, C3's stall check, pot fault, watchdog.
#define SAFE_OMEGA_MAX_RAD_S    (508.0f / 60.0f * CTRL_PI / 180.0f)  // [design] Helen: 508 deg/min = 8.5 deg/s, fastest hand CPM setting, https://patents.google.com/patent/US5683351
// Joint speed limit applied as a rod speed limit on the low-level target (Helen, 2026-11-18).
// The steepest table segment (first one) moves the joint most per mm, so theta' <= omega_max everywhere.
#define MECH_SLOPE_MAX_DEG_PER_MM (10.0f / (5.0f - 2.977f))   // [derived] 4.94 deg/mm, first segment of MECH_TABLE (test checks it is the max)
#define SAFE_X_RATE_MAX_MM_S    (SAFE_OMEGA_MAX_RAD_S * 180.0f / CTRL_PI / MECH_SLOPE_MAX_DEG_PER_MM)  // [derived] 1.72 mm/s
#define SAFE_REST_MIN_S        (T_MOVE_S * (1.0f / P8_DUTY_MAX - 1.0f))  // [derived] 12 s rest after a 3 s move
// F checks (force_in_check, Helen 2026-11-20): not finite or load_cell_is_saturated() -> fault.
// The FSR trust limit is gone (load cell has a real saturation flag), and F < 0 is NOT a fault: it is
// shaped to 0 (hand lifted after a tare). Both loosened with Helen's OK, 2026-11-20.
// Start of admittance mode is refused while the load cell is taring or not alive.
#define FORCE_PERIOD_MS         100.0f    // [source] HX711 at 10 samples/s (RATE pin low, C3 handoff); measured 10-11/s (test A)
#define SAFE_F_STALE_MS         (2.0f * FORCE_PERIOD_MS)  // [design] Helen 2026-11-20: F not updated for 2 force periods -> fault (200 ms;
                                                          // C3's load_cell_alive() allows 500 ms)
#define SAFE_WDG_TIMEOUT_MS     (5.0f * 1000.0f / LOOP_RATE_HZ)  // [derived] [design, Helen OK 2026-11-18: 5 loop periods]
// Duty guard (low_level/duty_guard, Helen OK 2026-11-20): a copy of C3's 20 % duty bucket. Above
// DUTY_REST_FRAC full, admittance ignores force (F_cmd = 0) and the rod returns to rest; force comes
// back below DUTY_RESUME_FRAC. Stops C3's OVERUSE fault leaving the finger flexed. C3's fault stays
// as the backstop. C3's two constants are private to actuator.c and can't be checked at build time.
#define DUTY_FILL_PER_MS        4u      // [source] C3, actuator.c HEAT_FILL_PER_MS (P8 rated 20 %). The 25 % demo
                                        // override (2026-11-20) was removed 2026-11-25: no datasheet value above 20 %.
#ifdef ACT_HEAT_MAX_MS
#define DUTY_HEAT_MAX_MS        (0u + (ACT_HEAT_MAX_MS))  // [design] presentation build only: same -D as C3's actuator.c
#else
#define DUTY_HEAT_MAX_MS        10000u  // [source] C3, actuator.c: full = 10 s nonstop
#endif
#define DUTY_HEAT_MAX           (DUTY_HEAT_MAX_MS * DUTY_FILL_PER_MS)
// Presentation build (control.ini [env:control_demo], Helen + C3 OK 2026-11-26, "change back later"):
// DEMO_NO_DUTY_GUARD 1 = the guard never rests the motor and the session never waits for duty; C3's bucket
// 120 s (ACT_HEAT_MAX_MS) is then the only duty stop (motor off where it is, RESET). P8 can run above its
// 20 % rating there. Every other build: 0.
#ifndef DEMO_NO_DUTY_GUARD
#define DEMO_NO_DUTY_GUARD      0
#endif
#define DUTY_REST_FRAC          0.50f   // [design] Helen 2026-11-20: leaves 50 % for the return
#define DUTY_RESUME_FRAC        0.20f   // [design] Helen 2026-11-20: 50 -> 20 % = 12 s with the motor off
#define DUTY_ROD_SPEED_ON_MM_S  3.8f    // [measurement] rough: rod travel / motor-on time from 200 ms samples, log
                                        // 261120-201132 (3.8 admittance, 4.4 position). Lower value = bigger reserve.
#define DUTY_RETURN_ON_MS       ((X_CMD_MAX_MM - X_CMD_MIN_MM) / DUTY_ROD_SPEED_ON_MM_S * 1000.0f)  // [derived] 4.8 s:
                                        // motor-on time to return over the whole clamp (drain while stopped ignored)
// Low-level checks kept simple (Helen, 2026-11-18):
//   pot fault = position NaN or outside POT_FAULT_MIN_MM..POT_FAULT_MAX_MM (section 5; was 0..50 mm);
//   jam / pot stuck = C3's stall check (actuator.c:21-23); one position guard, in act_if.c.

// 10. Therapy session (high_level/). Patient profile = one person's [theta_min, theta_max], set by
//     jogging, RAM only (Helen 2026-11-20). It can only narrow the hard range (admittance clamp,
//     4.52-73.00 deg), never widen it.
#define JOG_STEP_DEG            2.0f    // [design] 2026-11-20: must be > PID_DEADBAND_MM x
                                        // MECH_SLOPE_MAX_DEG_PER_MM = 1.48 deg, or a step may not move the rod
#define PROFILE_MIN_SPAN_DEG    10.0f   // [design] 2026-11-20: placeholder; smallest
                                        // range worth a rep. Change with the advisor / first patient data
#define JOG_STEP_RAD            (JOG_STEP_DEG * CTRL_PI / 180.0f)          // [derived]
#define PROFILE_MIN_SPAN_RAD    (PROFILE_MIN_SPAN_DEG * CTRL_PI / 180.0f)  // [derived]
// Session (high_level/session): automated reps move th_ref; the admittance runs around it, clamped
// to the profile. A press turns a return around; reps count at theta_max.
#define SESSION_OMEGA_REF_RAD_S SAFE_OMEGA_MAX_RAD_S  // [design] Helen 2026-11-20: 8.5 deg/s. Hand CPM range
                                        // 150-440 deg/min = 2.5-7.3 deg/s (Kinetec Maestra manual,
                                        // https://cdn.shopify.com/s/files/1/2625/2180/files/Kinetec_Maestra_Table_Top_Hand_Wrist_CPM_Operations_Manual.pdf).
                                        // At the limit a press can't make the rod faster while flexing.
#define SESSION_REPS            10u     // [test input] TBD with the advisor
#define SESSION_HOLD_TOP_S      2.0f    // [test input] TBD with the advisor (CPM pauses 0-900 s, Kinetec manual)
#define SESSION_HOLD_BOTTOM_S   1.0f    // [test input] TBD with the advisor
#define SESSION_PRESS_MS        (2.0f * FORCE_PERIOD_MS)  // [design] 2026-11-20: 2 load-cell samples above the
                                        // dead-band (200 ms) turn a return around; 1 sample could be a bump
#define SESSION_ARRIVE_TOL_DEG  2.0f    // [derived] measured angle within this of an end = arrived; > PI dead-band
                                        // 0.30 mm x steepest 4.94 deg/mm = 1.48 deg, so a settled rod always counts
#define SESSION_ARRIVE_TOL_RAD  (SESSION_ARRIVE_TOL_DEG * CTRL_PI / 180.0f)  // [derived]
// Duty gate: a rep starts only if bucket + rep estimate x margin stays below the guard's rest level,
// so rests fall between reps with the finger straight (Helen 2026-11-20). First estimate is
// derived from the profile range in ctrl_loop.c; then the net rise of the last rep is used.
#define SESSION_REP_HEAT_MARGIN 1.2f    // [design] 2026-11-20: the net rise per rep varies with presses;
                                        // 20 % headroom over the last rep's cost
#define SESSION_TURN_COUNT_FRAC 0.5f    // [design] 2026-11-20: a press that turns a return around starts a counted rep
                                        // only if the finger came down >= half of (robot top - min). Board log 222507:
                                        // a press 0.1 s into the return counted a rep 0.35 s later.
// Triggered mode (bench key t): every rep waits at min for a press (no SESSION_HOLD_BOTTOM_S timer).
// Chosen when the session starts, no constant.
// Resistance check (high_level/resist): the rod stops following the commanded angle th_d. Robot holds where
// the finger is (force off) for RESIST_HOLD_S, then goes back to min; that rep doesn't count.
// RESIST_MAX_IN_A_ROW events with no counted rep between -> fault, motor off (therapist checks the hand).
// Not tested with a finger: all values below are first guesses to tune on the board.
#define MECH_SLOPE_MIN_DEG_PER_MM 3.2f  // [derived] flattest MECH_TABLE segment (8 deg / 2.5 mm: 10-17.5 and 20-22.5 mm);
                                        // test_mech checks it is the min
#define RESIST_WINDOW_S         0.5f    // [design] 2026-11-20: window for the mean angle; 500 samples smooth pot noise
                                        // and start-stop. Two windows (~1 s) to fire
#define RESIST_LAG_DEG          (2.0f * SESSION_ARRIVE_TOL_DEG)  // [design] 2026-11-20: 4 deg; command this far ahead
                                        // = rod should be moving (a settled rod is within 1.48 deg)
#define RESIST_SLOWEST_DEG      (SAFE_X_RATE_MAX_MM_S * MECH_SLOPE_MIN_DEG_PER_MM * RESIST_WINDOW_S)  // [derived] 2.75 deg:
                                        // slowest normal progress per window (rod at its speed limit, flattest segment)
#define RESIST_MIN_PROGRESS_DEG 1.0f    // [design] 2026-11-20: < half of RESIST_SLOWEST_DEG (asserted), so normal motion
                                        // never fires; rod slowed to < ~36 % of its limit fires
#define RESIST_KEEP_DEG         (0.7f * RESIST_LAG_DEG)  // [design] review 2026-11-20: hysteresis, 2.8 deg. Once counting,
                                        // keep counting down to this gap (start-stop swings the gap ~1.5 deg). Above a settled
                                        // rod's same-side gap, 0.30 mm dead-band x 4.94 = 1.48 deg (asserted); coast overshoots
                                        // to the other side, which resets the windows
#define RESIST_HOLD_S           2.0f    // [design] 2026-11-20: let the hand relax before going back to min
#define RESIST_MAX_IN_A_ROW     3u      // [design] 2026-11-20: 3 resisted attempts without a counted rep -> stop
#define RESIST_LAG_RAD          (RESIST_LAG_DEG * CTRL_PI / 180.0f)           // [derived]
#define RESIST_KEEP_RAD         (RESIST_KEEP_DEG * CTRL_PI / 180.0f)          // [derived]
#define RESIST_MIN_PROGRESS_RAD (RESIST_MIN_PROGRESS_DEG * CTRL_PI / 180.0f)  // [derived]

// 11. Progressive spring mode (high_level/spring, 2026-12-02, advisor idea via Helen). Active mode: anchor at the
// profile's theta_min, the person's press bends the finger against a virtual spring that gets stiffer as they
// get stronger (like adding weight). Sim: seniorproj/sims/sc47_progressive_spring.py (check run, made-up people).
//    F_full = SPRING_F_START_FRAC x calibration press x SPRING_STEP^level, kept in [PRESS_CAL_F_MIN_N, PRESS_CAL_F_MAX_N]
//    K      = (F_full - F_DEADBAND_N) / (profile theta_max - theta_min)    [derived; F_full = press that reaches their max]
// After each set of SPRING_REPS_PER_SET tries: >= SPRING_UP_REPS reached -> level + 1; < SPRING_DOWN_REPS -> level - 1.
// All [design] values below are placeholders Helen OK'd 2026-12-02 (to confirm with the advisor).
#define SPRING_STEP             1.10f   // [design] Helen 2026-12-02: +10 % per level, like adding a plate
#define SPRING_F_START_FRAC     0.60f   // [design] Helen 2026-12-02: level 0 = 60 % of the calibration press
#define SPRING_LEVEL_MIN        (-10)   // [design] 2026-12-02: 1.10^-10 = 0.39; the F_full caps usually bind first
#define SPRING_LEVEL_MAX        20      // [design] 2026-12-02: 1.10^20 = 6.7
#define SPRING_REPS_PER_SET     10u     // [design] Helen 2026-12-02
#define SPRING_UP_REPS          8u      // [design] Helen 2026-12-02: >= 8 of 10 reached -> heavier
#define SPRING_DOWN_REPS        5u      // [design] Helen 2026-12-02: < 5 of 10 reached -> lighter
#define SPRING_SETS             3u      // [design] 2026-12-02 (Claude, delegated): sets per session, then DONE
#define SPRING_REACH_FRAC       0.90f   // [design] Helen 2026-12-02: a try is "reached" at 90 % of the range
#define SPRING_START_FRAC       0.20f   // [design] 2026-12-02 (Claude): rod target above 20 % = a try started (a twitch isn't one)
#define SPRING_REARM_FRAC       0.10f   // [design] 2026-12-02 (Claude): back below 10 % = the try ended; next try can start
#define SPRING_SET_REST_S       30.0f   // [design] 2026-12-02 (Claude): placeholder rest between sets, force off
// Finger back at theta_min (to apply the new K between sets): rod target within SESSION_ARRIVE_TOL_RAD.

#endif
