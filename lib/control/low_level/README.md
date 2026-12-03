# Low-level control: rod position

The low-level layer moves the P8 rod to a target position and holds it there. Since 2026-11-25 it is a
**P controller with a dead-band and a measured start duty per direction** (`pid_pos.c` still has the I
term, set to 0). In practice it acts as an on/off controller with a dead-band, because the P8 only moves
in a narrow duty band. Why: [docs/control_architecture.md](../../../docs/control_architecture.md), section 3,
and `test/test_rod_model`. The layers above (force-to-angle map, session) decide *where* the finger should
be, turn that into a rod position with the CAD table, and hand it to this layer.

**Status:** runs on the board (position, admittance and session runs, 2026-11-20). The 2026-11-25 changes
(P only, start duty per direction, fast log, shared `ctrl_core`, hardware float) are PC-tested and not yet
run on the board.

**Three modes**, chosen with `ctrl_start(mode)` (session below). Without a reset (2026-11-25): `a` in position mode with the rod stopped → admittance; `g` in admittance with the hand off → position, rod held; `b`/`t` → session:
- `CTRL_MODE_POSITION`: main sets the rod target (`ctrl_set_target_mm`). Bench only, no hand.
- `CTRL_MODE_ADMITTANCE`: each tick, pad force F (`../mid_level/force_in`) → stale-force and F checks
  → admittance θ_d (`../mid_level/adm`) → rod target from the CAD table (`../mid_level/mech`) → the
  same PI. Main's target is ignored. At start θ_ref = θ_d = the rod's angle now, so nothing moves.

## Where it sits

```
target rod position (mm)
        │
        ▼
┌───────────────────────────┐   every loop period (TIM7 interrupt)
│ ctrl_loop.c               │   timer, watchdog, fault latch
│   └─ pid_pos.c  (the PI)  │   how hard to push, and which way
└───────────┬───────────────┘
            │ u in [-1, 1]   (+ = extend = finger flexes)
            ▼
┌───────────────────────────┐
│ act_if.c                  │   u → C3's duty, position guard, fast stop
└───────────┬───────────────┘
            ▼
┌───────────────────────────┐
│ C3's driver lib/actuator  │   PWM, direction pins, pot reading,
│                           │   soft limits, stall check, 20 % duty-cycle check
└───────────┬───────────────┘
            ▼
     L298N → P8 motor ── pot ──► back up to the PI
```

C3's driver on its own is open loop: you give it a speed and it runs at that speed. This layer
closes the loop: it reads the rod every period and works out the speed itself.

## One loop period

Code: `ctrl_tick()` in `ctrl_loop.c` and `pid_pos_step()` in `pid_pos.c`.

```
Duty guard step, then C3's checks (actuator_update). Fault → stop.
Force modes: force checks, then ctrl_core_step() (resistance → session → force-to-angle) → θ_d → x target.
x  = pot reading in mm, median of the last 5.   NaN or outside POT_FAULT_MIN/MAX_MM → pot fault → stop.
xc = target, kept inside [X_CMD_MIN_MM, X_CMD_MAX_MM].   A NaN target keeps the last one.
xr = xc ramped at <= SAFE_X_RATE_MAX_MM_S (speed limit); e = xr − x
|e| < dead-band  →  u = 0 exactly
otherwise        →  u = Kp·e (Ki = 0), limited to ±PID_U_MAX, then mapped onto
                    [PID_U_START_EXT, PID_U_MAX] extending / [PID_U_START, PID_U_MAX] retracting
act_set_output(u): never pushes further out once the rod is at a limit.
Fast log record (if armed). Refresh the watchdog. Record how long the tick took.
```

- **Target limits:** your CAD range (2.977 mm = finger straight, 25.59 mm = fully flexed) moved
  inward by `X_CMD_MARGIN_MM`.
- **Why the dead-band:** near the target the push is too small to move the motor. C3's stall
  check would see "driven but not moving" and stop everything. Inside the dead-band the motor is
  simply off, and the P8 holds itself (it can't be back-driven below 10 N).
- **Why no D term:** the P8 is a 50:1 gear motor at about 30 mm/s, so it damps itself. If tuning
  shows overshoot, add D back, with a filter on the pot before it.

## Safety checks

Every fault **latches**: the motor goes off at once (`act_stop()`) and stays off until a reset.

| Check | Where | What it does |
|---|---|---|
| Motor off at start | `ctrl_init()`, `ctrl_start()` | nothing moves until `ctrl_start()`; the target starts at the current position |
| Target limits | `pid_pos_step()` | targets outside the CAD range minus the margin are cut to the limit |
| Output limit | `pid_pos_step()`, `act_set_output()` | \|u\| ≤ `PID_U_MAX`, and never more than 1 |
| Position guard | `act_set_output()` | at a limit, u can't push further out |
| Pot fault | `pid_pos_step()` | position NaN or outside `POT_FAULT_MIN_MM`–`POT_FAULT_MAX_MM` (3.3–27.7 mm; unplugged or shorted pot) |
| C3's checks | `actuator_update()` (C3) | soft limits, rod not moving while driven (jam or stuck pot), > 20 % duty cycle |
| Watchdog | `ctrl_tick()` | if the interrupt stops for 5 loop periods, the chip resets |
| Too slow | `ctrl_tick()` | one tick took longer than a loop period |
| Crash | `HardFault_Handler()` | any hard fault: motor pins pulled low with register writes |
| Stop key | `ctrl_stop()` | the user stops it |
| Stale force (admittance) | `force_in_stale_step()` | the load cell sample count unchanged for `SAFE_F_STALE_MS` (200 ms): F is frozen |
| F check (admittance) | `force_in_check()` | F not finite, saturated, or > `SAFE_F_MAX_N` (cutoff; does NOT protect the finger while the sensor is a separate pad). F < 0 is shaped to 0 |
| Idle force at start | `ctrl_start()`, `ctrl_session_from_position()` | start refused unless resting \|F\| < `F_IDLE_MAX_N` (re-tare with `z`) |
| Joint clamp (admittance) | `adm_step()` | θ_d kept in the tighter of the rod range and 0–73°, θ̇_d = 0 at the clamp |
| Admittance fault | `adm_step()` | bad parameters or θ_d not finite |

**The margin matters.** After the motor is cut, the rod coasts a little. So the margin must be at
least the larger of (dead-band + pot noise) and the coast distance. In the sim with test values
the coast was 0.76 mm. With no margin the rod reached 26.29 mm, past 25.59 mm.

**C3's driver limits** are 5 % / 47 % of the stroke (2.5 / 23.5 mm). Until C3 raises the extend
limit to at least 52 %, C3's driver stops the rod at 23.5 mm, and higher targets end in a stall fault.

**Joint limits** (0° to 73°, engineering choices, not medically validated) are applied by the
admittance layer on θ_d before it becomes a rod position.

## Files

| File | What it does |
|---|---|
| `pid_pos.h/.c` | The position controller (P + dead-band + start duty; I term available, set to 0). Plain C, PC-tested. `pid_pos_init()`, `pid_pos_step()` |
| `ctrl_core.h/.c` | The mid + high level part of a tick (resistance, session, force-to-angle). Plain C: the board and the PC tests run the same function |
| `duty_guard.h/.c` | Copy of C3's 20 % duty bucket; rests at 50 %, resumes at 20 % |
| `fast_log.h/.c` | 3 s per-tick RAM log (raw pot, x, x_r, duty). Bench `l` arms, `d` prints (motor off only); `sims/fastlog_analyse.py` reads it |
| `ctrl_loop.h/.c` | Timer interrupt, watchdog, fault latch, crash handler, build-time checks of the settings. Board only. `ctrl_init()`, `ctrl_start()`, `ctrl_set_target_mm()`, `ctrl_stop()`, `ctrl_get_status()` |
| `act_if.h/.c` | Layer over C3's driver: u → duty, pot counts → mm, position guard, fast stop |
| `ctrl_bench.c` | Bench program for the serial monitor (instead of C3's `main.c`) |
| `../control_params.h` | Every number, tagged with where it came from |

The same PI is in Python as `PidPos.step()` in `seniorproj/sims/sc44b_low_level_pid.py`, used for
tuning. `sims/sc44b_crosscheck_c.py` runs both on the same inputs and checks they agree.
**If you change one, change the other.**

Rules: call `ctrl_init()` once, then `ctrl_start()`. After that, main uses only the `ctrl_*`
functions; only the interrupt touches C3's driver. Nothing in the interrupt may block (no
`HAL_Delay`, no `printf`).

## Parameters

All in `lib/control/control_params.h`. A TBD value stops the build, so no guessed number can reach
the board. A bad value (for example `PID_U_MAX` > 1) also stops the build.

| Value | What it is | Set by |
|---|---|---|
| `POT_CAL_RAW_A/B`, `POT_CAL_MM_A/B` | two-point pot calibration | measured (test B, callipers) |
| `LOOP_RATE_HZ` | loop speed, 1 kHz | C3's requirement |
| `PID_KP`, `PID_KI` | 0.5 /mm, 0 | design choice; rod-model check run shows Kp barely matters and Ki adds nothing (the motor fit was rejected) |
| `PID_U_START`, `PID_U_START_EXT` | start duty retract / extend | measured (test B: 0.49 / 0.55) |
| `PID_DEADBAND_MM` | "close enough" | Helen, above pot noise and backlash (0.3 mm) |
| `PID_U_MAX` | top speed | Helen, from tests and the joint speed limit |
| `X_CMD_MARGIN_MM` | distance inside the CAD range | Helen, from coast + dead-band |

The watchdog timeout is derived (5 loop periods). The motor model for tuning (K_v, τ_m, u_dead)
lives in the sims only, fitted from an open-loop run with `sims/sc44b_fit_motor.py`.

## Testing

**On the PC** (safe, no hardware):
```
for t in test/test_*/; do ~/.platformio/penv/Scripts/pio.exe test -c control.ini -e native -f $(basename $t); done   # one suite per call, see control.ini
python sims/sc44b_crosscheck_c.py                      # C vs Python, same output
python sims/sc48_run_all.py                            # all sims, check runs
```

**Board build check** (no flashing): `pio.exe run -c control.ini -e control_bench` fails and lists the missing
TBDs, as intended. To check that it compiles anyway, pass test values through the
`PLATFORMIO_BUILD_FLAGS` environment variable, never in a file.

**On the bench** (Helen or C3 only; actuator NOT on a hand, rod mid-stroke, someone at the 12 V
switch). Flash `control_bench` (`-c control.ini`, from the repo root), open the serial monitor:

| Key | Action |
|---|---|
| `g` | start in position mode (the motor is off until then); in admittance with the hand off: back to position, rod held |
| `a` | start in admittance mode: press the force pad to extend the rod; in position mode with the rod stopped: switch to admittance |
| `1` / `2` / `3` | target 8 / 12 / 16 mm (position mode only) |
| `h` | hold where the rod is now (position mode only) |
| `s` or space | stop (reset to clear) |

It prints every 100 ms: mode (P/A), position, target, push (in 0.1 %), F (mN), θ_d (mdeg),
fault codes (loop / PI / C3 / force / admittance), and the tick time in CPU cycles next to the
loop period. Fault code numbers are in `ctrl_loop.h`, `pid_pos.h`, `force_in.h`, `adm.h`.

Things to try:
1. Small steps. Watch for overshoot (if it's bad, D may be needed).
2. A target outside the limits: the rod must stop inside them.
3. Hold the rod by hand: C3's stall check must stop it.
4. Unplug the pot wiper with 12 V off: pot fault.
5. Move the rod by hand before `g`: it must stay where it is.
6. Note the tick time and the coast after a stop.

Admittance mode (`a`, pad on the table, pressed by hand, actuator NOT on a hand):
7. No press: the rod must not move.
8. Press lightly (~1 N): θ_d goes up ~37° per N and settles in ~1 s; the rod follows at most
   1.71 mm/s. Release: back to the start angle.
9. Press hard and hold: θ_d stops at 73° (or the rod limit if lower), the rod stops there too.
10. Press above 2.45 N: force fault (`fault 5/.../4`), motor off.
11. Unplug the FSR with 12 V off, start, press nothing: reads 0 N, no movement (can't be detected).
12. Note the tick time: admittance mode adds work to every tick.

## Known limits
- 16 MHz with no hardware FPU: float maths is slow. Measure the tick time before choosing the loop rate.
- No pot filter: the dead-band must be larger than the pot noise, or the motor twitches while holding.
- If the rod rests exactly at a hard end (0 or 50 mm), pot noise can read just outside 0–50 mm and
  trip the pot fault at start. The device never goes there (the range is 2.977–25.59 mm).
- If a crash comes from a stack overflow, the crash handler may not run. The watchdog then resets the chip.
- The motor pins aren't driven between power-on and `ctrl_init()`. Whether the L298N stays off
  then depends on the module: C3 to check (PB4 has a pull-up at reset).
