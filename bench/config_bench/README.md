# P8 config bench

An open-loop test program for the P8 actuator. It runs short motor tests and prints a log. The
control side (Helen) turns the log into the controller settings: pot calibration, pot noise,
motor speed per duty, start-up duty, coast after cut-off.

It needs no extra values and no other library, only your `lib/actuator`. It has its own env;
`main.c`, the driver and `platformio.ini` are not changed. Every driver check stays on (soft
limits, stall, 20 % duty cycle).

## Before you run it
- The actuator is **not on a finger**. Rod roughly mid-stroke. Someone at the 12 V switch.
- Keep a pair of calipers and a pen at hand for the calibration.

## Build and flash
`config_bench.ini` in this folder defines its own env, `p8_config_bench`. It reads your
`platformio.ini` (same pins, board and monitor settings) and only swaps `main.c` for this file.
From the **repo root** (the path is read relative to it):
```
pio run -c bench/config_bench/config_bench.ini -e p8_config_bench -t upload
pio device monitor -e nucleo_g474re
```
The normal firmware builds as before with `pio run -e nucleo_g474re`; nothing else changes.
The monitor saves everything to `logs/device-monitor-*.log` (the env's `log2file` filter): that
file is what Helen needs.

## Keys (serial monitor, 115200)
| Key | What it does |
|---|---|
| `e` / `r` | nudge the rod out / in: 300 ms at 60 %, about 2 mm; prints the raw pot count (median of 15) |
| `c` | print the raw pot count now (median of 15 readings, so a pot spike doesn't fool it) |
| `n` | motor off, log 5 s of pot noise |
| `g` | the full test: 5 s countdown, then about 3 min of start-up pulses and duty steps both ways |
| space or `s` | stop at once |
| `x` | clear a driver fault |

## Procedure
1. **Calibration (2 points).** Nudge the rod to one end of the range you can reach (the driver's soft
   limit stops it at 5 % / 47 %). Press `c`, measure the rod with calipers, write down
   `raw  mm`. Do the same near the other end. Mm is measured from the fully retracted end. Write all four numbers down.
2. **Noise.** Rod still, motor off. Press `n`, wait 5 s.
3. **Full test.** Rod mid-stroke. Press `g`. It starts after 5 s and takes about 3 min. It moves the
   rod a few mm each way, then rests; press space to stop at any time. The rod should end near where it started.
4. Send Helen: the log file, and the calibration numbers (`raw:mm raw:mm`).
5. **Optional, with load:** hang a known weight or load the rod with a spring (not a finger) and run `g` again (restart
   the board first: one `g` per log).

If it prints `E,...,FAULT`, the driver stopped it (stall or duty cycle). Press `x`, and tell Helen which one.

## Log format
`S,ms,cmd,out,raw,fault` every 10 ms during a test (`cmd`, `out` in tenths of a percent);
`E,ms,NAME,a,b` for markers. `ms` counts from power-up.

## Limits
- It measures the motor open loop. It does not measure the control-loop timing or jitter.
- The start-up duty comes from 300 ms pulses (the driver's stall check stops anything slower), so it reads slightly high.
- Duties are set from C3's exo measurements (30 % does not move, 60 % does): start-up search 25–70 % in 2 % steps,
  duty steps 60 / 70 / 80 / 100 %. If the start-up search says "never moved", tell Helen.
