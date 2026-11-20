// Open-loop bench for the P8: runs short motor tests and prints a log. It needs no TBD value
// (raw pot counts only). sims/bench_config.py turns the log into the control parameters.
// It builds in its own env (bench/config_bench/config_bench.ini) that reads C3's platformio.ini and
// only swaps main.c for this file. C3's main.c, driver and platformio.ini are not changed; every
// C3 check (soft limits, stall, 20 % duty cycle) stays on. From the REPO ROOT:
//   pio run -c bench/config_bench/config_bench.ini -e p8_config_bench -t upload
//   pio device monitor -e nucleo_g474re
// The normal firmware builds as before with: pio run -e nucleo_g474re
//
// RUN WITH: actuator NOT on a finger, rod roughly mid-stroke, someone at the 12 V switch.
// Keys (serial monitor, 115200):
//   e / r  nudge the rod out / in (300 ms at 60 %): to reach the two calibration positions
//   c      print the raw pot count now, median of 15 (read it, then measure the rod with calipers)
//   n      motor off, log 5 s of pot noise
//   g      full test: 5 s countdown, then start-up pulses and duty steps both ways (about 3 min)
//   space or s  stop at once;  x  clear a fault
// Log lines:  S,ms,cmd,out,raw,fault  every 10 ms during a test  (cmd/out in tenths of a percent)
//             E,ms,NAME,a,b           markers.  ms counts from power-up.  Run 'g' once per log.

#if defined(CONFIG_BENCH) && defined(STM32G474xx)

#include <stdio.h>
#include <stdlib.h>
#include "stm32g4xx_hal.h"
#include "actuator.h"

// Start-up search range [design, Claude 2026-11-20]: C3 measured on the exo that 30 % does not move
// and 60 % does (control_handoff.md), so search 25-70 % in 2 % steps.
#define PULSE_START   250     // [design] first start-up pulse, tenths of a percent
#define PULSE_STEP    20      // [design] increase per pulse
#define PULSE_MAX     700     // [design] give up above this (70 %)
#define PULSE_MS      300     // [design] shorter than C3's 500 ms stall time
#define PULSE_REST_MS 1500    // [design] keeps C3's 20 % duty-cycle bucket from filling
#define MOVED_COUNTS  20      // [source] C3's stall threshold (actuator.c:22): "the rod moved"
#define STEP_REST_MS  5000    // [design] >= 4x the longest burst: 20 % duty cycle
#define NOISE_MS      5000
#define MEDIAN_N      15      // [design] pot read as the median of 15 samples 1 ms apart: C3 saw spikes
                              // up to +-100 counts, above the 20-count "moved" threshold
#define JOG_DUTY      600     // [design] e / r nudge: 60 % (C3: moves; 30 % does not), about 2 mm per press
#define JOG_MS        300     // [design] shorter than C3's 500 ms stall time
#define LOG_MS        10

UART_HandleTypeDef hlpuart1;

static uint32_t t0, last_ms, last_log;
static volatile int abort_run;

int _write(int file, char *ptr, int len)
{
    (void)file;
    HAL_UART_Transmit(&hlpuart1, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}

static void uart_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_LPUART1_CLK_ENABLE();
    GPIO_InitTypeDef gpio = {0};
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

// One key if one has arrived, never waits. Clears overrun / noise / framing flags first: with
// timeout 0, HAL_UART_Receive() returns before its overrun check, so a stuck ORE (two keys while a
// log line prints) would stop all receiving for good (seen on the bench 2026-11-20).
static int get_key(uint8_t *key)
{
    __HAL_UART_CLEAR_FLAG(&hlpuart1, UART_CLEAR_OREF | UART_CLEAR_NEF | UART_CLEAR_FEF);
    return HAL_UART_Receive(&hlpuart1, key, 1, 0) == HAL_OK;
}

static void stop_motor(void)
{
    actuator_set_duty(0);
    actuator_update();
}

// Everything that has to happen every pass: C3's checks, the log, the stop key.
static void service(int16_t cmd)
{
    uint32_t now = HAL_GetTick();
    if (now != last_ms) {
        last_ms = now;
        actuator_update();
    }
    if (now - last_log >= LOG_MS) {
        last_log += LOG_MS;
        printf("S,%lu,%d,%d,%u,%d\r\n", (unsigned long)(now - t0), cmd, actuator_get_duty(),
               actuator_read_raw(), (int)actuator_get_fault());
    }
    uint8_t key;
    if (get_key(&key) && (key == ' ' || key == 's')) {
        abort_run = 1;
    }
    if (actuator_get_fault() != ACTUATOR_OK) {
        printf("E,%lu,FAULT,%d\r\n", (unsigned long)(now - t0), (int)actuator_get_fault());
        abort_run = 1;
    }
    if (abort_run) {
        stop_motor();
    }
}

// Drive at cmd (tenths of a percent) for ms, logging. Returns early on abort or fault.
static void hold(int16_t cmd, uint32_t ms)
{
    uint32_t start = HAL_GetTick();
    while (!abort_run && HAL_GetTick() - start < ms) {
        actuator_set_duty(cmd);
        service(cmd);
    }
    if (cmd != 0) {
        actuator_set_duty(0);
    }
}

static void marker(const char *name, int a, int b)
{
    printf("E,%lu,%s,%d,%d\r\n", (unsigned long)(HAL_GetTick() - t0), name, a, b);
}

// Median of MEDIAN_N pot readings 1 ms apart. Motor command 0; C3's checks and the log keep running.
static int raw_median(void)
{
    uint16_t v[MEDIAN_N];
    for (int i = 0; i < MEDIAN_N; i++) {
        uint32_t start = HAL_GetTick();
        while (!abort_run && HAL_GetTick() == start) {
            service(0);
        }
        v[i] = actuator_read_raw();
    }
    for (int i = 1; i < MEDIAN_N; i++) {                 // insertion sort, 15 values
        uint16_t x = v[i];
        int j = i - 1;
        while (j >= 0 && v[j] > x) {
            v[j + 1] = v[j];
            j--;
        }
        v[j + 1] = x;
    }
    return v[MEDIAN_N / 2];
}

static void log_begin(void)
{
    abort_run = 0;
    last_ms = last_log = HAL_GetTick();     // t0 stays at power-up, so times never go backwards
}

// Start-up pulses of growing duty until the rod moves: the duty where it starts moving.
static void startup_pulses(int sign)
{
    marker("PULSES", sign, 0);
    for (int d = PULSE_START; d <= PULSE_MAX && !abort_run; d += PULSE_STEP) {
        int before = raw_median();
        hold((int16_t)(sign * d), PULSE_MS);
        hold(0, 150);                                    // let it settle before looking
        int moved = abs(raw_median() - before);
        if (moved >= MOVED_COUNTS) {
            marker("UDEAD", sign, d);
            hold(0, PULSE_REST_MS);
            return;
        }
        hold(0, PULSE_REST_MS);
    }
    marker("UDEAD", sign, -1);                           // never moved
}

static void full_test(void)
{
    printf("Starting in 5 s. Space = stop.\r\n");
    log_begin();
    hold(0, 5000);

    startup_pulses(+1);
    startup_pulses(-1);
    startup_pulses(+1);                                  // back near the start
    startup_pulses(-1);

    // Duty steps, extend then retract at the same duty so the rod stays near its start.
    static const struct { int16_t duty; uint16_t ms; } steps[] = {
        // [design] all at or above C3's 60 % "moves" duty. Times aim at 5-8 mm each (C3: ~550 counts/s at
        // 60 %; datasheet 30 mm/s no-load at 100 %), well inside the ~21 mm between C3's soft limits.
        { 600, 800 }, { 700, 500 }, { 800, 350 }, { 1000, 250 },
    };
    marker("STEPS", 0, 0);
    for (unsigned i = 0; i < sizeof(steps) / sizeof(steps[0]) && !abort_run; i++) {
        marker("STEP", steps[i].duty, steps[i].ms);
        hold(steps[i].duty, steps[i].ms);
        hold(0, STEP_REST_MS);
        marker("STEP", -steps[i].duty, steps[i].ms);
        hold(-steps[i].duty, steps[i].ms);
        hold(0, STEP_REST_MS);
    }
    stop_motor();
    marker(abort_run ? "ABORTED" : "DONE", 0, 0);
    printf("Test %s. Save the log and run sims/bench_config.py on it.\r\n",
           abort_run ? "STOPPED" : "finished");
}

int main(void)
{
    HAL_Init();
    uart_init();
    actuator_init(&actuator_cal_placeholder);            // counts only: the mm scale is not used here
    printf("\r\nP8 config bench: e/r nudge, c raw count, n noise, g full test, space stop, x clear fault\r\n");

    t0 = HAL_GetTick();
    while (1) {
        actuator_update();                               // C3's checks every pass, quiet when idle
        uint8_t key;
        if (!get_key(&key)) {
            continue;
        }
        switch (key) {
        case 'e':
        case 'r':
            log_begin();
            hold(key == 'e' ? JOG_DUTY : -JOG_DUTY, JOG_MS);
            hold(0, 200);
            printf("raw %d\r\n", raw_median());
            break;
        case 'c':
            log_begin();                                 // else raw_median()'s log catches up on the idle time
            printf("raw %d (median of %d)\r\n", raw_median(), MEDIAN_N);
            break;
        case 'n':
            log_begin();
            marker("NOISE", 0, 0);
            hold(0, NOISE_MS);
            marker("DONE", 0, 0);
            break;
        case 'g':
            full_test();
            break;
        case 'x':
            printf(actuator_clear_fault() ? "fault cleared\r\n" : "still cooling down\r\n");
            break;
        default:
            break;
        }
    }
}

#endif
