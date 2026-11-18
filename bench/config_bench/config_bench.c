// Open-loop bench for the P8: runs short motor tests and prints a log. It needs no TBD value
// (raw pot counts only). sims/bench_config.py turns the log into the control parameters.
// It replaces main.c for one build, with the stock platformio.ini (no edit needed). C3's main.c
// and driver are not changed; every C3 check (soft limits, stall, 20 % duty cycle) stays on.
// Build (PowerShell; from the repo root):
//   $env:PLATFORMIO_BUILD_SRC_FILTER = "-<*> +<../bench/config_bench/config_bench.c>"
//   $env:PLATFORMIO_BUILD_FLAGS      = "-D CONFIG_BENCH"
//   pio run -e nucleo_g474re -t upload ; pio device monitor -e nucleo_g474re
//   (then clear both variables, or open a new terminal, before building the normal firmware)
// bash: put the same two variables in front of the pio command on one line.
// See README.md in this folder.
//
// RUN WITH: actuator NOT on a finger, rod roughly mid-stroke, someone at the 12 V switch.
// Keys (serial monitor, 115200):
//   e / r  nudge the rod out / in (300 ms at 40 %): to reach the two calibration positions
//   c      print the raw pot count now (read it, then measure the rod with calipers)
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

#define PULSE_START   50      // [design] first start-up pulse, tenths of a percent
#define PULSE_STEP    10      // [design] increase per pulse
#define PULSE_MAX     400     // [design] give up above this (40 %)
#define PULSE_MS      300     // [design] shorter than C3's 500 ms stall time
#define PULSE_REST_MS 1500    // [design] keeps C3's 20 % duty-cycle bucket from filling
#define MOVED_COUNTS  20      // [source] C3's stall threshold (actuator.c:22): "the rod moved"
#define STEP_REST_MS  5000    // [design] >= 4x the longest burst: 20 % duty cycle
#define NOISE_MS      5000
#define JOG_DUTY      400     // [design] e / r nudge: 40 %, about 2-3 mm per press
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
    if (HAL_UART_Receive(&hlpuart1, &key, 1, 0) == HAL_OK && (key == ' ' || key == 's')) {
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
        uint16_t before = actuator_read_raw();
        hold((int16_t)(sign * d), PULSE_MS);
        hold(0, 150);                                    // let it settle before looking
        int moved = abs((int)actuator_read_raw() - (int)before);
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
        { 300, 1000 }, { 400, 800 }, { 500, 600 }, { 600, 500 },    // [design] about 6-7 mm each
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
        if (HAL_UART_Receive(&hlpuart1, &key, 1, 0) != HAL_OK) {
            continue;
        }
        switch (key) {
        case 'e':
        case 'r':
            log_begin();
            hold(key == 'e' ? JOG_DUTY : -JOG_DUTY, JOG_MS);
            hold(0, 200);
            printf("raw %u\r\n", actuator_read_raw());
            break;
        case 'c':
            printf("raw %u\r\n", actuator_read_raw());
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
