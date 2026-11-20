// Flextend C3 firmware - SC3.5 actuator bring-up
// SC3.3: FSR on PA0 sampled at 1 kHz into newtons (lib/force_sensor, done).
// SC3.5: P8 actuator through the L298N (lib/actuator), driven open-loop from the
// keyboard in the serial monitor:
//   e = extend, r = retract, space = stop, + / - = speed, c = clear fault
// Load cell bring-up: 10 kg cell through an HX711 on PA8/PA9 (lib/load_cell).
//   t = tare (nothing on the cell)
// Still blinks LD2 (PA5) so we know the board hasn't frozen.
// Running on the default 16 MHz clock for now; we'll crank it to 170 MHz later

#include <stdio.h>
#include "stm32g4xx_hal.h"
#include "force_sensor.h"
#include "actuator.h"
#include "load_cell.h"

#define LED_PORT GPIOA
#define LED_PIN  GPIO_PIN_5

// On this Nucleo the ST-LINK's USB serial port is wired to LPUART1 (PA2 TX, PA3 RX).
UART_HandleTypeDef hlpuart1;

static void led_init(void)
{
    // Everything on the chip starts powered off, so turn on port A first.
    // Forget this and the LED just does nothing.
    __HAL_RCC_GPIOA_CLK_ENABLE();

    // Make PA5 a normal output pin.
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = LED_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(LED_PORT, &gpio);
}

static void uart_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_LPUART1_CLK_ENABLE();

    // Hand PA2/PA3 over to LPUART1 instead of being plain GPIO.
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_2 | GPIO_PIN_3;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    gpio.Alternate = GPIO_AF12_LPUART1;
    HAL_GPIO_Init(GPIOA, &gpio);

    // 115200 8N1, the usual default. The PC side has to match.
    hlpuart1.Instance = LPUART1;
    hlpuart1.Init.BaudRate = 115200;
    hlpuart1.Init.WordLength = UART_WORDLENGTH_8B;
    hlpuart1.Init.StopBits = UART_STOPBITS_1;
    hlpuart1.Init.Parity = UART_PARITY_NONE;
    hlpuart1.Init.Mode = UART_MODE_TX_RX;
    hlpuart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
    HAL_UART_Init(&hlpuart1);
}

// printf ends up calling this, so pointing it at the UART makes printf go to the PC.
int _write(int file, char *ptr, int len)
{
    (void)file;
    HAL_UART_Transmit(&hlpuart1, (uint8_t *)ptr, len, HAL_MAX_DELAY);
    return len;
}

// One key from the serial monitor. Speed starts low (30%) until the real
// stroke ends are measured, and +/- only take effect on the next e or r.
static void handle_key(uint8_t key, int16_t *speed)
{
    switch (key) {
    case 'e':
        actuator_set_duty(*speed);
        break;
    case 'r':
        actuator_set_duty(-*speed);
        break;
    case ' ':
    case 's':
        actuator_set_duty(0);
        break;
    case '+':
        *speed = *speed + 100 > ACTUATOR_DUTY_MAX ? ACTUATOR_DUTY_MAX : *speed + 100;
        printf("speed %d%%\r\n", *speed / 10);
        break;
    case '-':
        *speed = *speed - 100 < 100 ? 100 : *speed - 100;
        printf("speed %d%%\r\n", *speed / 10);
        break;
    case 'c':
        printf(actuator_clear_fault() ? "fault cleared\r\n" : "still cooling down\r\n");
        break;
    case 't':
        load_cell_tare();
        printf("taring, keep the cell empty\r\n");
        break;
    }
}

static const char *actuator_status(void)
{
    switch (actuator_get_fault()) {
    case ACTUATOR_FAULT_STALL:   return "  STALL (c to clear)";
    case ACTUATOR_FAULT_OVERUSE: return "  OVERUSE, resting";
    default:                     return actuator_at_limit() ? "  LIMIT" : "";
    }
}

static const char *load_cell_status(void)
{
    if (!load_cell_alive())       return " NO HX711 (check VCC/GND/DT/SCK)";
    if (load_cell_is_saturated()) return " SAT (overload or A+/A- loose)";
    if (load_cell_taring())       return " TARE";
    return "";
}

int main(void)
{
    // Basic HAL setup, also starts the 1 ms tick that HAL_GetTick counts.
    HAL_Init();
    led_init();
    uart_init();
    force_init(&force_cal_placeholder);
    actuator_init(&actuator_cal_placeholder);
    load_cell_init(&load_cell_cal_placeholder);

    printf("\r\nP8 bench: e = extend, r = retract, space = stop, +/- = speed, c = clear fault, t = tare\r\n");

    int16_t speed = 300;
    uint32_t last_print = HAL_GetTick();
    uint32_t last_blink = last_print;
    uint32_t lc_last_count = 0;
    uint32_t lc_rate = 0;

    while (1) {
        uint32_t now = HAL_GetTick();

        // Safety checks run every pass, not just when printing.
        actuator_update();
        load_cell_update();

        // Timeout 0: only grabs a key if one has already arrived, never waits.
        uint8_t key;
        if (HAL_UART_Receive(&hlpuart1, &key, 1, 0) == HAL_OK) {
            handle_key(key, &speed);
        }

        // Every 100 ms: actuator position and drive, plus the FSR.
        // Whole numbers only (um and mN), since printf here has no float support.
        if (now - last_print >= 100) {
            last_print += 100;
            int32_t um = (int32_t)(actuator_read_mm() * 1000.0f);
            uint32_t mn = (uint32_t)(force_read_newtons() * 1000.0f + 0.5f);
            int32_t g = (int32_t)(load_cell_read_newtons() * 1000.0f / 9.80665f);
            printf("pos %4u raw %6ld um  duty %+5d  fsr %4u raw %5lu mN%s  "
                   "lc %+8ld raw %+8ld net %+6ld g %2lu/s%s%s\r\n",
                   actuator_read_raw(), um, actuator_get_duty(), force_read_raw(), mn,
                   force_is_saturated() ? " SAT" : "",
                   load_cell_read_raw(), load_cell_read_net(), g, lc_rate,
                   load_cell_status(), actuator_status());
        }

        // Once a second: how many load cell readings came in, should be 10 or 80.
        if (now - last_blink >= 1000) {
            last_blink += 1000;
            lc_rate = load_cell_sample_count() - lc_last_count;
            lc_last_count += lc_rate;
            HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        }
    }
}
