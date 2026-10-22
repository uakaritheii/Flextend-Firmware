// Flextend C3 firmware - SC3.3 force sensor bring-up
// Step 1: printf over the ST-LINK USB serial port (done).
// Step 2: single ADC reads of the FSR divider on PA0 (done).
// Step 3: TIM6 triggers the ADC at 1 kHz, DMA drops the samples into a buffer (done).
// Step 4: all of that moved into lib/force_sensor, with raw counts turned into newtons.
// Still blinks LD2 (PA5) so we know the board hasn't frozen.
// Running on the default 16 MHz clock for now; we'll crank it to 170 MHz later

#include <stdio.h>
#include "stm32g4xx_hal.h"
#include "force_sensor.h"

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

int main(void)
{
    // Basic HAL setup, also starts the 1 ms tick that HAL_GetTick counts.
    HAL_Init();
    led_init();
    uart_init();
    force_init(&force_cal_placeholder);

    uint32_t last_print = HAL_GetTick();
    uint32_t last_rate = last_print;
    uint32_t last_count = 0;

    while (1) {
        uint32_t now = HAL_GetTick();

        // Reading every 100 ms so pressing the FSR still feels live.
        // Printed in mN as a whole number, since printf here has no float support.
        if (now - last_print >= 100) {
            last_print += 100;
            uint16_t raw = force_read_raw();
            uint32_t mv = raw * 3300UL / 4095;
            uint32_t mn = (uint32_t)(force_read_newtons() * 1000.0f + 0.5f);
            printf("raw %4u  %4lu mV  %5lu mN%s\r\n", raw, mv, mn,
                   force_is_saturated() ? "  SAT" : "");
        }

        // Once a second: how many samples actually came in. Should say 1000.
        if (now - last_rate >= 1000) {
            last_rate += 1000;
            uint32_t count = force_sample_count();
            printf("rate %4lu Hz  total %lu\r\n", count - last_count, count);
            last_count = count;
            HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        }
    }
}
