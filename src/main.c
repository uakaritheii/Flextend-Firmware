// Flextend C3 firmware - SC3.3 force sensor bring-up
// Step 1: printf over the ST-LINK USB serial port (done).
// Step 2: single ADC reads of the FSR divider on PA0, printed as raw counts.
// Still blinks LD2 (PA5) so we know the board hasn't frozen.
// Running on the default 16 MHz clock for now; we'll crank it to 170 MHz later

#include <stdio.h>
#include "stm32g4xx_hal.h"

#define LED_PORT GPIOA
#define LED_PIN  GPIO_PIN_5

// On this Nucleo the ST-LINK's USB serial port is wired to LPUART1 (PA2 TX, PA3 RX).
UART_HandleTypeDef hlpuart1;
ADC_HandleTypeDef hadc1;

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

static void adc_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_ADC12_CLK_ENABLE();

    // PA0 in analog mode, so the pin just passes the voltage through to the ADC.
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_0;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    // Clock the ADC off the CPU clock / 4, so no extra clock setup needed.
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    HAL_ADC_Init(&hadc1);

    // PA0 is ADC1 channel 1. Longest sample time because the FSR divider
    // is a high-impedance source and needs time to charge the ADC's capacitor.
    ADC_ChannelConfTypeDef ch = {0};
    ch.Channel = ADC_CHANNEL_1;
    ch.Rank = ADC_REGULAR_RANK_1;
    ch.SamplingTime = ADC_SAMPLETIME_640CYCLES_5;
    ch.SingleDiff = ADC_SINGLE_ENDED;
    ch.OffsetNumber = ADC_OFFSET_NONE;
    HAL_ADC_ConfigChannel(&hadc1, &ch);

    // Self-calibration once at startup, trims the ADC's own offset error.
    HAL_ADCEx_Calibration_Start(&hadc1, ADC_SINGLE_ENDED);
}

static uint16_t adc_read(void)
{
    HAL_ADC_Start(&hadc1);
    HAL_ADC_PollForConversion(&hadc1, HAL_MAX_DELAY);
    return HAL_ADC_GetValue(&hadc1);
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
    // Basic HAL setup, also starts the 1 ms tick that HAL_Delay needs.
    HAL_Init();
    led_init();
    uart_init();
    adc_init();

    while (1) {
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        // 12-bit ADC: 0 = 0 V, 4095 = 3.3 V
        uint16_t raw = adc_read();
        uint32_t mv = raw * 3300UL / 4095;
        printf("raw %4u  %4lu mV\r\n", raw, mv);
        HAL_Delay(100);
    }
}
