// Flextend C3 firmware - blink test (SC3.2)
// Blinks the green LED (LD2 on PA5) about once a second.
// Running on the default 16 MHz clock for now; we'll crank it to 170 MHz later

#include "stm32g4xx_hal.h"

#define LED_PORT GPIOA
#define LED_PIN  GPIO_PIN_5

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

int main(void)
{
    // Basic HAL setup, also starts the 1 ms tick that HAL_Delay needs.
    HAL_Init();
    led_init();

    // Flip the LED every half second
    while (1) {
        HAL_GPIO_TogglePin(LED_PORT, LED_PIN);
        HAL_Delay(500);
    }
}
