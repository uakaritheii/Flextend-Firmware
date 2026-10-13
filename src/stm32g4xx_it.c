// Interrupt handlers live here (same spot CubeMX would put them).

#include "stm32g4xx_hal.h"

// Fires every 1 ms. HAL_Delay counts these ticks, so without this
// the delay never ends and the LED gets stuck on.
void SysTick_Handler(void)
{
    HAL_IncTick();
}
