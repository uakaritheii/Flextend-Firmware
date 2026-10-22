// Interrupt handlers live here (same spot CubeMX would put them).

#include "stm32g4xx_hal.h"
#include "force_sensor.h"

// Fires every 1 ms. HAL_Delay counts these ticks, so without this
// the delay never ends and the LED gets stuck on.
void SysTick_Handler(void)
{
    HAL_IncTick();
}

// DMA hit the half or full mark of the force sensor buffer.
// The driver works out which one and averages that half.
void DMA1_Channel1_IRQHandler(void)
{
    force_dma_irq();
}
