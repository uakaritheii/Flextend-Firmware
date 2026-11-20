#include "load_cell.h"
#include "stm32g4xx_hal.h"

#define SCK_PORT  GPIOA
#define SCK_PIN   GPIO_PIN_8
#define DOUT_PORT GPIOA
#define DOUT_PIN  GPIO_PIN_9

#define TARE_SAMPLES 16
#define ALIVE_TIMEOUT_MS 500

// Bench run on Nov 20, 2026: discs screwed onto the cell, 54/78/141/177/610 g
// weighed on a kitchen scale, ~10 s hold each. Best fit through zero is
// 214.4 counts per gram = 21870 counts per newton, all points within 5 g.
// Unloaded noise ~35 counts (0.2 g), zero wandered ~150 counts (0.7 g) over 4 min.
const load_cell_cal_t load_cell_cal_placeholder = { 21870.0f };

static const load_cell_cal_t *cal;
static int32_t latest_raw;
static int32_t offset;
static uint32_t sample_count;
static uint32_t last_sample_ms;

static int64_t tare_sum;
static uint8_t tare_left;

// HX711 wants SCK high and low for at least 0.2 us each. A few loop passes
// covers that at 16 MHz and still does once the clock goes up to 170 MHz.
static void short_delay(void)
{
    for (volatile uint32_t i = 0; i < SystemCoreClock / 16000000 + 1; i++) {
    }
}

void load_cell_init(const load_cell_cal_t *c)
{
    cal = c;
    __HAL_RCC_GPIOA_CLK_ENABLE();

    // SCK idles low. Held high for over 60 us, the HX711 powers down.
    HAL_GPIO_WritePin(SCK_PORT, SCK_PIN, GPIO_PIN_RESET);
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = SCK_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(SCK_PORT, &gpio);

    // Pull-up so a loose DT wire reads "not ready" forever instead of garbage.
    gpio.Pin = DOUT_PIN;
    gpio.Mode = GPIO_MODE_INPUT;
    gpio.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(DOUT_PORT, &gpio);

    last_sample_ms = HAL_GetTick();
    load_cell_tare();
}

// Clocks out 24 bits MSB first, then one extra pulse to keep channel A at gain 128.
static int32_t read_bits(void)
{
    uint32_t value = 0;

    // Interrupts off so nothing stretches a high pulse past 60 us. 25 pulses
    // take a few tens of us, so the force sensor's DMA interrupt just waits a bit.
    __disable_irq();
    for (int i = 0; i < 24; i++) {
        HAL_GPIO_WritePin(SCK_PORT, SCK_PIN, GPIO_PIN_SET);
        short_delay();
        value = (value << 1) | (HAL_GPIO_ReadPin(DOUT_PORT, DOUT_PIN) == GPIO_PIN_SET);
        HAL_GPIO_WritePin(SCK_PORT, SCK_PIN, GPIO_PIN_RESET);
        short_delay();
    }
    HAL_GPIO_WritePin(SCK_PORT, SCK_PIN, GPIO_PIN_SET);
    short_delay();
    HAL_GPIO_WritePin(SCK_PORT, SCK_PIN, GPIO_PIN_RESET);
    __enable_irq();

    // Sign-extend the 24-bit two's complement value to 32 bits.
    if (value & 0x800000) {
        value |= 0xFF000000;
    }
    return (int32_t)value;
}

void load_cell_update(void)
{
    // DOUT low = a reading is waiting.
    if (HAL_GPIO_ReadPin(DOUT_PORT, DOUT_PIN) == GPIO_PIN_SET) {
        return;
    }

    latest_raw = read_bits();
    sample_count++;
    last_sample_ms = HAL_GetTick();

    if (tare_left > 0) {
        tare_sum += latest_raw;
        if (--tare_left == 0) {
            offset = (int32_t)(tare_sum / TARE_SAMPLES);
        }
    }
}

int32_t load_cell_read_raw(void)
{
    return latest_raw;
}

int32_t load_cell_read_net(void)
{
    return latest_raw - offset;
}

float load_cell_read_newtons(void)
{
    return (float)load_cell_read_net() / cal->counts_per_newton;
}

void load_cell_tare(void)
{
    tare_sum = 0;
    tare_left = TARE_SAMPLES;
}

bool load_cell_taring(void)
{
    return tare_left > 0;
}

bool load_cell_is_saturated(void)
{
    return latest_raw >= 0x7FFFFF || latest_raw <= -0x800000;
}

bool load_cell_alive(void)
{
    return HAL_GetTick() - last_sample_ms < ALIVE_TIMEOUT_MS;
}

uint32_t load_cell_sample_count(void)
{
    return sample_count;
}
