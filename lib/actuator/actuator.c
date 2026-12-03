#include "actuator.h"
#include "stm32g4xx_hal.h"

// L298N pins. ENA is the PWM (speed), IN1/IN2 pick the direction.
#define ENA_PORT GPIOB
#define ENA_PIN  GPIO_PIN_4   // D5, TIM3 channel 1
#define IN1_PORT GPIOB
#define IN1_PIN  GPIO_PIN_5   // D4
#define IN2_PORT GPIOB
#define IN2_PIN  GPIO_PIN_10  // D6

// Above hearing range, and still slow enough for the L298's switching times.
#define PWM_FREQ_HZ 20000

// Soft limits, as % of the full stroke measured from the retracted end
// (0% = fully retracted, 100% = fully extended). The actuator is only allowed
// to move between these two, so it never reaches its physical end stops.
#define RETRACT_LIMIT_PCT 5
#define EXTEND_LIMIT_PCT  47

// Stall: driven, but the pot hasn't moved STALL_MIN_COUNTS within STALL_TIMEOUT_MS.
#define STALL_MIN_COUNTS 20
#define STALL_TIMEOUT_MS 500

// The P8 is rated for a 20% duty cycle (time spent running). Leaky bucket:
// every ms of driving adds 4, every ms stopped takes 1 away, so over a long run
// the motor can't be on more than 1 ms in 5. Full = 10 s of nonstop driving.
#define HEAT_FILL_PER_MS 4
// Presentation build only (control.ini [env:control_demo], Helen + C3 OK 2026-11-26) sets a bigger bucket
// with -D ACT_HEAT_MAX_MS. Every other build keeps 10 s.
#ifndef ACT_HEAT_MAX_MS
#define ACT_HEAT_MAX_MS  10000
#endif
#define HEAT_MAX         (ACT_HEAT_MAX_MS * HEAT_FILL_PER_MS)

// Placeholder: 5% and 95% of the ADC range, since the pot runs between 0 V and 3.3 V.
// If the actuator stalls at an end stop before reaching one of these, the raw value
// printed at the stall is where that end really is. Stroke is a guess until we read
// the model number off the label.
const actuator_cal_t actuator_cal_placeholder = { 205, 3890, 50.0f };

static TIM_HandleTypeDef htim3;
static ADC_HandleTypeDef hadc2;
static DMA_HandleTypeDef hdma_adc2;

static const actuator_cal_t *cal_data;
static bool extend_counts_up;      // does extending make the raw reading go up?
static uint16_t limit_lo, limit_hi;
static volatile uint16_t pos_raw;  // DMA keeps overwriting this with the newest reading

static int16_t cmd_duty;  // what was asked for
static int16_t out_duty;  // what's actually driven after the safety checks
static actuator_fault_t fault;
static uint16_t stall_ref_raw;
static uint32_t stall_ref_time;
static uint32_t heat;
static uint32_t last_update;

static void gpio_init(void)
{
    __HAL_RCC_GPIOB_CLK_ENABLE();

    // Direction pins start low, so the bridge is off at power-up.
    HAL_GPIO_WritePin(GPIOB, IN1_PIN | IN2_PIN, GPIO_PIN_RESET);
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = IN1_PIN | IN2_PIN;
    gpio.Mode = GPIO_MODE_OUTPUT_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_LOW;
    HAL_GPIO_Init(GPIOB, &gpio);

    // ENA is driven by TIM3 instead of being a plain output.
    gpio.Pin = ENA_PIN;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Alternate = GPIO_AF2_TIM3;
    HAL_GPIO_Init(ENA_PORT, &gpio);
}

static void pwm_init(void)
{
    __HAL_RCC_TIM3_CLK_ENABLE();

    // No prescaler, wraps at PWM_FREQ_HZ. At 16 MHz that's 800 steps per period.
    // Same assumption as force_sensor: APB1 timer clock equals SystemCoreClock.
    htim3.Instance = TIM3;
    htim3.Init.Prescaler = 0;
    htim3.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim3.Init.Period = SystemCoreClock / PWM_FREQ_HZ - 1;
    htim3.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
    htim3.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_PWM_Init(&htim3);

    // Pin is high for the first "Pulse" counts of each period. Starts at 0 = off.
    TIM_OC_InitTypeDef oc = {0};
    oc.OCMode = TIM_OCMODE_PWM1;
    oc.Pulse = 0;
    oc.OCPolarity = TIM_OCPOLARITY_HIGH;
    oc.OCFastMode = TIM_OCFAST_DISABLE;
    HAL_TIM_PWM_ConfigChannel(&htim3, &oc, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
}

static void dma_init(void)
{
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    // ADC2 data register -> pos_raw, always the same spot (no MemInc), forever (circular).
    // No interrupt: we just read pos_raw whenever we want the latest position.
    hdma_adc2.Instance = DMA1_Channel2;
    hdma_adc2.Init.Request = DMA_REQUEST_ADC2;
    hdma_adc2.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc2.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc2.Init.MemInc = DMA_MINC_DISABLE;
    hdma_adc2.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc2.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_adc2.Init.Mode = DMA_CIRCULAR;
    hdma_adc2.Init.Priority = DMA_PRIORITY_MEDIUM;
    HAL_DMA_Init(&hdma_adc2);
}

static void adc_init(void)
{
    __HAL_RCC_GPIOA_CLK_ENABLE();
    __HAL_RCC_ADC12_CLK_ENABLE();

    // PA1 in analog mode for the pot wiper.
    GPIO_InitTypeDef gpio = {0};
    gpio.Pin = GPIO_PIN_1;
    gpio.Mode = GPIO_MODE_ANALOG;
    gpio.Pull = GPIO_NOPULL;
    HAL_GPIO_Init(GPIOA, &gpio);

    // Same clock setting as ADC1 (the two share a clock, so they have to match).
    // Continuous mode: converts nonstop on its own, no timer needed.
    // Oversampling adds up 16 conversions and divides by 16 in hardware, so each
    // result is an average over ~420 us. That's 8 PWM periods, which smooths out
    // the noise the motor switching puts on the pot.
    hadc2.Instance = ADC2;
    hadc2.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc2.Init.Resolution = ADC_RESOLUTION_12B;
    hadc2.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc2.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc2.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc2.Init.ContinuousConvMode = ENABLE;
    hadc2.Init.NbrOfConversion = 1;
    hadc2.Init.ExternalTrigConv = ADC_SOFTWARE_START;
    hadc2.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_NONE;
    hadc2.Init.DMAContinuousRequests = ENABLE;
    hadc2.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    hadc2.Init.OversamplingMode = ENABLE;
    hadc2.Init.Oversampling.Ratio = ADC_OVERSAMPLING_RATIO_16;
    hadc2.Init.Oversampling.RightBitShift = ADC_RIGHTBITSHIFT_4;
    hadc2.Init.Oversampling.TriggeredMode = ADC_TRIGGEREDMODE_SINGLE_TRIGGER;
    hadc2.Init.Oversampling.OversamplingStopReset = ADC_REGOVERSAMPLING_CONTINUED_MODE;
    HAL_ADC_Init(&hadc2);
    __HAL_LINKDMA(&hadc2, DMA_Handle, hdma_adc2);

    // PA1 is ADC2 channel 2. The pot is at most ~8 kOhm seen from the wiper,
    // so 92.5 cycles (~23 us) is plenty of time to charge the ADC's capacitor.
    ADC_ChannelConfTypeDef ch = {0};
    ch.Channel = ADC_CHANNEL_2;
    ch.Rank = ADC_REGULAR_RANK_1;
    ch.SamplingTime = ADC_SAMPLETIME_92CYCLES_5;
    ch.SingleDiff = ADC_SINGLE_ENDED;
    ch.OffsetNumber = ADC_OFFSET_NONE;
    HAL_ADC_ConfigChannel(&hadc2, &ch);

    HAL_ADCEx_Calibration_Start(&hadc2, ADC_SINGLE_ENDED);
}

// Raw reading at a given % of the stroke, from the calibrated ends.
static uint16_t raw_at_pct(const actuator_cal_t *cal, int32_t pct)
{
    int32_t span = (int32_t)cal->raw_extended - cal->raw_retracted;
    return cal->raw_retracted + span * pct / 100;
}

// Works out the allowed raw range from the calibration and the limit percentages.
static void limits_init(const actuator_cal_t *cal)
{
    extend_counts_up = cal->raw_extended > cal->raw_retracted;
    uint16_t retract_raw = raw_at_pct(cal, RETRACT_LIMIT_PCT);
    uint16_t extend_raw = raw_at_pct(cal, EXTEND_LIMIT_PCT);
    limit_lo = extend_counts_up ? retract_raw : extend_raw;
    limit_hi = extend_counts_up ? extend_raw : retract_raw;
}

void actuator_init(const actuator_cal_t *cal)
{
    cal_data = cal;
    limits_init(cal);
    gpio_init();
    pwm_init();
    dma_init();
    adc_init();

    HAL_ADC_Start_DMA(&hadc2, (uint32_t *)&pos_raw, 1);
    // Let the first averaged reading land before anyone asks for a move.
    HAL_Delay(2);

    stall_ref_raw = pos_raw;
    last_update = HAL_GetTick();
    stall_ref_time = last_update;
}

// True if driving this way from here would go past a soft limit.
static bool past_limit(int16_t duty, uint16_t raw)
{
    bool counts_rising = (duty > 0) == extend_counts_up;
    return counts_rising ? raw >= limit_hi : raw <= limit_lo;
}

// Sets the bridge pins. Positive = IN1 high (OUT1 = red = +), which extends.
static void drive(int16_t duty)
{
    if (duty == out_duty) {
        return;
    }
    // PWM off before touching direction, so the bridge never sees a half-changed state.
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, 0);
    HAL_GPIO_WritePin(IN1_PORT, IN1_PIN, duty > 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);
    HAL_GPIO_WritePin(IN2_PORT, IN2_PIN, duty < 0 ? GPIO_PIN_SET : GPIO_PIN_RESET);

    uint32_t mag = duty < 0 ? -duty : duty;
    uint32_t period = __HAL_TIM_GET_AUTORELOAD(&htim3) + 1;
    __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, mag * period / ACTUATOR_DUTY_MAX);
    out_duty = duty;
}

// Decides what actually goes to the bridge, given the command and the safety checks.
static void apply(void)
{
    int16_t duty = cmd_duty;
    if (fault != ACTUATOR_OK || (duty != 0 && past_limit(duty, pos_raw))) {
        duty = 0;
    }
    drive(duty);
}

static void set_fault(actuator_fault_t f)
{
    if (fault == ACTUATOR_OK) {
        fault = f;
    }
    cmd_duty = 0;
}

void actuator_set_duty(int16_t duty)
{
    if (duty > ACTUATOR_DUTY_MAX) {
        duty = ACTUATOR_DUTY_MAX;
    }
    if (duty < -ACTUATOR_DUTY_MAX) {
        duty = -ACTUATOR_DUTY_MAX;
    }
    // While faulted, stay stopped so clearing the fault doesn't make it jump.
    cmd_duty = fault == ACTUATOR_OK ? duty : 0;
    apply();
}

void actuator_update(void)
{
    uint32_t now = HAL_GetTick();
    uint32_t dt = now - last_update;
    last_update = now;
    uint16_t raw = pos_raw;
    bool driving = out_duty != 0;

    // Duty cycle bucket.
    if (driving) {
        heat += dt * HEAT_FILL_PER_MS;
    } else {
        heat = heat > dt ? heat - dt : 0;
    }
    if (heat > HEAT_MAX) {
        set_fault(ACTUATOR_FAULT_OVERUSE);
    }

    // Stall check. Any real movement (or not driving) restarts the timer.
    int32_t moved = (int32_t)raw - stall_ref_raw;
    if (moved < 0) {
        moved = -moved;
    }
    if (!driving || moved >= STALL_MIN_COUNTS) {
        stall_ref_raw = raw;
        stall_ref_time = now;
    } else if (now - stall_ref_time >= STALL_TIMEOUT_MS) {
        set_fault(ACTUATOR_FAULT_STALL);
    }

    apply();
}

uint16_t actuator_read_raw(void)
{
    return pos_raw;
}

float actuator_read_mm(void)
{
    float span = (float)cal_data->raw_extended - (float)cal_data->raw_retracted;
    return ((float)pos_raw - cal_data->raw_retracted) / span * cal_data->stroke_mm;
}

int16_t actuator_get_duty(void)
{
    return out_duty;
}

bool actuator_at_limit(void)
{
    return fault == ACTUATOR_OK && cmd_duty != 0 && out_duty == 0;
}

actuator_fault_t actuator_get_fault(void)
{
    return fault;
}

bool actuator_clear_fault(void)
{
    if (fault == ACTUATOR_FAULT_OVERUSE && heat > 0) {
        return false;
    }
    fault = ACTUATOR_OK;
    return true;
}
