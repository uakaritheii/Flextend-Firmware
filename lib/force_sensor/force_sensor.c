#include "force_sensor.h"
#include "stm32g4xx_hal.h"

// DMA wraps around this buffer forever. We get a callback at the half and full
// marks, so each half (50 samples = 50 ms) can be processed while the other fills.
#define BUF_LEN 100

// Bench run on Oct 22-23, 2026: FSR on a kitchen scale, rubber eraser as the puck,
// raw = average over a steady 10-40 s hold. Only good for this puck. The real
// numbers depend on the fingertip mount and come from C2 (SC2.8).
static const force_cal_point_t placeholder_points[] = {
    {   20, 0.000f },  //   0 g, unloaded reads 3-15 (ADC offset + noise), so anything under 20 is 0 N
    {  260, 0.216f },  //  22 g
    {  355, 0.392f },  //  40 g
    {  709, 0.687f },  //  70 g
    {  886, 0.981f },  // 100 g
    { 1512, 2.796f },  // 285 g
    { 2199, 5.543f },  // ~565 g, readings stopped rising past here with this puck
};

const force_cal_t force_cal_placeholder = {
    placeholder_points,
    sizeof(placeholder_points) / sizeof(placeholder_points[0]),
};

static ADC_HandleTypeDef hadc1;
static DMA_HandleTypeDef hdma_adc1;
static TIM_HandleTypeDef htim6;

static const force_cal_t *cal_table;
static uint16_t adc_buf[BUF_LEN];
static volatile uint32_t sample_count;  // total samples since force_init()
static volatile uint16_t latest_avg;    // average of the last finished half

static void dma_init(void)
{
    // G4 routes DMA requests through the DMAMUX, so both need clocks.
    __HAL_RCC_DMAMUX1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    // ADC data register -> adc_buf, 16 bits at a time, wrapping around (circular).
    hdma_adc1.Instance = DMA1_Channel1;
    hdma_adc1.Init.Request = DMA_REQUEST_ADC1;
    hdma_adc1.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_adc1.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_adc1.Init.MemInc = DMA_MINC_ENABLE;
    hdma_adc1.Init.PeriphDataAlignment = DMA_PDATAALIGN_HALFWORD;
    hdma_adc1.Init.MemDataAlignment = DMA_MDATAALIGN_HALFWORD;
    hdma_adc1.Init.Mode = DMA_CIRCULAR;
    hdma_adc1.Init.Priority = DMA_PRIORITY_HIGH;
    HAL_DMA_Init(&hdma_adc1);

    HAL_NVIC_SetPriority(DMA1_Channel1_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(DMA1_Channel1_IRQn);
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
    // Conversions start on TIM6's trigger instead of in software,
    // and every result gets handed to the DMA.
    hadc1.Instance = ADC1;
    hadc1.Init.ClockPrescaler = ADC_CLOCK_SYNC_PCLK_DIV4;
    hadc1.Init.Resolution = ADC_RESOLUTION_12B;
    hadc1.Init.DataAlign = ADC_DATAALIGN_RIGHT;
    hadc1.Init.ScanConvMode = ADC_SCAN_DISABLE;
    hadc1.Init.EOCSelection = ADC_EOC_SINGLE_CONV;
    hadc1.Init.ContinuousConvMode = DISABLE;
    hadc1.Init.NbrOfConversion = 1;
    hadc1.Init.ExternalTrigConv = ADC_EXTERNALTRIG_T6_TRGO;
    hadc1.Init.ExternalTrigConvEdge = ADC_EXTERNALTRIGCONVEDGE_RISING;
    hadc1.Init.DMAContinuousRequests = ENABLE;
    hadc1.Init.Overrun = ADC_OVR_DATA_OVERWRITTEN;
    HAL_ADC_Init(&hadc1);
    __HAL_LINKDMA(&hadc1, DMA_Handle, hdma_adc1);

    // PA0 is ADC1 channel 1. Longest sample time because the FSR divider
    // is a high-impedance source and needs time to charge the ADC's capacitor.
    // 653 ADC cycles at 4 MHz is about 163 us, well inside the 1 ms between triggers.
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

static void timer_init(void)
{
    __HAL_RCC_TIM6_CLK_ENABLE();

    // TIM6 is a basic timer, all it does is count and fire an "update" when it wraps.
    // Prescaler brings the clock down to 1 MHz, then it wraps every 1000 ticks = 1 kHz.
    // Assumes the APB1 timer clock equals SystemCoreClock (true while APB1 isn't divided).
    htim6.Instance = TIM6;
    htim6.Init.Prescaler = SystemCoreClock / 1000000 - 1;
    htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
    htim6.Init.Period = 1000000 / FORCE_SAMPLE_RATE_HZ - 1;
    htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
    HAL_TIM_Base_Init(&htim6);

    // Send that update event out as TRGO, which is what the ADC listens for.
    TIM_MasterConfigTypeDef master = {0};
    master.MasterOutputTrigger = TIM_TRGO_UPDATE;
    master.MasterOutputTrigger2 = TIM_TRGO2_RESET;
    master.MasterSlaveMode = TIM_MASTERSLAVEMODE_DISABLE;
    HAL_TIMEx_MasterConfigSynchronization(&htim6, &master);
}

void force_init(const force_cal_t *cal)
{
    cal_table = cal;
    dma_init();
    adc_init();
    timer_init();

    // ADC waits for triggers and DMA is ready, then start the timer to kick it all off.
    HAL_ADC_Start_DMA(&hadc1, (uint32_t *)adc_buf, BUF_LEN);
    HAL_TIM_Base_Start(&htim6);
}

uint16_t force_read_raw(void)
{
    return latest_avg;
}

float force_read_newtons(void)
{
    const force_cal_point_t *p = cal_table->points;
    uint8_t n = cal_table->count;
    uint16_t raw = latest_avg;

    if (raw <= p[0].raw) {
        return p[0].newtons;
    }
    // Past the top point: clamp instead of guessing (force_is_saturated() says so).
    if (raw >= p[n - 1].raw) {
        return p[n - 1].newtons;
    }

    // Find the two points either side of raw and draw a straight line between them.
    uint8_t i = 1;
    while (raw > p[i].raw) {
        i++;
    }
    float frac = (float)(raw - p[i - 1].raw) / (float)(p[i].raw - p[i - 1].raw);
    return p[i - 1].newtons + frac * (p[i].newtons - p[i - 1].newtons);
}

bool force_is_saturated(void)
{
    return latest_avg > cal_table->points[cal_table->count - 1].raw;
}

uint32_t force_sample_count(void)
{
    return sample_count;
}

void force_dma_irq(void)
{
    HAL_DMA_IRQHandler(&hdma_adc1);
}

// Average one half of the buffer and count the samples.
static void process_half(const uint16_t *half)
{
    uint32_t sum = 0;
    for (int i = 0; i < BUF_LEN / 2; i++) {
        sum += half[i];
    }
    latest_avg = sum / (BUF_LEN / 2);
    sample_count += BUF_LEN / 2;
}

// DMA filled the first half, it's now writing into the second half.
void HAL_ADC_ConvHalfCpltCallback(ADC_HandleTypeDef *hadc)
{
    (void)hadc;
    process_half(&adc_buf[0]);
}

// DMA filled the second half and wrapped back to the start.
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc)
{
    (void)hadc;
    process_half(&adc_buf[BUF_LEN / 2]);
}
