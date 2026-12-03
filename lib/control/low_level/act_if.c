#include "act_if.h"

#include <math.h>
#include "control_params.h"

_Static_assert(POT_CAL_RAW_A != POT_CAL_RAW_B, "pot calibration points must differ");
_Static_assert(POT_CAL_MM_A != POT_CAL_MM_B, "pot calibration points must differ");

_Static_assert(POT_MEDIAN_N == 5, "act_median5() is written for 5 samples");

static volatile bool stopped;
static uint16_t pot_buf[POT_MEDIAN_N];
static unsigned pot_idx;

void act_init(void)
{
    // C3's init leaves the motor off and puts TIM3 CH1 back in PWM mode, undoing act_stop().
    // C3's own placeholder cal (Helen 2026-11-20): its soft limits stay where C3 set them.
    // Our mm come from the measured two-point cal (act_pos_mm_from_raw), not from this struct.
    actuator_init(&actuator_cal_placeholder);
    stopped = false;
    actuator_set_duty(0);
}

float act_counts_to_mm(uint16_t raw, const actuator_cal_t *cal)
{
    float span = (float)cal->raw_extended - (float)cal->raw_retracted;
    if (span == 0.0f) {
        return NAN;
    }
    return ((float)raw - (float)cal->raw_retracted) / span * cal->stroke_mm;
}

float act_pos_mm_from_raw(uint16_t raw)
{
    return POT_MM_FROM_RAW(raw);
}

uint16_t act_median5(const uint16_t v[POT_MEDIAN_N])
{
    uint16_t s[POT_MEDIAN_N];
    for (int i = 0; i < POT_MEDIAN_N; i++) {
        s[i] = v[i];
    }
    for (int i = 1; i < POT_MEDIAN_N; i++) {        // insertion sort, 5 values
        uint16_t x = s[i];
        int j = i - 1;
        while (j >= 0 && s[j] > x) {
            s[j + 1] = s[j];
            j--;
        }
        s[j + 1] = x;
    }
    return s[POT_MEDIAN_N / 2];
}

void act_pos_filter_reset(void)
{
    uint16_t raw = actuator_read_raw();
    for (int i = 0; i < POT_MEDIAN_N; i++) {
        pot_buf[i] = raw;
    }
    pot_idx = 0;
}

static uint16_t pot_last;

float act_pos_mm_update(void)
{
    pot_last = actuator_read_raw();
    pot_buf[pot_idx] = pot_last;
    pot_idx = (pot_idx + 1u) % POT_MEDIAN_N;
    return act_pos_mm_from_raw(act_median5(pot_buf));
}

uint16_t act_pos_raw_last(void)
{
    return pot_last;
}

static int16_t u_to_duty(float u)
{
    if (isnan(u)) {
        return 0;               // explicit: fminf/fmaxf would turn NaN into full scale
    }
    if (u > 1.0f) {
        u = 1.0f;
    } else if (u < -1.0f) {
        u = -1.0f;
    }
    return (int16_t)lroundf(u * (float)ACTUATOR_DUTY_MAX);
}

void act_set_output(float u, float x)
{
    int16_t duty = stopped ? 0 : u_to_duty(u);

    // Second position guard (the PID has the first), on the filtered position. A bad reading means no drive.
    if (isnan(x) || (duty > 0 && x >= X_CMD_MAX_MM) || (duty < 0 && x <= X_CMD_MIN_MM)) {
        duty = 0;
    }
    actuator_set_duty(duty);
}

void act_stop(void)
{
    stopped = true;
    act_hw_stop();
}

#if defined(STM32G474xx)
#include "stm32g4xx.h"

// Same pins as C3's driver (actuator.c:4-10): ENA = TIM3 CH1 on PB4, IN1 = PB5, IN2 = PB10.
// Registers only, no HAL: safe in any handler. Ignored if the clocks aren't on yet.
void act_hw_stop(void)
{
    // Force CH1 inactive (OC1M = 0100): ENA low at once. A compare write alone waits for the
    // next PWM period (preload). C3's driver never writes OC1M, so this holds until act_init().
    TIM3->CCMR1 = (TIM3->CCMR1 & ~TIM_CCMR1_OC1M) | TIM_CCMR1_OC1M_2;
    TIM3->CCR1 = 0;
    GPIOB->BSRR = GPIO_BSRR_BR5 | GPIO_BSRR_BR10;   // IN1, IN2 low
}
#endif
