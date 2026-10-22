// FSR force sensor driver.
// TIM6 triggers ADC1 on PA0 at FORCE_SAMPLE_RATE_HZ, DMA moves the samples into
// a circular buffer, and each 50-sample half gets averaged in the DMA interrupt.
// Raw counts are turned into newtons with a calibration lookup table.

#ifndef FORCE_SENSOR_H
#define FORCE_SENSOR_H

#include <stdbool.h>
#include <stdint.h>

#define FORCE_SAMPLE_RATE_HZ 1000

// One known-weight point: raw ADC counts measured at a known force.
typedef struct {
    uint16_t raw;
    float newtons;
} force_cal_point_t;

// Calibration table. Points must be sorted by raw, lowest first.
// Readings between two points are linearly interpolated.
typedef struct {
    const force_cal_point_t *points;
    uint8_t count;
} force_cal_t;

// Bench placeholder until C2 delivers the SC2.8 constants.
extern const force_cal_t force_cal_placeholder;

// Sets up ADC1, DMA and TIM6 and starts sampling.
void force_init(const force_cal_t *cal);

// Average of the last 50 samples (50 ms), 0-4095.
uint16_t force_read_raw(void);

// Force in newtons from the calibration table.
float force_read_newtons(void);

// True when the reading is above the table's top point, so the newtons
// value is clamped to the top point instead of being guessed.
bool force_is_saturated(void);

// Total samples taken since force_init(), for checking the sample rate.
uint32_t force_sample_count(void);

// Call from DMA1_Channel1_IRQHandler.
void force_dma_irq(void);

#endif
