// P8-P linear actuator driver, through an L298N H-bridge module.
// TIM3 makes a 20 kHz PWM on ENA (PB4 / D5) for speed, IN1/IN2 (PB5 / D4, PB10 / D6)
// pick the direction. ADC2 free-runs on the feedback pot wiper (PA1 / A1) with 16x
// hardware averaging, and DMA keeps the newest reading in memory, so no interrupts.
// actuator_update() has to be called often (every pass of the main loop): it's what
// enforces the soft stroke limits, the stall cutoff and the 20% duty cycle limit.

#ifndef ACTUATOR_H
#define ACTUATOR_H

#include <stdbool.h>
#include <stdint.h>

// actuator_set_duty() takes -1000..1000, in tenths of a percent of full speed.
#define ACTUATOR_DUTY_MAX 1000

// Pot readings (raw counts) at the two ends of the stroke, and the stroke length.
// Either end can be the higher number, it depends on which way the pot is wired.
typedef struct {
    uint16_t raw_retracted;
    uint16_t raw_extended;
    float stroke_mm;
} actuator_cal_t;

// Bench placeholder until the real ends are measured on this actuator.
extern const actuator_cal_t actuator_cal_placeholder;

typedef enum {
    ACTUATOR_OK = 0,
    ACTUATOR_FAULT_STALL,    // driven but not moving, stopped to protect the motor
    ACTUATOR_FAULT_OVERUSE,  // ran more than the P8's 20% duty cycle allows
} actuator_fault_t;

// Sets up the pins, TIM3, ADC2 and DMA. Motor starts stopped.
void actuator_init(const actuator_cal_t *cal);

// + extends, - retracts, 0 stops. Ignored (stays stopped) while there's a fault.
void actuator_set_duty(int16_t duty);

// Call every loop pass. Runs the safety checks and updates the output.
void actuator_update(void);

// Newest pot reading, 0-4095.
uint16_t actuator_read_raw(void);

// Position in mm from the retracted end, using the calibration.
float actuator_read_mm(void);

// What's really being driven after the safety checks (0 when blocked).
int16_t actuator_get_duty(void);

// True when the command is being held back by a soft stroke limit.
bool actuator_at_limit(void);

actuator_fault_t actuator_get_fault(void);

// Clears a fault. Returns false (and keeps the fault) if an overuse fault
// hasn't cooled down yet.
bool actuator_clear_fault(void);

#endif
