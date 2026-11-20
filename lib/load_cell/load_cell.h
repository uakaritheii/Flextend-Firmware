// Load cell driver: 10 kg bar cell through an HX711, bit-banged on two GPIOs.
//   SCK  -> PA8 (D7), output
//   DOUT -> PA9 (D8), input with pull-up
// The HX711 pulls DOUT low when a new 24-bit reading is ready (10 or 80 per
// second depending on its RATE pin). load_cell_update() checks for that every
// pass of the main loop and clocks the reading out, so nothing ever waits on it.

#ifndef LOAD_CELL_H
#define LOAD_CELL_H

#include <stdbool.h>
#include <stdint.h>

// The cell is linear, so one number does it: counts per newton after tare.
typedef struct {
    float counts_per_newton;
} load_cell_cal_t;

// Rough guess from the 1 mV/V spec until we hang known weights on it.
extern const load_cell_cal_t load_cell_cal_placeholder;

// Sets up the two pins and starts a tare.
void load_cell_init(const load_cell_cal_t *cal);

// Call every pass of the main loop. Reads the HX711 if it has data ready.
void load_cell_update(void);

// Latest reading straight from the HX711, signed 24-bit.
int32_t load_cell_read_raw(void);

// Latest reading minus the tare offset.
int32_t load_cell_read_net(void);

// Net reading in newtons from the calibration.
float load_cell_read_newtons(void);

// Zeroes the reading by averaging the next few samples. Nothing on the cell while it runs.
void load_cell_tare(void);
bool load_cell_taring(void);

// True when the HX711 is pinned at its max or min, i.e. overloaded or a signal wire is off.
bool load_cell_is_saturated(void);

// False when no reading has arrived for a while: check VCC, GND, DT and SCK.
bool load_cell_alive(void);

// Total readings since load_cell_init(), for checking the 10 vs 80 per second rate.
uint32_t load_cell_sample_count(void);

#endif
