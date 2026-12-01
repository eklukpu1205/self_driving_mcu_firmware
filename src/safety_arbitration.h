#include "sensor_interface.h"
#include "actuator_hal.h"
#include <stdbool.h>
#include <stdint.h>

// Called every 50 Hz tick. Reads the ToF once and returns true when the vehicle
// must be stopped (obstacle, 1 s hold after obstacle, or ToF fault).
bool safety_check(void);

// True while the ToF has given no valid reading for > 250 ms (TIDR 3-3).
bool safety_tof_fault(void);

// Status for the 1 Hz [STAT] line.
// mm: last distance (-1 none, 65535 = nothing in range); rate: new readings in the last second.
void safety_get_status(int *mm, uint32_t *rate_hz, bool *tof_fault, bool *obstacle_stop);
