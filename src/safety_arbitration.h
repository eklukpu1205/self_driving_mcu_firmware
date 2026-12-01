#include "sensor_interface.h"
#include "actuator_hal.h"
#include <stdbool.h>
#include <stdint.h>

// returns true if the car has to stop (obstacle or tof fault)
bool safety_check(void);

bool safety_tof_fault(void);

// for the stat print
void safety_get_status(int *mm, uint32_t *rate_hz, bool *tof_fault, bool *obstacle_stop);
