#pragma once
#include "hardware/i2c.h"

// unstick i2c bus (9 clocks + stop) then init again
void i2c_bus_recover(i2c_inst_t *i2c, uint sda, uint scl, uint baud);
