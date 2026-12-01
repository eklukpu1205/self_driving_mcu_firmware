// safety_arbitration.c
// TIDR 3-1: emergency stop at a fixed distance (EMERGENCY_STOP_DISTANCE_MM)
// TIDR 3-2: counts new ToF readings per second (reported in [STAT])
// TIDR 3-3: if the ToF fails / disconnects (no valid reading for 250 ms) -> motors stopped
// TIDR 4-1: after an obstacle stop, stay stopped >= 1 s after the obstacle is removed
#include "safety_arbitration.h"
#include "sensor_interface.h"
#include "actuator_hal.h"
#include "pico/stdlib.h"
#include <stdio.h>

#define EMERGENCY_STOP_DISTANCE_MM 500      // 0.50 m
#define TOF_FAULT_TIMEOUT_US       250000u  // no valid reading for 250 ms = fault
#define OBSTACLE_HOLD_US           1000000u // 1 s hold after the obstacle is gone
#define TOF_REINIT_PERIOD_US       1000000u // retry ToF init once per second while faulted
#define TOF_NO_TARGET_MM           65535    // driver value: nothing in range

static bool started = false;
static uint64_t last_good_us = 0;
static bool fault = false;
static uint64_t last_reinit_us = 0;
static bool obstacle = false;
static uint64_t clear_since_us = 0;
static int last_mm = -1;
static uint32_t reads_window = 0, reads_last_sec = 0;
static uint64_t window_start_us = 0;

static void fmt_t(char *buf, uint64_t us) {
    uint64_t ms = us / 1000u;
    sprintf(buf, "%lu.%03lu", (unsigned long)(ms / 1000u), (unsigned long)(ms % 1000u));
}

bool safety_check(void) {
    uint64_t now = time_us_64();
    char t[20];
    if (!started) {
        started = true;
        last_good_us = now;
        window_start_us = now;
    }

    int mm = sensors_tof_read_mm();
    now = time_us_64();

    // ---- new reading (TIDR 3-2) ----
    if (mm >= 0) {
        last_good_us = now;
        last_mm = mm;
        reads_window++;
        if (fault) {
            fault = false;
            fmt_t(t, now);
            printf("[TOF] t=%s recovered, readings back\n", t);
        }
    }
    if (now - window_start_us >= 1000000u) {
        reads_last_sec = reads_window;
        reads_window = 0;
        window_start_us = now;
    }

    // ---- ToF fault (TIDR 3-3) ----
    if (!fault && (now - last_good_us > TOF_FAULT_TIMEOUT_US)) {
        fault = true;
        last_reinit_us = now;
        fmt_t(t, now);
        printf("[TOF] t=%s FAULT: no valid reading for %lu ms -> MOTORS STOPPED\n",
               t, (unsigned long)((now - last_good_us) / 1000u));
    }
    if (fault && (now - last_reinit_us >= TOF_REINIT_PERIOD_US)) {
        last_reinit_us = now;
        sensors_tof_reinit();   // try to recover if the sensor is plugged back in
    }

    // ---- obstacle stop + 1 s hold (TIDR 3-1, 4-1) ----
    bool close = (mm >= 0 && mm != TOF_NO_TARGET_MM && mm < EMERGENCY_STOP_DISTANCE_MM);
    if (close) {
        if (!obstacle) {
            fmt_t(t, now);
            printf("[OBST] t=%s STOP: obstacle at %d mm (< %d mm)\n", t, mm, EMERGENCY_STOP_DISTANCE_MM);
        } else if (clear_since_us != 0) {
            fmt_t(t, now);
            printf("[OBST] t=%s obstacle back at %d mm, hold restarted\n", t, mm);
        }
        obstacle = true;
        clear_since_us = 0;
    } else if (obstacle && mm >= 0) {
        if (clear_since_us == 0) {
            clear_since_us = now;
            fmt_t(t, now);
            printf("[OBST] t=%s clear, holding stop for %lu ms\n", t, (unsigned long)(OBSTACLE_HOLD_US / 1000u));
        } else if (now - clear_since_us >= OBSTACLE_HOLD_US) {
            obstacle = false;
            fmt_t(t, now);
            printf("[OBST] t=%s RESUME allowed (held %lu ms after clear)\n",
                   t, (unsigned long)((now - clear_since_us) / 1000u));
            clear_since_us = 0;
        }
    }

    bool unsafe = fault || obstacle;
    if (unsafe) {
        actuator_hal_emergency_halt();
    }
    return unsafe;
}

bool safety_tof_fault(void) {
    return fault;
}

void safety_get_status(int *mm, uint32_t *rate_hz, bool *tof_fault, bool *obstacle_stop) {
    if (mm) *mm = last_mm;
    if (rate_hz) *rate_hz = reads_last_sec;
    if (tof_fault) *tof_fault = fault;
    if (obstacle_stop) *obstacle_stop = obstacle;
}
