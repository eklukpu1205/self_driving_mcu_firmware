// safety_arbitration.c
// tof emergency stop, 1s hold after obstacle, and stop if tof fails
#include "safety_arbitration.h"
#include "sensor_interface.h"
#include "actuator_hal.h"
#include "pico/stdlib.h"
#include <stdio.h>

#define EMERGENCY_STOP_DISTANCE_MM 250
#define TOF_FAULT_TIMEOUT_US       250000u
#define OBSTACLE_HOLD_US           2000000u
#define TOF_REINIT_PERIOD_US       1000000u
#define TOF_NO_TARGET_MM           65535    // nothing in range
#define OBST_CONFIRM_READINGS      2        // readings in a row before stopping

static bool started = false; //so the first pass intializes the timers
static uint64_t last_good_us = 0; //when the last valid reading came
static bool fault = false; //are we in ToF fault?
static uint64_t last_reinit_us = 0; 
static bool obstacle = false; // are we stopped for an obstacle
static uint64_t clear_since_us = 0; // when the obstacle was cleared
static int last_mm = -1;
static uint32_t close_count = 0; // how many close readings in a row
static uint32_t reads_window = 0, reads_last_sec = 0; // reading counter for the rate (TIDR 3-2)
static uint64_t window_start_us = 0;

static void fmt_t(char *buf, uint64_t us) { // time_us_64() = 45120873 µs   →   fmt_t   →   "45.120"
    uint64_t ms = us / 1000u;
    sprintf(buf, "%lu.%03lu", (unsigned long)(ms / 1000u), (unsigned long)(ms % 1000u)); //print into buf
}
// TIDR 3-2
bool safety_check(void) {
    uint64_t now = time_us_64();
    char t[20];
    if (!started) {
        started = true;
        last_good_us = now;
        window_start_us = now;
    }

    int mm = sensors_tof_read_mm(); //get measurement
    now = time_us_64();

    // new reading
    if (mm >= 0) { //good reading so count it
        last_good_us = now;
        last_mm = mm;
        reads_window++; //count reading (+1 to counter)
        if (fault) {
            fault = false;
            fmt_t(t, now);
            printf("[TOF] t=%s recovered, readings back\n", t);
        }
    }
    if (now - window_start_us >= 1000000u) { //if 1 second has passed (each reading takkes ~45 ms, so we are close to 1second)
        reads_last_sec = reads_window; // every 1 second we store the counter in reads_last_sec and reset it to 0
        reads_window = 0;
        window_start_us = now;
    }

    // tof fault TIDR 3-3
    if (!fault && (now - last_good_us > TOF_FAULT_TIMEOUT_US)) { // if we are not in fault AND no valid reading for 250 ms
        fault = true;
        last_reinit_us = now;
        fmt_t(t, now);
        printf("[TOF] t=%s FAULT: no valid reading for %lu ms -> MOTORS STOPPED\n",
               t, (unsigned long)((now - last_good_us) / 1000u));
    }
    if (fault && (now - last_reinit_us >= TOF_REINIT_PERIOD_US)) { // if we are in fault and more than 1 second has happened sicne last attempt try to reinitialize. 
        last_reinit_us = now;
        sensors_tof_reinit();
    }

    // obstacle stop + hold // TIDR 3-1 and TIDR 4-1
    bool close_now = (mm >= 0 && mm != TOF_NO_TARGET_MM && mm < EMERGENCY_STOP_DISTANCE_MM);
    if (mm >= 0) {
        close_count = close_now ? close_count + 1 : 0; // if it close_now we increase close_count by 1
    }
    // need 2 close readings to stop so one bad reading doesnt stop the car
    bool close = obstacle ? close_now : (close_count >= OBST_CONFIRM_READINGS); // if already stopped for an obstacle (obstacle = true), close = close_now, else: we dont set close until close_count >=2
    if (close) { // if there is an obstacle ahead
        if (!obstacle) { // we were driving and stopped, we print it
            fmt_t(t, now);
            printf("[OBST] t=%s STOP: obstacle at %d mm (< %d mm)\n", t, mm, EMERGENCY_STOP_DISTANCE_MM);
        } else if (clear_since_us != 0) { // we were counting the 1 second and the obstacle is back
            fmt_t(t, now);
            printf("[OBST] t=%s obstacle back at %d mm, hold restarted\n", t, mm);
        }
        // else, something is still close and we are still sopped
        obstacle = true; //stay stopped
        clear_since_us = 0;
        // we are stopped but there is no more obstacle ahead (TIDR 4-1)
    } else if (obstacle && mm >= 0) {
        if (clear_since_us == 0) {
            clear_since_us = now; //start counting time since the obstacle was removed
            fmt_t(t, now);
            printf("[OBST] t=%s clear, holding stop for %lu ms\n", t, (unsigned long)(OBSTACLE_HOLD_US / 1000u)); // hold for 1 second
        } else if (now - clear_since_us >= OBSTACLE_HOLD_US) { // the 1 second pass so continue
            obstacle = false;
            fmt_t(t, now);
            printf("[OBST] t=%s RESUME allowed (held %lu ms after clear)\n",
                   t, (unsigned long)((now - clear_since_us) / 1000u));
            clear_since_us = 0;
        }
    }

    bool unsafe = fault || obstacle; // TIDR 3-4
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
    if (obstacle_stop) *obstacle_stop = obstacle;sa
}


// fmt_t
//Part	Calculation	Example	Meaning
//ms / 1000	45120 / 1000	45	whole seconds
//ms % 1000	45120 % 1000	120	leftover milliseconds (% = remainder of the division)
//"%lu"		45	prints the seconds
//"."		.	literal dot
//"%03lu"		120	ms with always 3 digits, padded with zeros