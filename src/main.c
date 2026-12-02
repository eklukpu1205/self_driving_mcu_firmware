#include "pico/stdlib.h"
#include "hardware/spi.h"
#include "hardware/i2c.h"
#include "hardware/timer.h"
#include "hardware/clocks.h"
#include "hardware/ticks.h"
#include "hardware/resets.h"
#include "hardware/adc.h"
#include "hardware/gpio.h"
#include <stdio.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

// Include subsystem headers
#include "comms_spi.h"
#include "safety_arbitration.h"
#include "sensor_interface.h"
#include "actuator_hal.h"
#include "encoder_feedback.h"
#include "hiwonder_driver.h"
#include "spi_protocol.h"

#define LOOP_PERIOD_US 20000 // 50 Hz
#define COMMAND_TIMEOUT_US 250000u // 250 ms with no packet --> stop

// spi counters for the stat print (static is only visible in the file)
static uint32_t spi_valid_packets = 0; // count good and bad packets
static uint32_t spi_bad_packets = 0;
static uint8_t spi_raw_hist[10];      // keep last 20 bytes received, last raw bytes, for debug
static uint32_t spi_raw_idx = 0;

// turns microseconds into text like 12.345
static void fmt_t(char *buf, uint64_t us) {
    uint64_t ms = us / 1000u; // convert to ms
    sprintf(buf, "%lu.%03lu", (unsigned long)(ms / 1000u), (unsigned long)(ms % 1000u)); // %03lu allow 3 digits/ 
}

// Flag set by the 50 Hz hardware timer interrupt
static volatile bool tick_50hz = false;

// heartbeat led
#define HEARTBEAT_PIN 22          // UD1

// battery voltage, divider R17 100k / R18 22k into gpio40 (adc0) TIDR 10-3
#define VBAT_ADC_PIN     40
#define VBAT_ADC_INPUT   0 // channel 0
#define VBAT_DIVIDER     ((100.0f + 22.0f) / 22.0f) // undo voltage division
#define VBAT_D2_DROP_V   0.30f    // measured after D2 which drops 0.3 V so we add it back
#define ADC_VREF_V       3.3f // 3.3V on the ADC pin
#define VBAT_LOW_V       10.5f //threshold for low
#define VBAT_CAL_GAIN    0.943f   // correction factor

static void battery_adc_init(void) { // TIDR 10-3
    // adc needs a clock since we skip the normal clock init
    clock_configure_undivided(clk_adc, 0, CLOCKS_CLK_ADC_CTRL_AUXSRC_VALUE_ROSC_CLKSRC_PH, 45530000); //gice adc a clock
    adc_init(); // turn on ADC
    adc_gpio_init(VBAT_ADC_PIN); // sets GPIO40 to analog mode
    adc_select_input(VBAT_ADC_INPUT); // choose channel 0
}

// avg of 16 samples
static float battery_read_volts(void) { // TIDR 10-3
    uint32_t sum = 0;
    for (int i = 0; i < 16; i++) sum += adc_read(); // adds 16 samples of adc
    float v_pin = ((float)sum / 16.0f) * ADC_VREF_V / 4096.0f; // sum/16 = average * 3.3/4096 (converts to pin voltage, ADC is 12 bit)
    return v_pin * VBAT_DIVIDER * VBAT_CAL_GAIN + VBAT_D2_DROP_V; // real voltage
}

// Query the motor type from the Hiwonder motor board on i2c1 (addr 0x34, reg 0x14)
static int query_motor_type(uint8_t *type_out) {
    uint8_t reg = MOTOR_TYPE_ADDR; //register to be read
    if (i2c_write_timeout_us(i2c1, HI_WONDER_I2C_ADDR, &reg, 1, true, 5000) != 1) { //sends the register number, give up after 5 ms. 
        return -1;
    }
    uint8_t val = 0xFF;
    if (i2c_read_timeout_us(i2c1, HI_WONDER_I2C_ADDR, &val, 1, false, 5000) != 1) { //reads 1 byte. false = release the bus at the end.
        return -2;
    }
    if (type_out) {
        *type_out = val; // hands back the value
    }
    return 0;
}

// 50 Hz Hardware Timer Interrupt Callback
static bool timer_50hz_callback(struct repeating_timer *t) {
    (void)t;
    tick_50hz = true; // 20 ms have passed
    return true; // Keep repeating every 20 ms
}

int main(void) {
    clock_set_reported_hz(clk_ref, 11380000); //it tells the SDK clok_ref runs at 11.38MHz
    clock_set_reported_hz(clk_sys, 45530000); // same for the main clock
    clock_configure_undivided(clk_peri, 0, CLOCKS_CLK_PERI_CTRL_AUXSRC_VALUE_CLK_SYS, 45530000); //gives clk_peri a clock taken from clk_sys
    tick_start(TICK_TIMER0, 11); // the timer needs a 1 Mhz tick, so 11.38Mhz / 11 = 1
    unreset_block_mask_wait_blocking( // take the peripherals out of reset (GPIO, timer, I2C, SPI, PWM UART, PIO, DMA)
        RESETS_RESET_IO_BANK0_BITS | RESETS_RESET_PADS_BANK0_BITS |
        RESETS_RESET_TIMER0_BITS   | RESETS_RESET_I2C0_BITS |
        RESETS_RESET_I2C1_BITS     | RESETS_RESET_SPI0_BITS |
        RESETS_RESET_SPI1_BITS     | RESETS_RESET_PWM_BITS  |
        RESETS_RESET_UART0_BITS    | RESETS_RESET_UART1_BITS |
        RESETS_RESET_PIO0_BITS     | RESETS_RESET_PIO1_BITS |
        RESETS_RESET_DMA_BITS);

    stdio_init_all(); // turn on printf over UART
    // Allow brief time for USB serial/clocks to stabilize
    sleep_ms(250); // wait 250 ms so first message isnt lost
    printf("\n[BOOT] Proton control firmware started (clk_sys = ROSC ~45.5 MHz), heartbeat LED on GPIO22\n");

    // Initialize actuators (PWM servo and motor I2C driver) to safe neutral/halt state
    actuator_hal_init(); // servo PWM + motor I2c + motor type 0

    // heartbeat led + battery adc
    gpio_init(HEARTBEAT_PIN);
    gpio_set_dir(HEARTBEAT_PIN, GPIO_OUT); // set as output
    gpio_put(HEARTBEAT_PIN, 1); // turn on TIDR 10-2
    battery_adc_init(); // set up ADC
    {
        int mv = (int)(battery_read_volts() * 1000.0f); // reads the battery in millivolts as an integer )(because printf("%f") wasnt working)
        printf("[Main]: Battery at boot: %d.%02d V\n", mv / 1000, (mv % 1000) / 10);
    }

    // Query and verify motor type at startup from i2c1 (HI_WONDER_I2C_ADDR)
    uint8_t startup_motor_type = 0xFF;
    int err = query_motor_type(&startup_motor_type); //checks that the hiwonder answers and prints the type of the error
    if (err == 0) {
        printf("[Main]: Motor type initialized on i2c1 (addr 0x%02X, reg 0x%02X): %u\n",
               HI_WONDER_I2C_ADDR, MOTOR_TYPE_ADDR, startup_motor_type);
    } else {
        printf("[Main]: Failed to read initial motor type from i2c1 (err=%d)\n", err);
    }

    // Initialize sensors (encoders and ToF)
    sensors_init(); // encoder + ToF + ID test (TIDR 10-4)

    // Initializes SPI1 slave and enables SPI1_IRQ background handler
    comms_spi_init(); // starts listening to the Jetson

    // Start the 50 Hz hardware timer interrupt
    struct repeating_timer timer;
    add_repeating_timer_us(-LOOP_PERIOD_US, timer_50hz_callback, NULL, &timer); // start the 50 HZ timer, the - means evet 20ms counted from when the last one started to avoid drift. 

    uint8_t frame[SPI_CMD_BYTES]; // where the packet gets assembled
    unsigned used = 0; // how many bytes are in it so far
    SpiCommand latest_cmd = {0}; // the last valid command (effort, steering, brake)
    bool have_command = false; // has at least 1 valid command arrived yet?
    bool command_timeout = false; // are we in timeout?

    uint64_t now;
    uint64_t last_valid_us = time_us_64(); //when the last good packet arrived

    EncoderFeedback wheel_feedback = {0}; //where the encoders save their data

    while (true) {
        
        // Read bytes from the ring buffer populated by SPI1_IRQ
        uint8_t b;
        while (comms_spi_read_byte(&b)) { // while there are bytes in the buffer
            spi_raw_hist[spi_raw_idx++ % 10u] = b;
            frame[used++] = b; // add each one to the packet
            
            // Framing synchronization state machine:
            // Byte 0 must match low byte of SPI_CMD_MAGIC (0x5A)
            if (used == 1) {
                if (frame[0] != (uint8_t)(SPI_CMD_MAGIC & 0xFF)) { // is byte 0 == 0x5A?
                    used = 0; // throw away
                }
            } 
            // Byte 1 must match high byte of SPI_CMD_MAGIC (0xA5)
            else if (used == 2) {
                if (frame[1] != (uint8_t)((SPI_CMD_MAGIC >> 8) & 0xFF)) {
                    // If byte 1 happens to be 0x5A, slide it to byte 0
                    if (frame[1] == (uint8_t)(SPI_CMD_MAGIC & 0xFF)) {
                        frame[0] = frame[1];
                        used = 1;
                    } else {
                        used = 0;
                    }
                }
            } 
            // Complete 10-byte packet received: validate and decode
            else if (used == SPI_CMD_BYTES) {
                SpiCommand cmd;
                if (spi_command_decode(frame, &cmd)) {
                    ++spi_valid_packets;
                    if (cmd.emergency_brake && !latest_cmd.emergency_brake) {
                        // e-stop, stop right away
                        actuator_hal_set_throttle_effort(0);
                        actuator_hal_set_steering_pulse_us(PULSE_NEUTRAL_US);
                        char tb[20];
                        fmt_t(tb, time_us_64());
                        printf("[BRAKE] t=%s e-stop received (seq=%u) -> motors stopped\n", tb, cmd.sequence);
                    }
                    latest_cmd = cmd;
                    have_command = true;
                    last_valid_us = time_us_64();
                    command_timeout = false;
                    used = 0;
                } else {
                    ++spi_bad_packets;
                    // Frame validation failed (CRC mismatch or out-of-range value).
                    // Slide forward searching for the next 0x5A to regain sync.
                    size_t next_sync = 1;
                    while (next_sync < SPI_CMD_BYTES && frame[next_sync] != (uint8_t)(SPI_CMD_MAGIC & 0xFF)) {
                        next_sync++;
                    }
                    if (next_sync < SPI_CMD_BYTES) {
                        size_t remaining = SPI_CMD_BYTES - next_sync;
                        memmove(frame, &frame[next_sync], remaining);
                        used = remaining;
                        if (used >= 2 && frame[1] != (uint8_t)((SPI_CMD_MAGIC >> 8) & 0xFF)) {
                            if (frame[1] == (uint8_t)(SPI_CMD_MAGIC & 0xFF)) {
                                frame[0] = frame[1];
                                used = 1;
                            } else {
                                used = 0;
                            }
                        }
                    } else {
                        used = 0;
                    }
                }
            }
        }

        // Check command safety timeout (250 ms without valid packet)
        now = time_us_64();
        if (!command_timeout && (now - last_valid_us > COMMAND_TIMEOUT_US)) { // if 250ms pass without a good packet, have_command = false, stop, print timeout once
            command_timeout = true; // just print it once that is why we have !command_timeout
            have_command = false; 
            actuator_hal_emergency_halt();
            char tt[20];
            fmt_t(tt, now); //converts the time into a good format. 
            printf("[SPI] t=%s TIMEOUT: no valid command for %lu ms -> motors stopped\n",
                   tt, (unsigned long)((now - last_valid_us) / 1000u));
        }

        // 50 Hz MCU control scheduler triggered precisely by the timer interrupt
        if (tick_50hz) {
            tick_50hz = false; // lower the flag so it doesnt run again until the next tick. 

            // heartbeat, 1 hz TIDR 10-2
            static uint64_t hb_next_us = 0; // static inside a function means the variable keeps its value between passes (it's only set to 0 the first time)
            if (time_us_64() >= hb_next_us) { //is it time yet? 
                hb_next_us = time_us_64() + 500000u; //next in 0.5s
                gpio_xor_mask(1u << HEARTBEAT_PIN); // flips LED on and off, every 0.5s. 0^1 = 1, 1^1=0. it toggles, whtherever it was it becomes opposite.
            } // we toggle bit 22

            // tof safety check, TIDR 3-2
            bool system_safe = !safety_check(); // safety_check retunrs true if it has to stop

            // send command to motors and servo
            static int applied_effort = 0;
            static int applied_steer_us = PULSE_NEUTRAL_US;
            static bool motor_i2c_ok = true;
            const char *state;
            if (system_safe && have_command && !latest_cmd.emergency_brake && !command_timeout) { // all 4 conditions must hold to drive. TIDR 4-1, 3-1, 3-3
                applied_effort = latest_cmd.target_motor_effort; // copy command from jetson
                applied_steer_us = latest_cmd.target_steering_pulse_us; // copy command from Jetson
                motor_i2c_ok = actuator_hal_set_throttle_effort((float)applied_effort);
                actuator_hal_set_steering_pulse_us((uint16_t)applied_steer_us);
                state = "DRIVE";
            } else {
                applied_effort = 0;
                applied_steer_us = PULSE_NEUTRAL_US;
                motor_i2c_ok = actuator_hal_set_throttle_effort(0);
                actuator_hal_set_steering_pulse_us(PULSE_NEUTRAL_US);
                if (!system_safe) {
                    state = safety_tof_fault() ? "STOP_TOF_FAULT" : "STOP_OBSTACLE";
                } else if (!have_command || command_timeout) {
                    state = "STOP_NO_COMMAND";
                } else {
                    state = "STOP_E_BRAKE";
                }
            }
            // if motor i2c keeps failing try to recover the bus
            // (hiwonder keeps the last command so the car wont stop on its own)
            static uint32_t motor_fail_ticks = 0;
            static bool motor_link_lost = false;
            static uint64_t motor_last_recover_us = 0;
            static uint32_t motor_recover_tries = 0;
            if (!motor_i2c_ok) {
                uint64_t tnow = time_us_64();
                if (++motor_fail_ticks >= 5 && !motor_link_lost) {
                    motor_link_lost = true;
                    motor_recover_tries = 0;
                    char tl[20];
                    fmt_t(tl, tnow);
                    printf("[MOTOR] t=%s LINK LOST: I2C writes failing -> recovering bus\n", tl);
                }
                if (motor_link_lost && tnow - motor_last_recover_us >= 200000u) {
                    motor_last_recover_us = tnow;
                    motor_recover_tries++;
                    actuator_hal_i2c_recover();
                    actuator_hal_set_throttle_effort(0);
                }
            } else {
                if (motor_link_lost) {
                    char tl[20];
                    fmt_t(tl, time_us_64());
                    printf("[MOTOR] t=%s link recovered after %lu bus recoveries\n", tl,
                           (unsigned long)motor_recover_tries);
                }
                motor_fail_ticks = 0;
                motor_link_lost = false;
            }

            static const char *prev_state = "";
            if (strcmp(state, prev_state) != 0) { // compates texts, returns 0 if they are equal. So only print when the state changes
                char ts[20];
                fmt_t(ts, time_us_64());
                printf("[STATE] t=%s %s\n", ts, state);
                prev_state = state;
            }

            // Read board-processed encoder telemetry updates
            sensors_update(&wheel_feedback); //reads the counts from the HiWonder

            // status print every 1s
            static uint64_t stat_last_us = 0;
            uint64_t stat_now = time_us_64();
            if (stat_now - stat_last_us >= 1000000u) { // Has 1 second passed?
                static uint32_t prev_valid = 0;
                uint32_t elapsed_ms = (uint32_t)((stat_now - stat_last_us) / 1000u);
                stat_last_us = stat_now;
                uint32_t cmd_rate = elapsed_ms ? (uint32_t)(((uint64_t)(spi_valid_packets - prev_valid) * 1000u) / elapsed_ms) : 0; // packets per second = (valid - prev_valid) * 1000/elapsed_ms
                prev_valid = spi_valid_packets;

                uint8_t motor_type = 0xFF;
                bool motor_reply = (query_motor_type(&motor_type) == 0); //ask again motor type, check if its alive

                int tof_mm; uint32_t tof_rate; bool tof_fault; bool obst;
                safety_get_status(&tof_mm, &tof_rate, &tof_fault, &obst); // gets the distance, ToF rate, fault and obstacle from the safety code

                float vbat = battery_read_volts(); // TIDR 10-3
                int vbat_mv = (int)(vbat * 1000.0f); // battery in mV. 

                char ts[20];
                fmt_t(ts, time_us_64());
                printf("[STAT] t=%s | cmd=%luHz valid=%lu bad=%lu seq=%u eff=%d steer=%dus brake=%u",
                       ts, (unsigned long)cmd_rate, (unsigned long)spi_valid_packets,
                       (unsigned long)spi_bad_packets, latest_cmd.sequence,
                       latest_cmd.target_motor_effort, latest_cmd.target_steering_pulse_us,
                       latest_cmd.emergency_brake); // rime, cmd rate, valid/bad, seq, effort, steering, brake
                printf(" | motor_i2c=%s type=%d eff_out=%d | servo=%dus",
                       (motor_reply && motor_i2c_ok) ? "OK" : "FAIL", motor_reply ? motor_type : -1,
                       applied_effort, applied_steer_us); // motor i2c=OK only if write and read work, pluys motor type, effort sent, servo.
                if (tof_fault)                 printf(" | tof=FAULT");
                else if (tof_mm == 65535)      printf(" | tof=far");
                else if (tof_mm < 0)           printf(" | tof=--");
                else                           printf(" | tof=%dmm", tof_mm);
                printf(" @%luHz | batt=%d.%02dV%s | %s\n", (unsigned long)tof_rate,
                       vbat_mv / 1000, (vbat_mv % 1000) / 10,
                       vbat < VBAT_LOW_V ? " LOW" : "", state);
            } // // 11675mv -> "11.67V | DRIVE", 10375mv -> "10.37V LOW | DRIVE" (LOW if < 10.5v)
            // // 10375mv: /1000 = 10 (volts), %1000 = 375 (leftover mv), /10 = 37 (2 decimals) -> "10.37V"
                // adds " LOW" if vbat < 10.5v, then prints the state
        }

        // Does nothing, just marks the busy loop. 
        tight_loop_contents();
    }
    return 0;
}
