#include "sensor_interface.h"
#include "encoder_config.h"
#include "hiwonder_driver.h"
#include "pico/stdlib.h"
#include <math.h>
#include "hardware/i2c.h"
#include "hardware/gpio.h"
#include <stdio.h>
#include "tof.h"
#include "i2c_recover.h"

static EncoderState encoder_state;
static bool encoder_ready;
static float actual_speed = NAN;
static const EncoderWheelConfig wheels[2] = {
    {ENCODER_LEFT_CHANNEL, ENCODER_LEFT_FORWARD_SIGN,
     ENCODER_LEFT_COUNTS_PER_WHEEL_REV, ENCODER_LEFT_CIRCUMFERENCE_M},
    {ENCODER_RIGHT_CHANNEL, ENCODER_RIGHT_FORWARD_SIGN,
     ENCODER_RIGHT_COUNTS_PER_WHEEL_REV, ENCODER_RIGHT_CIRCUMFERENCE_M}
};
//TIDR 3-1
#define TOF_ADDRESS 0x29
#define TOF_I2C_BUS i2c0   // J3
#define TOF_SDA_PIN 4
#define TOF_SCL_PIN 5
#define TOF_XSHUT_PIN 14   // shdn, has to be high
static bool tof_ready;
static void tof_id_test(int n);

// static bool tof_write_register(uint8_t reg, uint8_t value) {
//     uint8_t data[2] = {reg, value};

//     return i2c_write_blocking(
//         TOF_I2C_BUS,
//         TOF_ADDRESS,
//         data,
//         2,
//         false
//     ) == 2;
// }

// static bool tof_read_register(uint8_t reg, uint8_t *value) {
//     if (i2c_write_blocking(
//             TOF_I2C_BUS,
//             TOF_ADDRESS,
//             &reg,
//             1,
//             true
//         ) < 0) {
//         return false;
//     }

//     return i2c_read_blocking(
//         TOF_I2C_BUS,
//         TOF_ADDRESS,
//         value,
//         1,
//         false
//     ) == 1;
// }

// static bool tof_init(void) {
//     uint8_t model_id = 0;

//     i2c_init(TOF_I2C_BUS, 400 * 1000);

//     gpio_set_function(TOF_SDA_PIN, GPIO_FUNC_I2C);
//     gpio_set_function(TOF_SCL_PIN, GPIO_FUNC_I2C);

//     gpio_pull_up(TOF_SDA_PIN);
//     gpio_pull_up(TOF_SCL_PIN);

//     sleep_ms(20);

//     if (!tof_read_register(0xC0, &model_id)) {
//         printf("ToF: no I2C response at 0x29\n");
//         return false;
//     }

//     printf("ToF model ID: 0x%02X, expected 0xEE\n",
//         (unsigned int)model_id);

//     return model_id == 0xEE;
// }

// static bool tof_read_distance_mm(uint16_t *distance_mm) {
//     uint8_t status = 0;
//     uint8_t range_data[2] = {0, 0};
//     bool measurement_started = false;
//     bool measurement_ready = false;

//     if (!tof_write_register(0x00, 0x01)) {
//         return false;
//     }

//     for (int i = 0; i < 100; i++) {
//         uint8_t start = 0;

//         if (!tof_read_register(0x00, &start)) {
//             return false;
//         }

//         if ((start & 0x01) == 0) {
//             measurement_started = true;
//             break;
//         }

//         sleep_ms(1);
//     }

//     if (!measurement_started) {
//         return false;
//     }

//     for (int i = 0; i < 100; i++) {
//         if (!tof_read_register(0x13, &status)) {
//             return false;
//         }

//         if (status & 0x07) {
//             measurement_ready = true;
//             break;
//         }

//         sleep_ms(1);
//     }

//     if (!measurement_ready) {
//         return false;
//     }

//     uint8_t range_register = 0x1E;

//     if (i2c_write_blocking(
//             TOF_I2C_BUS,
//             TOF_ADDRESS,
//             &range_register,
//             1,
//             true
//         ) < 0) {
//         return false;
//     }

//     if (i2c_read_blocking(
//             TOF_I2C_BUS,
//             TOF_ADDRESS,
//             range_data,
//             2,
//             false
//         ) != 2) {
//         return false;
//     }

//     *distance_mm = ((uint16_t)range_data[0] << 8) | range_data[1];

//     tof_write_register(0x0B, 0x01);

//     return true;
// }
// TIDR 3-1
static bool tof_init(void) {
    // xshut high so the tof is on
    gpio_init(TOF_XSHUT_PIN);
    gpio_set_dir(TOF_XSHUT_PIN, GPIO_OUT);
    gpio_put(TOF_XSHUT_PIN, 1);
    sleep_ms(10);

    i2c_init(TOF_I2C_BUS, 100000); // i2c at 100kHz (we make it slow so its more tolerant to noise)

    gpio_set_function(TOF_SDA_PIN, GPIO_FUNC_I2C);
    gpio_set_function(TOF_SCL_PIN, GPIO_FUNC_I2C);
    gpio_pull_up(TOF_SDA_PIN);
    gpio_pull_up(TOF_SCL_PIN);

    sleep_ms(50);

    // Does sensor configuration and calibration.
    return tofInit(0, TOF_ADDRESS, 1) != 0;
}

// Configure only the MCU bus, not the board's motor mode or encoder polarity.
void sensors_init(void) {
    encoder_feedback_reset(&encoder_state);
    actual_speed = NAN;
    encoder_ready = ENCODER_ENABLED &&
        hiwonder_init(ENCODER_I2C_BUS, ENCODER_SDA_PIN, ENCODER_SCL_PIN,
                      ENCODER_I2C_BAUDRATE, ENCODER_TRANSFER_TIMEOUT_US);
    tof_ready = tof_init();
    printf("ToF initialization: %s\n", tof_ready ? "OK" : "FAILED");
    tof_id_test(100); // test the toF ID TIDR 10-4
}

// read tof id (0xC0 should be 0xEE) n times, for TIDR 10-4
static void tof_id_test(int n) {
    int ok = 0;
    for (int i = 0; i < n; i++) {
        uint8_t reg = 0xC0, id = 0; //register 0xC0 holds the id (5000 is the timeout)
        if (i2c_write_timeout_us(TOF_I2C_BUS, TOF_ADDRESS, &reg, 1, true, 5000) == 1 &&
            i2c_read_timeout_us(TOF_I2C_BUS, TOF_ADDRESS, &id, 1, false, 5000) == 1 &&
            id == 0xEE) { // read the 0xC0 register 100 times, it returns the ID
            ok++; // proves i2c link works
        }
        sleep_ms(2);
    }
    printf("[TOF-ID] %d/%d reads returned ID 0xEE (%d%%) -> %s (TIDR 10-4 needs >= 80%%)\n",
           ok, n, ok * 100 / n, (ok * 100 >= 80 * n) ? "PASS" : "FAIL");
}

int sensors_tof_read_mm(void) {
    if (!tof_ready) {
        return -1;
    }
    return tofReadDistance();
}

bool sensors_tof_reinit(void) { // xshut for 20ms rutns sensor off
    // reset tof with xshut, free the bus and init again
    gpio_put(TOF_XSHUT_PIN, 0);
    sleep_ms(20);
    i2c_bus_recover(TOF_I2C_BUS, TOF_SDA_PIN, TOF_SCL_PIN, 100000); //frees the bus if something was stuck holding SDA
    tof_ready = tof_init();
    printf("[TOF] re-init after XSHUT reset + bus recovery: %s\n", tof_ready ? "OK" : "FAILED");
    return tof_ready;
}

// Read all totals, timestamp reception, then calculate the selected wheel deltas.
bool sensors_update(EncoderFeedback *out) {
    int32_t counts[HIWONDER_CHANNELS];
    actual_speed = NAN;
    *out = (EncoderFeedback){
        .left = {.distance_change_m = NAN, .speed_mps = NAN},
        .right = {.distance_change_m = NAN, .speed_mps = NAN}
    };
    if (!encoder_ready || !hiwonder_read_encoder_counts(counts)) {
        encoder_feedback_reset(&encoder_state);
        return false;
    }
    bool have_delta = encoder_feedback_update(&encoder_state, wheels, counts, time_us_64(), out);
    if (have_delta) {
        actual_speed = (float)((out->left.speed_mps + out->right.speed_mps) * 0.5);
    }
    return have_delta;
}

// Read current distance in meters from ToF; returns NAN if sensor is unready, timed out, or out of range.
float sensors_get_radar_distance(void) {
    if (!tof_ready) {
        return NAN;
    }

    int distance_mm = tofReadDistance();
    // Driver returns -1 on error/timeout, or 65535 (UINT16_MAX) as out-of-range sentinel
    if (distance_mm <= 0 || distance_mm >= 8190) {
        return NAN;
    }

    return (float)distance_mm / 1000.0f;
}

// Compatibility accessor for future control; NAN propagates missing calibration.
float sensors_get_actual_speed(void) {
    return actual_speed;
}