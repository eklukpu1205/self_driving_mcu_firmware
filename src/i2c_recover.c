#include "i2c_recover.h"
#include "hardware/gpio.h"
#include "pico/stdlib.h"

void i2c_bus_recover(i2c_inst_t *i2c, uint sda, uint scl, uint baud) {
    i2c_deinit(i2c);

    // use pins as open drain gpio
    gpio_init(sda);
    gpio_init(scl);
    gpio_pull_up(sda);
    gpio_pull_up(scl);
    gpio_put(sda, 0);
    gpio_put(scl, 0);
    gpio_set_dir(sda, GPIO_IN);
    gpio_set_dir(scl, GPIO_IN);
    sleep_us(10);

    // 9 clocks so the slave lets go of sda
    for (int i = 0; i < 9; i++) {
        gpio_set_dir(scl, GPIO_OUT);
        sleep_us(10);
        gpio_set_dir(scl, GPIO_IN);
        sleep_us(10);
    }

    // stop condition
    gpio_set_dir(scl, GPIO_OUT);
    sleep_us(10);
    gpio_set_dir(sda, GPIO_OUT);
    sleep_us(10);
    gpio_set_dir(scl, GPIO_IN);
    sleep_us(10);
    gpio_set_dir(sda, GPIO_IN);
    sleep_us(10);

    // back to i2c
    i2c_init(i2c, baud);
    gpio_set_function(sda, GPIO_FUNC_I2C);
    gpio_set_function(scl, GPIO_FUNC_I2C);
    gpio_pull_up(sda);
    gpio_pull_up(scl);
}
