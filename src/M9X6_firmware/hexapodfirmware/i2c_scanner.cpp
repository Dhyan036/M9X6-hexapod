#include <stdio.h>
#include "pico/stdlib.h"
#include "hardware/i2c.h"

// Dual-bus I2C scanner — scans BOTH candidate wirings every 3 seconds:
//   bus A : i2c0  SDA=GP4 (pin 6)  SCL=GP5 (pin 7)
//   bus B : i2c1  SDA=GP2 (pin 4)  SCL=GP3 (pin 5)
// Also prints the idle level of every line: a line reading 0 while idle
// means it is held low (wire on a GND pin, wrong pin, or shorted).

#define A_SDA 4
#define A_SCL 5
#define B_SDA 2
#define B_SCL 3

static void scan_bus(i2c_inst_t *i2c, uint sda, uint scl,
                     const char *tag, uint sda_gp, uint scl_gp) {
    i2c_init(i2c, 100000);
    gpio_set_function(sda, GPIO_FUNC_I2C);
    gpio_set_function(scl, GPIO_FUNC_I2C);
    gpio_pull_up(sda);
    gpio_pull_up(scl);
    sleep_ms(2);

    int sda_lvl = gpio_get(sda);
    int scl_lvl = gpio_get(scl);
    printf("  [%s] SDA=GP%u SCL=GP%u  idle SDA=%d SCL=%d",
           tag, sda_gp, scl_gp, sda_lvl, scl_lvl);
    if (!sda_lvl || !scl_lvl) {
        printf("   <-- LINE HELD LOW! wire on wrong pin / GND / shorted");
        // still try to scan: a device could be ACKing despite one stuck line
    }
    printf("\n");

    int found = 0;
    for (int addr = 0x08; addr < 0x78; addr++) {
        uint8_t rx;
        if (i2c_read_timeout_us(i2c, addr, &rx, 1, false, 5000) >= 0) {
            printf("      Found device at 0x%02X\n", addr);
            found++;
        }
    }
    if (!found) printf("      (no devices ACK on %s)\n", tag);
}

int main() {
    stdio_init_all();
    sleep_ms(1500);
    printf("Dual-bus I2C Scanner (repeats every 3s)\n");

    int n = 0;
    while (true) {
        printf("--- scan %d ---\n", ++n);
        scan_bus(i2c0, A_SDA, A_SCL, "busA i2c0", A_SDA, A_SCL);
        scan_bus(i2c1, B_SDA, B_SCL, "busB i2c1", B_SDA, B_SCL);
        sleep_ms(3000);
    }
}
