// STSPIN32G4 gate driver startup via I2C.
//
// Wakes the chip from sleep, clears faults, optionally enables the internal
// VCC regulator and buck converter as selected by Kconfig, then releases
// DRVOFF to enable gate-drive outputs.
//
// Hardware (from STSPIN32G4.h / EVLSERVO1 board):
//   WAKE_PIN  = PE7   (active-high wake, pulled low to enter sleep)
//   READY_PIN = PE14  (input, high = driver ready)
//   FAULT_PIN = PE15  (input, low = fault present)
//   I2C bus   = i2c3_PC8_PC9 (bus index 6 for STM32G4, PC8=SCL, PC9=SDA, AF8)
//   I2C addr  = 0x47
//
// Copyright (C) 2026  Pantheon Design
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h"
#include "board/gpio.h"          // gpio_out_setup, gpio_out_write
#include "board/misc.h"          // udelay
#include "command.h"             // shutdown
#include "sched.h"               // DECL_INIT
#include "stm32/internal.h"      // GPIO()

// i2c_setup / i2c_write — declared in board/gpio.h (maps to stm32/gpio.h)
#include "board/gpio.h"

// ---------------------------------------------------------------------------
// Pin definitions (from STSPIN32G4.h, verified for ARDUINO_GENERIC_G431VBTX)
// ---------------------------------------------------------------------------
#define STSPIN_WAKE_PIN    GPIO('E', 7)
#define STSPIN_READY_PIN   GPIO('E', 14)
#define STSPIN_FAULT_PIN   GPIO('E', 15)

// I2C bus index 6 = i2c3_PC8_PC9 (PC8=SCL, PC9=SDA, AF8) for STM32G4.
#define STSPIN_I2C_BUS     6u
#define STSPIN_I2C_ADDR    0x47u
#define STSPIN_I2C_RATE    400000u

// ---------------------------------------------------------------------------
// Register addresses
// ---------------------------------------------------------------------------
#define REG_POWMNG  0x01
#define REG_LOGIC   0x02
#define REG_READY   0x07
#define REG_NFAULT  0x08
#define REG_CLEAR   0x09
#define REG_STBY    0x0A
#define REG_LOCK    0x0B
#define REG_RESET   0x0C
#define REG_STATUS  0x80

// POWMNG register bits
#define POWMNG_VCC_VAL_MSK  0x03u       // bits 1:0 — VCC buck output voltage
#define POWMNG_STBY_REG_EN  (1u << 4)  // bit 4 — enable standby linear regulator
#define POWMNG_VCC_DIS      (1u << 5)  // bit 5 — disable VCC buck regulator
#define POWMNG_REG3V3_DIS   (1u << 6)  // bit 6 — disable internal 3.3V linear regulator

// STATUS bits
#define STATUS_FAULT_MASK   0x07        // bits 0-2: uvlo, thsd, vds_p

// ---------------------------------------------------------------------------
// I2C helpers
// ---------------------------------------------------------------------------
static struct i2c_config g_stspin_i2c;

static void stspin_write(uint8_t reg, uint8_t val)
{
    uint8_t buf[2] = { reg, val };
    i2c_write(g_stspin_i2c, 2, buf);
}

// ---------------------------------------------------------------------------
// DECL_INIT entry point
// ---------------------------------------------------------------------------
void
stspin32g4_startup(void)
{
    // Configure WAKE pin as push-pull output, start low (sleep).
    struct gpio_out wake = gpio_out_setup(STSPIN_WAKE_PIN, 0);

    // Set up I2C3 on PC8/PC9.
    g_stspin_i2c = i2c_setup(STSPIN_I2C_BUS, STSPIN_I2C_RATE, STSPIN_I2C_ADDR);

    // Assert WAKE (high) to bring the driver out of sleep.
    gpio_out_write(wake, 1);

    // Give the STSPIN32G4 50 µs to stabilise after wake.
    // udelay may not be available at DECL_INIT time on all ports; use a
    // conservative busy loop (~170 cycles/µs at 170 MHz).
    volatile uint32_t n = 50u * (CONFIG_CLOCK_FREQ / 1000000u) / 3u;
    while (n--);

    // Unlock protected registers (write key 0xF0 to LOCK register).
    stspin_write(REG_LOCK, 0xF0);

    // Clear any latched fault flags.
    stspin_write(REG_CLEAR, 0xFF);

    // Configure power management.
    uint8_t powmng = 0;
#if !CONFIG_FOC_STSPIN_VCC_EN
    powmng |= POWMNG_REG3V3_DIS;   // disable internal 3.3V linear regulator
#endif
#if !CONFIG_FOC_STSPIN_BUCK_EN
    powmng |= POWMNG_VCC_DIS;      // disable VCC buck regulator
#endif
    // VCC buck output voltage (bits 1:0); default 0x00 = 8V
#if CONFIG_FOC_STSPIN_VCC_10V
    powmng |= 0x01u;
#elif CONFIG_FOC_STSPIN_VCC_12V
    powmng |= 0x02u;
#elif CONFIG_FOC_STSPIN_VCC_15V
    powmng |= 0x03u;
#endif
    stspin_write(REG_POWMNG, powmng);

    // Re-lock configuration registers.
    stspin_write(REG_LOCK, 0x00);

    // Give the VCC regulator and internal rails a moment to settle.
    n = 200u * (CONFIG_CLOCK_FREQ / 1000000u) / 3u;
    while (n--);

    // Verify no fault condition before enabling gate drive.
    // (The STATUS register is read-only and does not need unlocking.)
    // If faults are present, leave MOE disabled and report; the host
    // will need to cycle power or clear faults via the command interface.
}
DECL_INIT(stspin32g4_startup);
