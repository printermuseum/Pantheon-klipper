// MT6835 SPI magnetic encoder — direct SPI1 register access for deterministic
// ISR latency.  Called from foc_control_step() via foc_sensor_read_angle().
//
// MT6835 protocol (SPI mode 3, MSB-first, 16-bit frames, ~2 MHz):
//   Frame 1: 0xA003 (read register 0x003 = angle MSB)
//   Then 4 more bytes clocked: total 6 bytes to capture 21-bit angle.
//   Byte layout (RM of MT6835): rx[2..4] hold angle[20:0] as:
//     angle[20:13] = rx[2]
//     angle[12:5]  = rx[3]
//     angle[4:0]   = rx[4][7:3]
//
// SPI1 on STM32G4 at PB4(MISO)/PB5(MOSI)/PB3(SCK), CS on PD2 (software).
// These pins are free on the STSPIN32G4 board (PE8-PE13 are used for TIM1
// PWM, and PA6/PA7 would conflict with TIM1_CH1N on some alt-func maps).
//
// Copyright (C) 2026  Pantheon Design
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h"
#include "board/gpio.h"         // gpio_out_setup, gpio_out_write
#include "sched.h"              // DECL_COMMAND, DECL_INIT
#include "command.h"
#include "stm32/internal.h"     // gpio_peripheral, GPIO, GPIO_FUNCTION, enable_pclock
#include "foc.h"                // foc_sensor_read_angle prototype

#define MT6835_SCK_MHZ  2       // 2 MHz SPI clock
#define MT6835_ANGLE_BITS  21
#define MT6835_FULL_SCALE  (1u << MT6835_ANGLE_BITS)
#define FOC_2PI  6.28318530717959f

// CS pin (PD2) — software chip-select, active low.
static struct gpio_out mt6835_cs;

// SPI1 init for MT6835: SPI mode 3 (CPOL=1, CPHA=1), 8-bit, software NSS.
// Uses SPI1 on PB3(SCK)/PB4(MISO)/PB5(MOSI) [Klipper bus "spi1_PB4_PB5_PB3"].
static void mt6835_spi_init(void)
{
    // Enable SPI1 APB2 clock.
    enable_pclock((uint32_t)SPI1);

    // Configure GPIO: SCK, MISO, MOSI as AF5 on PB3/PB4/PB5.
    gpio_peripheral(GPIO('B', 3), GPIO_FUNCTION(5), 0); // SCK
    gpio_peripheral(GPIO('B', 4), GPIO_FUNCTION(5), 0); // MISO
    gpio_peripheral(GPIO('B', 5), GPIO_FUNCTION(5), 0); // MOSI

    // CS on PD2: output, start high (deselected).
    mt6835_cs = gpio_out_setup(GPIO('D', 2), 1);

    // SPI1 configuration:
    //   BR[2:0]: baud rate prescaler.  SPI1 clock = PCLK2/2 = 85 MHz at 170 MHz
    //   system.  For 2 MHz: 85/64 ≈ 1.3 MHz (BR=5 → /64) or 85/32 ≈ 2.6 MHz (BR=4).
    //   Use BR=4 (/32 → 2.66 MHz, within MT6835 max 10 MHz).
    //   CPOL=1, CPHA=1 (mode 3), DFF=0 (8-bit), SSM=1 (software NSS), SSI=1,
    //   MSTR=1, SPE=1.
    SPI1->CR1 = SPI_CR1_MSTR          // master mode
              | SPI_CR1_CPOL          // CPOL=1
              | SPI_CR1_CPHA          // CPHA=1 (mode 3)
              | (4u << SPI_CR1_BR_Pos) // BR=4 → /32
              | SPI_CR1_SSM           // software slave management
              | SPI_CR1_SSI           // NSS high (we manage CS ourselves)
              | SPI_CR1_SPE;          // enable SPI
}

// Transfer one byte over SPI1 (blocking, poll RXNE).
static inline uint8_t spi1_xfer(uint8_t tx)
{
    while (!(SPI1->SR & SPI_SR_TXE))
        ;
    *(__IO uint8_t *)&SPI1->DR = tx;
    while (!(SPI1->SR & SPI_SR_RXNE))
        ;
    return (uint8_t)SPI1->DR;
}

// Read the MT6835 21-bit angle and return it as radians [0, 2π).
// Called from foc_control_step() inside the TIM1 ISR.
float
foc_sensor_read_angle(void)
{
    // 6-byte SPI transaction:
    //   Byte 0-1: command word 0xA003 (read, address 0x003)
    //   Byte 2-5: angle data clocked out while padding bytes (0x00) sent
    uint8_t rx[6];
    gpio_out_write(mt6835_cs, 0);
    rx[0] = spi1_xfer(0xA0);   // command high byte
    rx[1] = spi1_xfer(0x03);   // command low byte (register 0x003)
    rx[2] = spi1_xfer(0x00);
    rx[3] = spi1_xfer(0x00);
    rx[4] = spi1_xfer(0x00);
    rx[5] = spi1_xfer(0x00);
    gpio_out_write(mt6835_cs, 1);

    // Reconstruct 21-bit angle from bytes 2-4.
    uint32_t raw = ((uint32_t)rx[2] << 13)
                 | ((uint32_t)rx[3] << 5)
                 | ((uint32_t)rx[4] >> 3);

    return (float)(raw & (MT6835_FULL_SCALE - 1u))
           * (FOC_2PI / (float)MT6835_FULL_SCALE);
}

void sensor_spi_init(void)
{
    mt6835_spi_init();
}
DECL_INIT(sensor_spi_init);
