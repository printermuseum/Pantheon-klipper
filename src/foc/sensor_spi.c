// MT6835 SPI magnetic encoder — direct SPI register access for deterministic
// ISR latency.  Called from foc_control_step() via foc_sensor_read_angle().
//
// MT6835 protocol (SPI mode 3, MSB-first, ~2 MHz):
//   Frame: 6 bytes — 0xA003 command then 4 angle data bytes.
//   Byte layout (RM of MT6835): rx[2..4] hold angle[20:0] as:
//     angle[20:13] = rx[2]
//     angle[12:5]  = rx[3]
//     angle[4:0]   = rx[4][7:3]
//
// SPI bus and pins selected via Kconfig (FOC_MT6835_SPIx_* choice).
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

// Pin and peripheral selection from Kconfig.
#if CONFIG_FOC_MT6835_SPI1_PB3_PB4_PB5_PD2
#  define MT6835_SPI    SPI1
#  define MT6835_AF     5
#  define MT6835_SCK    GPIO('B', 3)
#  define MT6835_MISO   GPIO('B', 4)
#  define MT6835_MOSI   GPIO('B', 5)
#  define MT6835_CS     GPIO('D', 2)
#elif CONFIG_FOC_MT6835_SPI1_PA5_PA6_PA7_PA4
#  define MT6835_SPI    SPI1
#  define MT6835_AF     5
#  define MT6835_SCK    GPIO('A', 5)
#  define MT6835_MISO   GPIO('A', 6)
#  define MT6835_MOSI   GPIO('A', 7)
#  define MT6835_CS     GPIO('A', 4)
#elif CONFIG_FOC_MT6835_SPI3_PB3_PB4_PB5_PA15
#  define MT6835_SPI    SPI3
#  define MT6835_AF     6
#  define MT6835_SCK    GPIO('B', 3)
#  define MT6835_MISO   GPIO('B', 4)
#  define MT6835_MOSI   GPIO('B', 5)
#  define MT6835_CS     GPIO('A', 15)
#endif

// CS pin — software chip-select, active low.
static struct gpio_out mt6835_cs;

static void mt6835_spi_init(void)
{
    enable_pclock((uint32_t)MT6835_SPI);

    gpio_peripheral(MT6835_SCK,  GPIO_FUNCTION(MT6835_AF), 0);
    gpio_peripheral(MT6835_MISO, GPIO_FUNCTION(MT6835_AF), 0);
    gpio_peripheral(MT6835_MOSI, GPIO_FUNCTION(MT6835_AF), 0);

    mt6835_cs = gpio_out_setup(MT6835_CS, 1);

    // SPI1 configuration:
    //   BR[2:0]: baud rate prescaler.  SPI1 clock = PCLK2/2 = 85 MHz at 170 MHz
    //   system.  For 2 MHz: 85/64 ≈ 1.3 MHz (BR=5 → /64) or 85/32 ≈ 2.6 MHz (BR=4).
    //   Use BR=4 (/32 → 2.66 MHz, within MT6835 max 10 MHz).
    //   CPOL=1, CPHA=1 (mode 3), DFF=0 (8-bit), SSM=1 (software NSS), SSI=1,
    //   MSTR=1, SPE=1.
    MT6835_SPI->CR1 = SPI_CR1_MSTR          // master mode
                    | SPI_CR1_CPOL          // CPOL=1
                    | SPI_CR1_CPHA          // CPHA=1 (mode 3)
                    | (4u << SPI_CR1_BR_Pos) // BR=4 → /32
                    | SPI_CR1_SSM           // software slave management
                    | SPI_CR1_SSI           // NSS high (we manage CS ourselves)
                    | SPI_CR1_SPE;          // enable SPI
}

// Transfer one byte over the selected SPI peripheral (blocking, poll RXNE).
static inline uint8_t mt6835_xfer(uint8_t tx)
{
    while (!(MT6835_SPI->SR & SPI_SR_TXE))
        ;
    *(__IO uint8_t *)&MT6835_SPI->DR = tx;
    while (!(MT6835_SPI->SR & SPI_SR_RXNE))
        ;
    return (uint8_t)MT6835_SPI->DR;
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
    rx[0] = mt6835_xfer(0xA0);   // command high byte
    rx[1] = mt6835_xfer(0x03);   // command low byte (register 0x003)
    rx[2] = mt6835_xfer(0x00);
    rx[3] = mt6835_xfer(0x00);
    rx[4] = mt6835_xfer(0x00);
    rx[5] = mt6835_xfer(0x00);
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
