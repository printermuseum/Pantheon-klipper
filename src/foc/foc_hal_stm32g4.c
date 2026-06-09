// FOC hardware abstraction layer for STM32G4 / STSPIN32G4
//
// Handles: CORDIC init, TIM1 center-aligned 3-phase complementary PWM,
// OPAMP1+OPAMP3 PGA gain-16 current sense, ADC1+ADC2 dual injected simultaneous
// (triggered by TIM1 Update TRGO at valley/peak), TIM1 Update ISR.
//
// Pin assignments for ARDUINO_GENERIC_G431VBTX (STSPIN32G4 SiP):
//   PE9  = TIM1_CH1  (U high-side, AF2)  PE8  = TIM1_CH1N (U low-side, AF2)
//   PE11 = TIM1_CH2  (V high-side, AF2)  PE10 = TIM1_CH2N (V low-side, AF2)
//   PE13 = TIM1_CH3  (W high-side, AF2)  PE12 = TIM1_CH3N (W low-side, AF2)
//
// Current sense topology is selected by Kconfig (FOC_CSENSE_*):
//   FOC_CSENSE_EXTERNAL (default, EVLSERVO1):
//     External CSA outputs → ADC1_IN7 (PC1, phase U), ADC2_IN8 (PC2, phase V)
//   FOC_CSENSE_OPAMP_PGA (EVLSPIN32G4-ACT and similar):
//     OPAMP1 VP=PA1 → ADC1_IN13 (internal), OPAMP3 VP=PB0 → ADC2_IN18 (internal)
//
// Scale constants derived from Kconfig FOC_CSENSE_* values at compile time.
//
// Copyright (C) 2026  Pantheon Design
// This file may be distributed under the terms of the GNU GPLv3 license.

#include "autoconf.h"           // CONFIG_CLOCK_FREQ, CONFIG_FOC_PWM_FREQ
#include "board/armcm_boot.h"   // armcm_enable_irq
#include "board/irq.h"          // irq_disable / irq_enable
#include "board/misc.h"         // timer_read_time (not used in ISR, only for startup)
#include "sched.h"              // DECL_INIT
#include "stm32/internal.h"     // gpio_peripheral, enable_pclock, GPIO(), GPIO_FUNCTION()
#include "foc.h"                // foc_control_step, CORDIC CSR already configured in foc_hal_init

// ---------------------------------------------------------------------------
// Constants
// ---------------------------------------------------------------------------

// TIM1 auto-reload: center-aligned → half period counts up then down.
// PWM period = 2 × ARR / f_TIM.  Solve: ARR = f_TIM / (2 × f_PWM) - 1.
#define TIM1_ARR   (CONFIG_CLOCK_FREQ / (2 * CONFIG_FOC_PWM_FREQ) - 1)

// Dead-time: DTG[7:0] ticks of TIM1 clock (170 MHz → 5.88 ns/tick).
// 17 ticks ≈ 100 ns.
#define TIM1_DTG   17u

// Current sense scale: I [A] = (count - offset) * I_SCALE
// I_SCALE = Vref_V / (gain * Rshunt_Ohm * 4096)
//
// Kconfig integers use millivolts and milliohms to avoid floats; the formula
// normalises them:
//   FOC_CSENSE_EXTERNAL:  I_SCALE = (VREF_MV * 10) / (GAIN_X10 * SHUNT_MOHM * 4096)
//   FOC_CSENSE_OPAMP_PGA: I_SCALE = VREF_MV / (PGGAIN_FLOAT * SHUNT_MOHM * 4096)
// Both reduce to I_SCALE = Vref/(gain*Rshunt*4096) with appropriate unit cancellation.

#if CONFIG_FOC_CSENSE_OPAMP_PGA
#  if   CONFIG_FOC_OPAMP_GAIN_2
#    define CSENSE_GAIN_FLOAT  2.0f
#    define CSENSE_PGGAIN      0u
#  elif CONFIG_FOC_OPAMP_GAIN_4
#    define CSENSE_GAIN_FLOAT  4.0f
#    define CSENSE_PGGAIN      1u
#  elif CONFIG_FOC_OPAMP_GAIN_8
#    define CSENSE_GAIN_FLOAT  8.0f
#    define CSENSE_PGGAIN      2u
#  elif CONFIG_FOC_OPAMP_GAIN_16
#    define CSENSE_GAIN_FLOAT  16.0f
#    define CSENSE_PGGAIN      3u
#  elif CONFIG_FOC_OPAMP_GAIN_32
#    define CSENSE_GAIN_FLOAT  32.0f
#    define CSENSE_PGGAIN      4u
#  else  /* FOC_OPAMP_GAIN_64 */
#    define CSENSE_GAIN_FLOAT  64.0f
#    define CSENSE_PGGAIN      5u
#  endif
#  define I_SCALE  ((float)(CONFIG_FOC_CSENSE_VREF_MV) \
                    / (CSENSE_GAIN_FLOAT \
                       * (float)(CONFIG_FOC_CSENSE_SHUNT_MOHM) \
                       * 4096.0f))
#else  /* FOC_CSENSE_EXTERNAL */
#  define I_SCALE  (((float)(CONFIG_FOC_CSENSE_VREF_MV) * 10.0f) \
                    / ((float)(CONFIG_FOC_CSENSE_GAIN_X10) \
                       * (float)(CONFIG_FOC_CSENSE_SHUNT_MOHM) \
                       * 4096.0f))
#endif

// JEXTSEL value for TIM1_TRGO on ADC1 injected group (RM0440 Table 165):
// binary 01011 = decimal 11
#define ADC_JEXTSEL_TIM1_TRGO  11u

// ---------------------------------------------------------------------------
// Runtime zero-current offset calibration
//
// Before any duty cycles are applied (phases unenergized), the host sends
// foc_calibrate_current_sense.  The command handler arms the accumulator;
// the ISR collects CSENSE_CAL_SAMPLES readings and stores the per-channel
// average as the offset.  foc_read_currents() subtracts it before scaling.
//
// cal_remaining is volatile because it is written by the command handler
// (main-loop context) and polled/decremented by the ISR; the compiler must
// not cache it.  cal_sum_* are volatile for the same cross-context reason.
// ---------------------------------------------------------------------------
#define CSENSE_CAL_SAMPLES  64u

static volatile uint32_t cal_remaining = 0;
static volatile int32_t  cal_sum_a     = 0;
static volatile int32_t  cal_sum_b     = 0;

// Offsets are written by the ISR (after calibration) and read by the ISR
// (via foc_read_currents).  Both accesses are interrupt context so no
// volatile is required; initialise to 0 (no bias assumed before first cal).
static int32_t csense_offset_a = 0;
static int32_t csense_offset_b = 0;

// ---------------------------------------------------------------------------
// Short delay (~20 µs) used in ADC startup — no scheduler, so use CPU cycles.
// ---------------------------------------------------------------------------
static void delay_us(uint32_t us)
{
    // At 170 MHz, 1 µs ≈ 170 cycles.  Each loop iteration is ~3 cycles.
    volatile uint32_t n = us * (CONFIG_CLOCK_FREQ / 3000000u);
    while (n--)
        ;
}

// ---------------------------------------------------------------------------
// CORDIC init
// ---------------------------------------------------------------------------
static void cordic_init(void)
{
    // Enable CORDIC AHB1 clock (bit 3 of AHB1ENR).
    enable_pclock((uint32_t)CORDIC);

    // Configure for COSINE function (FUNC=0), 6-iteration precision (Q1.31
    // result accurate to ~20 bits), 2 results (cos then sin from one write),
    // 1 argument, 32-bit I/O, scale=0.
    CORDIC->CSR = (0u  << CORDIC_CSR_FUNC_Pos)      // COSINE
                | (6u  << CORDIC_CSR_PRECISION_Pos)  // 6 iterations
                | CORDIC_CSR_NRES                    // 2 results per computation
                | 0u;                                // NARGS=0 (1 arg), 32-bit, scale=0
}

// ---------------------------------------------------------------------------
// TIM1 6-channel center-aligned complementary PWM
// ---------------------------------------------------------------------------
static void tim1_pwm_init(void)
{
    // Enable TIM1 APB2 clock and reset peripheral.
    enable_pclock((uint32_t)TIM1);

    // Configure GPIO pins as TIM1 alternate function (AF2 on Port E for G431).
    // High-side outputs:
    gpio_peripheral(GPIO('E', 9),  GPIO_FUNCTION(2), 0);  // CH1  (U-high)
    gpio_peripheral(GPIO('E', 11), GPIO_FUNCTION(2), 0);  // CH2  (V-high)
    gpio_peripheral(GPIO('E', 13), GPIO_FUNCTION(2), 0);  // CH3  (W-high)
    // Low-side complementary outputs:
    gpio_peripheral(GPIO('E', 8),  GPIO_FUNCTION(2), 0);  // CH1N (U-low)
    gpio_peripheral(GPIO('E', 10), GPIO_FUNCTION(2), 0);  // CH2N (V-low)
    gpio_peripheral(GPIO('E', 12), GPIO_FUNCTION(2), 0);  // CH3N (W-low)

    // CR1: center-aligned mode 3 (updates at both valley and peak), auto-reload
    // preload.  URS=1 so only counter overflow/underflow generates UIF (not
    // slave or software).
    TIM1->CR1 = TIM_CR1_CMS_0 | TIM_CR1_CMS_1   // center-aligned mode 3
              | TIM_CR1_ARPE                       // ARR preload
              | TIM_CR1_URS;                       // update request source: OVF/UDF only

    // CR2: TRGO = Update event (fires at every Update, i.e. at counter 0 and ARR).
    TIM1->CR2 = TIM_CR2_MMS_1;  // MMS = 010 = Update event

    // CCMR1: CH1 and CH2 → PWM mode 1, preload enabled.
    TIM1->CCMR1 = (TIM_CCMR1_OC1M_2 | TIM_CCMR1_OC1M_1 | TIM_CCMR1_OC1PE)
                | (TIM_CCMR1_OC2M_2 | TIM_CCMR1_OC2M_1 | TIM_CCMR1_OC2PE);
    // CCMR2: CH3 → PWM mode 1, preload enabled.
    TIM1->CCMR2 = (TIM_CCMR2_OC3M_2 | TIM_CCMR2_OC3M_1 | TIM_CCMR2_OC3PE);

    // CCER: enable all three high-side and three complementary low-side channels,
    // non-inverted polarity (CC1P=0, CC1NP=0, etc.).
    TIM1->CCER = TIM_CCER_CC1E  | TIM_CCER_CC1NE
               | TIM_CCER_CC2E  | TIM_CCER_CC2NE
               | TIM_CCER_CC3E  | TIM_CCER_CC3NE;

    // ARR: sets the PWM period (updated at next update event via preload).
    TIM1->ARR  = TIM1_ARR;

    // CCRx: start at zero (high-side off, low-side on = zero voltage output).
    TIM1->CCR1 = 0;
    TIM1->CCR2 = 0;
    TIM1->CCR3 = 0;

    // BDTR: dead-time insertion, off-state control, Main Output Enable.
    // MOE=1 enables PWM outputs.  OSSR/OSSI ensure low-side clamps to safe
    // state when MOE is not set.
    TIM1->BDTR = TIM_BDTR_MOE | TIM_BDTR_OSSR | TIM_BDTR_OSSI
               | (TIM1_DTG & 0xFFu);  // DTG[7:0]

    // Update event to latch preloaded ARR/CCRx values and reset counter.
    TIM1->EGR = TIM_EGR_UG;
    TIM1->SR  = 0;  // Clear UIF generated by the software update above.

    // Register TIM1 Update IRQ at priority 1 (higher than Klipper scheduler
    // which runs at priority 2 on TIM2).
    armcm_enable_irq(TIM1_UP_TIM16_IRQHandler, TIM1_UP_TIM16_IRQn, 1);

    // Start the timer — PWM outputs are now active.
    TIM1->CR1 |= TIM_CR1_CEN;
}

// ---------------------------------------------------------------------------
// OPAMP1 + OPAMP3 — PGA mode, internal output to ADC
// Only compiled when CONFIG_FOC_CSENSE_OPAMP_PGA is selected.
//
// OPAMP1: VP = PA1 (VINP0), VM = internal PGA ladder (VMSEL=10).
//         Internal output routed to ADC1 channel 13.
// OPAMP3: VP = PB0 (VINP0), same setup.
//         Internal output routed to ADC2 channel 18.
//
// Gain is set by CSENSE_PGGAIN, derived from the FOC_OPAMP_GAIN_* Kconfig choice.
// External resistors may bias the inverting input at Vref/2 for bidirectional
// sensing; set FOC_CSENSE_OFFSET_COUNTS=2048 accordingly.
// ---------------------------------------------------------------------------
#if CONFIG_FOC_CSENSE_OPAMP_PGA
static void opamp_init(void)
{
    enable_pclock((uint32_t)SYSCFG);

    OPAMP1->CSR = OPAMP_CSR_OPAMPxEN
                | (0u << OPAMP_CSR_VPSEL_Pos)
                | OPAMP_CSR_VMSEL_1                          // PGA mode
                | (CSENSE_PGGAIN << OPAMP_CSR_PGGAIN_Pos)   // gain from Kconfig
                | OPAMP_CSR_OPAMPINTEN;                      // internal output to ADC

    OPAMP3->CSR = OPAMP_CSR_OPAMPxEN
                | (0u << OPAMP_CSR_VPSEL_Pos)
                | OPAMP_CSR_VMSEL_1
                | (CSENSE_PGGAIN << OPAMP_CSR_PGGAIN_Pos)
                | OPAMP_CSR_OPAMPINTEN;
}
#endif /* CONFIG_FOC_CSENSE_OPAMP_PGA */

// ---------------------------------------------------------------------------
// ADC1 + ADC2 — dual injected simultaneous, triggered by TIM1 TRGO
// ---------------------------------------------------------------------------

// Common ADC calibration + enable sequence.
static void adc_enable_one(ADC_TypeDef *adc)
{
    // Exit deep power-down mode, enable internal voltage regulator.
    adc->CR &= ~ADC_CR_DEEPPWD;
    adc->CR |= ADC_CR_ADVREGEN;
    delay_us(20);  // tADCVREG_STUP ≥ 20 µs

    // Start single-ended calibration.
    adc->CR |= ADC_CR_ADCAL;
    while (adc->CR & ADC_CR_ADCAL)
        ;

    // Enable ADC and wait for it to become ready.
    adc->ISR = ADC_ISR_ADRDY;
    adc->CR |= ADC_CR_ADEN;
    while (!(adc->ISR & ADC_ISR_ADRDY))
        ;
}

static void adc_init(void)
{
    // Enable shared AHB2 ADC12 clock and reset both ADCs.
    enable_pclock((uint32_t)ADC12_COMMON);

    // ADC common config: injected simultaneous mode (DUAL=5=0b00101),
    // synchronous clock mode / 4 (CKMODE=11 → ADC clock = 170 MHz / 4 ≈ 42.5 MHz).
    ADC12_COMMON->CCR = (ADC_CCR_DUAL_2 | ADC_CCR_DUAL_0)  // DUAL=5: inj. simultaneous
                      | (3u << ADC_CCR_CKMODE_Pos);         // CKMODE=11: AHBclk/4

    // Calibrate and enable each ADC.
    adc_enable_one(ADC1);
    adc_enable_one(ADC2);

    // Configure sampling time and injected channel assignments.
    // 47.5-cycle sampling time (SMP code = 4) used in all cases.
#if CONFIG_FOC_CSENSE_EXTERNAL
    // External CSA outputs on PC1 (ADC1_IN7) and PC2 (ADC2_IN8).
    // Configure those GPIO pins as analog inputs (no AF, no pull).
    enable_pclock((uint32_t)GPIOC);
    GPIOC->MODER  |=  (3u << (1 * 2)) | (3u << (2 * 2));   // PC1, PC2 = analog
    GPIOC->PUPDR  &= ~((3u << (1 * 2)) | (3u << (2 * 2))); // no pull
    // IN7 (PC1) is in SMPR1 [channels 0-9]; SMP7 at bits [23:21].
    // IN8 (PC2) is in SMPR1; SMP8 at bits [26:24].
    ADC1->SMPR1 |= (4u << ADC_SMPR1_SMP7_Pos);
    ADC2->SMPR1 |= (4u << ADC_SMPR1_SMP8_Pos);
    ADC1->JSQR = (0u << ADC_JSQR_JL_Pos)
               | (ADC_JEXTSEL_TIM1_TRGO << ADC_JSQR_JEXTSEL_Pos)
               | ADC_JSQR_JEXTEN_0          // rising edge trigger
               | (7u << ADC_JSQR_JSQ1_Pos); // IN7 = PC1 = phase U
    ADC2->JSQR = (0u << ADC_JSQR_JL_Pos)
               | (8u << ADC_JSQR_JSQ1_Pos); // IN8 = PC2 = phase V
#else /* CONFIG_FOC_CSENSE_OPAMP_PGA */
    // OPAMP internal outputs: OPAMP1 → ADC1_IN13, OPAMP3 → ADC2_IN18.
    // Both channels are in SMPR2 [channels 10-18].
    ADC1->SMPR2 |= (4u << ADC_SMPR2_SMP13_Pos);
    ADC2->SMPR2 |= (4u << ADC_SMPR2_SMP18_Pos);
    ADC1->JSQR = (0u << ADC_JSQR_JL_Pos)
               | (ADC_JEXTSEL_TIM1_TRGO << ADC_JSQR_JEXTSEL_Pos)
               | ADC_JSQR_JEXTEN_0
               | (13u << ADC_JSQR_JSQ1_Pos);
    ADC2->JSQR = (0u << ADC_JSQR_JL_Pos)
               | (18u << ADC_JSQR_JSQ1_Pos);
#endif
}

// ---------------------------------------------------------------------------
// Public HAL interface
// ---------------------------------------------------------------------------

// Set three-phase normalized duty cycles [0, 1].
// CCRx = duty × ARR, clamped to [0, ARR].
void
foc_set_duty(float ua, float ub, float uc)
{
    uint32_t a = (uint32_t)(ua * (float)TIM1_ARR);
    uint32_t b = (uint32_t)(ub * (float)TIM1_ARR);
    uint32_t c = (uint32_t)(uc * (float)TIM1_ARR);
    if (a > TIM1_ARR) a = TIM1_ARR;
    if (b > TIM1_ARR) b = TIM1_ARR;
    if (c > TIM1_ARR) c = TIM1_ARR;
    // Write to shadow registers; values load at next update event.
    TIM1->CCR1 = a;
    TIM1->CCR2 = b;
    TIM1->CCR3 = c;
}

// Read phase currents in amperes from the last injected conversion.
// Subtracts the runtime-calibrated zero-current offset before scaling.
// Phase W is reconstructed by KCL: iw = -(ia + ib).
void
foc_read_currents(float *ia, float *ib)
{
    int32_t raw_a = (int32_t)(ADC1->JDR1 & 0xFFFu);
    int32_t raw_b = (int32_t)(ADC2->JDR1 & 0xFFFu);
    *ia = (float)(raw_a - csense_offset_a) * I_SCALE;
    *ib = (float)(raw_b - csense_offset_b) * I_SCALE;
}

// ---------------------------------------------------------------------------
// MCU command: foc_calibrate_current_sense oid=%c
//
// Arms the ISR accumulator (CSENSE_CAL_SAMPLES readings), then spin-waits
// for it to finish (~1.3 ms at 50 kHz ISR rate).  Must be called with phases
// unenergized (before any homing move or duty-cycle command).
//
// The oid argument is required for Klipper protocol consistency but is not
// used — calibration applies to the single ADC/phase-current chain on this MCU.
// ---------------------------------------------------------------------------
void
command_foc_calibrate_current_sense(uint32_t *args)
{
    (void)args[0];   // oid unused
    cal_sum_a    = 0;
    cal_sum_b    = 0;
    cal_remaining = CSENSE_CAL_SAMPLES;   // ISR starts accumulating
    while (cal_remaining > 0)             // spin until ISR completes
        ;
}
DECL_COMMAND(command_foc_calibrate_current_sense,
             "foc_calibrate_current_sense oid=%c");

// ---------------------------------------------------------------------------
// TIM1 Update ISR — clears UIF, services calibration accumulator, then runs
// the FOC control step.  Runs at priority 1, twice per PWM period.
// ---------------------------------------------------------------------------
void __attribute__((interrupt))
TIM1_UP_TIM16_IRQHandler(void)
{
    TIM1->SR = ~TIM_SR_UIF;

    // If a calibration pass is in progress, accumulate ADC readings and skip
    // the control loop (phases remain unenergized at CCR=0 during cal).
    if (cal_remaining > 0) {
        cal_sum_a += (int32_t)(ADC1->JDR1 & 0xFFFu);
        cal_sum_b += (int32_t)(ADC2->JDR1 & 0xFFFu);
        if (--cal_remaining == 0) {
            // Divide by CSENSE_CAL_SAMPLES (power of two → arithmetic shift).
            csense_offset_a = cal_sum_a >> 6;
            csense_offset_b = cal_sum_b >> 6;
        }
        return;
    }

    foc_control_step();
}

// ---------------------------------------------------------------------------
// DECL_INIT — called once at firmware startup before the scheduler runs.
// ---------------------------------------------------------------------------
void
foc_hal_init(void)
{
    cordic_init();
    tim1_pwm_init();
#if CONFIG_FOC_CSENSE_OPAMP_PGA
    opamp_init();
#endif
    adc_init();
}
DECL_INIT(foc_hal_init);
