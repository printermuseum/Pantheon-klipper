# `[foc_stepper]` Configuration Reference

This document covers every parameter accepted by the `[foc_stepper <name>]` section in
`printer.cfg`, plus the firmware Kconfig options that must be set at compile time.
Parameters marked **required** have no default.

---

## 1. Motor identity

### `pole_pairs`
| | |
|---|---|
| Type | integer |
| Unit | — (dimensionless) |
| Default | `7` |
| Range | ≥ 1 |

Number of *electrical* pole pairs of the motor.  Equal to the number of magnet
pairs on the rotor (not the total magnet count).  Common values: 4 (small hobby
motors), 7 (many gimbal motors), 11 (larger hub motors).

**How to find it:** count rotor magnets ÷ 2.  Alternatively, drive the motor slowly
by hand and count the cogging positions per mechanical revolution; that count equals
`pole_pairs`.

---

### `vbus`
| | |
|---|---|
| Type | float |
| Unit | V |
| Default | `24.0` |
| Range | > 0 |

DC bus voltage supplied to the inverter.  Must match the actual supply voltage; the
SVPWM normalisation divides all voltage demands by this value.  An incorrect `vbus`
scales all current loop outputs proportionally.

---

### `max_current`
| | |
|---|---|
| Type | float |
| Unit | A (peak phase current) |
| Default | `5.0` |
| Range | > 0, ≤ hardware current limit |

Hard clamp on the q-axis (torque) current setpoint.  The firmware clamps
`iq_setpoint` to ±`max_current` before the current PI loop runs.

Set this to the **continuous** current rating of the motor, or lower if the thermal
or mechanical load requires it.  Do not exceed the shunt/OPAMP sensing range of the
EVLSERVO1 hardware.

---

## 2. Firmware timing (Kconfig — compile time)

### `CONFIG_FOC_PWM_FREQ`
| | |
|---|---|
| Unit | Hz |
| Default | `25000` |
| Range | 20 000 – 40 000 |

PWM carrier frequency and FOC control-loop rate.  Higher values reduce current ripple
and improve bandwidth but increase switching losses.  25 kHz is outside human hearing
and a good default for most BLDC motors.

The control loop sample period is `T = 1 / CONFIG_FOC_PWM_FREQ`.

---

## 3. Current PI loops

The d-axis (flux) and q-axis (torque) each have an independent PI controller with
Tustin (trapezoidal) integration.  The plant seen by each loop is the phase RL circuit:

```
V_dq(s) = R · I_dq(s) + L · s · I_dq(s)   →   I/V = 1 / (Ls + R)
```

where **R** is phase-to-neutral resistance (Ω) and **L** is phase inductance (H).

The PI output is a voltage demand (V) so gain units are:

| Parameter | Unit |
|---|---|
| `kp_d`, `kp_q` | Ω  (V / A) |
| `ki_d`, `ki_q` | Ω/s  (V / (A·s)) |

### Analytical starting values

Choose a desired current-loop closed-loop bandwidth **ω_c** (rad/s), then:

```
kp = L · ω_c          [Ω]
ki = R · ω_c          [Ω/s]
```

This tunes by placing the PI zero at the plant pole (ki/kp = R/L) and setting the
gain for bandwidth ω_c.

**Choosing ω_c:**

| Guideline | Formula | Example (f_PWM = 25 kHz) |
|---|---|---|
| Conservative (10 % Nyquist) | ω_c = 0.1 · π · f_PWM | 7 854 rad/s |
| Moderate (20 % Nyquist) | ω_c = 0.2 · π · f_PWM | 15 708 rad/s |
| Aggressive (max stable) | ω_c ≤ π · f_PWM / 3 | 26 180 rad/s |

A conservative ω_c of ~1 000 rad/s (160 Hz) is a safe first flash for an unknown motor.

**Ceiling:** the proportional term must not saturate the output:
```
kp ≤ vbus / max_current
```

**Example** — motor with R = 1.2 Ω, L = 1.5 mH, f_PWM = 25 kHz, ω_c = 5 000 rad/s:
```
kp_d = kp_q = 0.0015 · 5000 = 7.5 Ω
ki_d = ki_q = 1.2   · 5000 = 6000 Ω/s
```

---

### `kp_d`
| | |
|---|---|
| Type | float |
| Unit | Ω |
| Default | `0.01` |
| Range | > 0 |

Proportional gain for the d-axis (flux) current controller.

For a surface-PMSM / BLDC motor operating under id = 0 (no field weakening), this
loop only needs to reject disturbances; a conservative gain is fine.

---

### `ki_d`
| | |
|---|---|
| Type | float |
| Unit | Ω/s |
| Default | `0.1` |

Integral gain for the d-axis current controller.

---

### `kp_q`
| | |
|---|---|
| Type | float |
| Unit | Ω |
| Default | `0.01` |

Proportional gain for the q-axis (torque) current controller.

In most motors `kp_d ≈ kp_q` because Ld ≈ Lq (non-salient rotor).  Surface-mount
permanent magnet motors are typically non-salient; interior-permanent-magnet motors
may have Lq > Ld and benefit from independent tuning.

---

### `ki_q`
| | |
|---|---|
| Type | float |
| Unit | Ω/s |
| Default | `0.1` |

Integral gain for the q-axis current controller.

---

## 4. Position loop

The position loop is a pure P controller:

```
iq_setpoint = kp_pos · pos_error   [A = (A/rad) · rad]
```

`pos_error` is the mechanical angle error wrapped to **±π rad**, so the worst-case
iq demand is `kp_pos · π`.  The firmware clamps the result to ±`max_current`.

### `kp_pos`
| | |
|---|---|
| Type | float |
| Unit | A / rad |
| Default | `1.0` |
| Range | > 0 |

**Analytical starting value:**

Define `θ_limit` as the mechanical position error (rad) at which you want full
`max_current` to be applied:

```
kp_pos = max_current / θ_limit
```

| Axis character | θ_limit | kp_pos formula |
|---|---|---|
| Torque-mode soft | π rad (180°) | `max_current / π` ≈ `0.318 · max_current` |
| Moderate servo | π/4 rad (45°) | `max_current / (π/4)` ≈ `1.27 · max_current` |
| Stiff servo | 0.1 rad (5.7°) | `max_current / 0.1` = `10 · max_current` |

**Stability note:** the position loop is a pure P acting on a double-integrator
plant (velocity → position).  Higher `kp_pos` increases stiffness but also
increases overshoot and ringing.  If oscillation is observed, halve `kp_pos` or
add mechanical damping.  The current loop bandwidth must be at least 5–10× higher
than the effective position loop bandwidth for stable cascade operation.

---

## 5. Sensorless homing

These parameters are only active when `sensorless_homing: True` and
`endstop_pin: foc_stepper_<name>:virtual_endstop`.

The firmware triggers homing when `|pos_error| > sensorless_threshold` for
**3 consecutive** FOC cycles (~120 µs at 25 kHz).  During homing, `iq_setpoint`
is clamped to ±`homing_current`.

---

### `sensorless_homing`
| | |
|---|---|
| Type | bool |
| Default | `False` |

Enable position-error based virtual endstop.

---

### `sensorless_threshold`
| | |
|---|---|
| Type | float |
| Unit | Klipper planner steps (microsteps) |
| Default | `50` |
| Range | > 0 |

Position error magnitude that triggers the homing event, expressed in the same
step unit that Klipper's motion planner uses — i.e. microsteps, the finest
rotation increment the planner controls.  The firmware receives this converted
to mechanical radians:

```
threshold_rad = sensorless_threshold × 2π / (full_steps_per_rotation × microsteps)
```

**Reference values** (full_steps=200, microsteps=16 → 3200 steps/rev):

| sensorless_threshold | Mechanical angle | Approx. full steps |
|---|---|---|
| 16 | 0.020 rad  (1.1°) | 1 |
| 50 *(default)* | 0.098 rad  (5.6°) | ~3 |
| 100 | 0.196 rad (11.2°) | ~6 |

Set tighter (lower) for a stiffer homing condition; too tight may cause false
triggers from current ripple or speed-induced lag.

---

### `homing_current`
| | |
|---|---|
| Type | float |
| Unit | A |
| Default | `1.0` |
| Range | > 0 |

Peak q-axis current allowed during sensorless homing.  Lower values reduce motor
heating and mechanical stress during the stall.

**Guideline:** 20–40 % of `max_current`, enough to reliably move the axis against
the mechanical load but not damage the motor on a hard stop.

```
homing_current ≈ 0.25 · max_current   (starting point)
```

---

## 6. Standard stepper kinematics (via PrinterRail)

These parameters are identical to those of a `[stepper_*]` section.  The
`full_steps_per_rotation × microsteps` product sets the firmware's
`steps_per_rev`, which maps step counts to mechanical radians:

```
angle_per_step = 2π / (full_steps_per_rotation × microsteps)   [rad]
```

Note: the FOC motor does not physically microstep; `microsteps` here is purely a
resolution parameter for the Klipper kinematics planner.

| Parameter | Unit | Notes |
|---|---|---|
| `rotation_distance` | mm or ° | distance/angle per one motor shaft revolution |
| `full_steps_per_rotation` | — | typically 200 (1.8°) or 400 (0.9°); **required** |
| `microsteps` | — | planner resolution multiplier; default 16 |
| `gear_ratio` | — | optional; e.g. `4:1` |
| `reverse_rotation` | bool | reverses step direction |
| `endstop_pin` | pin | real pin or `foc_stepper_<name>:virtual_endstop` |
| `position_min` | mm | default 0 |
| `position_max` | mm | **required** |
| `position_endstop` | mm | **required** |
| `homing_speed` | mm/s | — |
| `homing_retract_dist` | mm | — |
| `homing_retract_speed` | mm/s | defaults to `homing_speed` |
| `second_homing_speed` | mm/s | defaults to `homing_speed / 2` |
| `homing_positive_dir` | bool | default False |

---

## 7. Kconfig options (firmware compile time)

Set these via `make menuconfig` before flashing.

### Power supply

| Option | Default | Effect |
|---|---|---|
| `FOC_STSPIN_VCC_EN` | `y` | Enable internal 3.3 V linear regulator (REG3V3). Set `n` when supplying 3.3 V externally. |
| `FOC_STSPIN_BUCK_EN` | `y` | Enable internal VCC buck regulator (VCC_DIS=0). Set `n` when supplying VCC externally. |
| `FOC_STSPIN_VCC_8V` | default | Buck output 8 V |
| `FOC_STSPIN_VCC_10V` | — | Buck output 10 V |
| `FOC_STSPIN_VCC_12V` | — | Buck output 12 V |
| `FOC_STSPIN_VCC_15V` | — | Buck output 15 V |

The buck voltage sets the gate-drive supply.  Higher values increase switching
speed and switching losses.  8 V is a safe default for most MOSFET gates.

---

### Current sensing

#### Topology

| Option | Default | Description |
|---|---|---|
| `FOC_CSENSE_EXTERNAL` | **yes** | External CSA outputs on PC1 (ADC1_IN7, phase U) and PC2 (ADC2_IN8, phase V). Used by EVLSERVO1. |
| `FOC_CSENSE_OPAMP_PGA` | — | Internal STM32G4 OPAMP1+OPAMP3 in PGA mode, internal ADC routing. Used by EVLSPIN32G4-ACT. |

#### Conversion parameters (compile time)

| Option | Applies to | Default | Description |
|---|---|---|---|
| `FOC_CSENSE_SHUNT_MOHM` | both | `10` | Phase shunt resistance in milliohms |
| `FOC_CSENSE_GAIN_X10` | external only | `200` | Amplifier gain × 10 (e.g. 200 = ×20 for INA240A1, 500 = ×50 for INA240A2) |
| `FOC_CSENSE_VREF_MV` | both | `3300` | ADC reference voltage in millivolts |

The firmware computes `I_SCALE` at compile time from these values:

```
# External CSA:
I_SCALE = (VREF_MV × 10) / (GAIN_X10 × SHUNT_MOHM × 4096)

# OPAMP PGA:
I_SCALE = VREF_MV / (PGA_GAIN × SHUNT_MOHM × 4096)
```

**Example — EVLSERVO1 defaults** (Vref=3.3 V, gain=20, shunt=10 mΩ):
```
I_SCALE = 33000 / (200 × 10 × 4096) ≈ 4.03 mA / count
```

#### Zero-current offset (runtime, automatic)

The zero-current ADC offset is measured
automatically at two points:

1. At Klipper connect time
2. Before every homing move

Total calibration time ≈ 1.3 ms at 24kHz

This works correctly for both unipolar (GND-referenced) and bipolar
(Vref/2-biased) amplifiers with no user configuration.

---

### Position sensor

| Option | Notes |
|---|---|
| `FOC_SENSOR_MT6835` | SPI magnetic encoder (default) |
| `FOC_SENSOR_ABZ` | Timer-based incremental encoder |

**MT6835 SPI pin choices** (`FOC_MT6835_SPIx_*`):

| Symbol | Peripheral | SCK | MISO | MOSI | CS |
|---|---|---|---|---|---|
| `FOC_MT6835_SPI1_PB3_PB4_PB5_PD2` *(default)* | SPI1 | PB3 | PB4 | PB5 | PD2 |
| `FOC_MT6835_SPI1_PA5_PA6_PA7_PA4` | SPI1 | PA5 | PA6 | PA7 | PA4 |
| `FOC_MT6835_SPI3_PB3_PB4_PB5_PA15` | SPI3 | PB3 | PB4 | PB5 | PA15 |

**ABZ encoder timer/pin choices** (`FOC_ABZ_TIMx_*`):

| Symbol | Timer | A pin | B pin |
|---|---|---|---|
| `FOC_ABZ_TIM3_PA6_PA7` *(default)* | TIM3 | PA6 | PA7 |
| `FOC_ABZ_TIM3_PC6_PC7` | TIM3 | PC6 | PC7 |
| `FOC_ABZ_TIM4_PB6_PB7` | TIM4 | PB6 | PB7 |
| `FOC_ABZ_TIM4_PD12_PD13` | TIM4 | PD12 | PD13 |

**ABZ Z (index) pin choices** (`FOC_ABZ_Z_*`):

| Symbol | Pin | EXTI |
|---|---|---|
| `FOC_ABZ_Z_DISABLED` *(default)* | — | — |
| `FOC_ABZ_Z_PA8` | PA8 | EXTI8 |
| `FOC_ABZ_Z_PB8` | PB8 | EXTI8 |
| `FOC_ABZ_Z_PC8` | PC8 | EXTI8 |
| `FOC_ABZ_Z_PD14` | PD14 | EXTI14 |

The Z pulse resets the counter to 0 at the encoder index position each revolution,
correcting accumulated quadrature error.  Multi-turn axis position is tracked
independently by the Klipper step accumulator and is unaffected.

---

## 8. Minimal `printer.cfg` example

```ini
[foc_stepper x]
# --- Motor identity ---
pole_pairs: 7
vbus: 24.0
max_current: 3.0

# --- Current PI (R=1.5 Ω, L=2 mH, ω_c=3000 rad/s) ---
kp_d: 6.0      # L · ω_c = 0.002 · 3000
ki_d: 4500.0   # R · ω_c = 1.5   · 3000
kp_q: 6.0
ki_q: 4500.0

# --- Position loop (max current at ~35° error) ---
kp_pos: 5.0    # max_current / (π/5) ≈ 3.0 / 0.628

# --- Axis kinematics ---
rotation_distance: 40
full_steps_per_rotation: 200
microsteps: 16
endstop_pin: PA0
position_min: 0
position_endstop: 0
position_max: 200
homing_speed: 25
homing_retract_dist: 5
```
