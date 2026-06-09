# Klipper host module for FOC servo stepper on STSPIN32G4.
#
# Exposes a [foc_stepper <name>] config section.  The stepper axis is
# represented to the kinematics layer via a PrinterRail so all standard stepper
# params (rotation_distance, gear_ratio, reverse_rotation, endstop_pin,
# position_min/max/endstop, homing_speed, homing_retract_dist, etc.) work
# exactly as on a conventional stepper.
#
# FOC-specific params:
#   pole_pairs, vbus, max_current, kp_d, ki_d, kp_q, ki_q, kp_pos
#   sensorless_homing, sensorless_threshold, homing_current
#
# Float values are transmitted to the MCU as IEEE-754 uint32_t (the Klipper
# protocol has no native float type).
#
# For sensorless homing: set endstop_pin to
#   foc_stepper_<name>:virtual_endstop
# and enable sensorless_homing in the [foc_stepper] section.
#
# Copyright (C) 2024  Pantheon Design
# This file may be distributed under the terms of the GNU GPLv3 license.

import math
import math
import struct
import mcu as mcu_mod
import stepper


def _f2u(f):
    """Encode a Python float as the uint32 of its IEEE-754 bit pattern."""
    return struct.unpack('<I', struct.pack('<f', float(f)))[0]


REASON_ENDSTOP_HIT = mcu_mod.MCU_trsync.REASON_ENDSTOP_HIT


class FocSensorlessEndstop:
    """
    Virtual endstop for sensorless homing.  Implements the standard Klipper
    endstop interface (home_start / home_wait / query_endstop / get_steppers
    / add_stepper) by using a TriggerDispatch backed by the FOC firmware's
    position-error trigger (config_foc_sensorless_home MCU command).

    Register this object with ppins.register_chip() so the user can write
    endstop_pin: foc_stepper_<name>:virtual_endstop in printer.cfg.
    """

    def __init__(self, foc_obj, mcu):
        self._foc = foc_obj
        self._mcu = mcu
        self._dispatch = mcu_mod.TriggerDispatch(mcu)
        self._arm_cmd = None
        self._stop_on_trigger_cmd = None
        mcu.register_config_callback(self._build_config)

    def _build_config(self):
        cq = self._dispatch.get_command_queue()
        self._arm_cmd = self._mcu.lookup_command(
            'config_foc_sensorless_home oid=%c trsync_oid=%c'
            ' trigger_reason=%c error_threshold=%u homing_current=%u',
            cq=cq)
        self._stop_on_trigger_cmd = self._mcu.lookup_command(
            'foc_stepper_stop_on_trigger oid=%c trsync_oid=%c', cq=cq)

    # ---- ppins chip interface -----------------------------------------------
    def setup_pin(self, pin_type, pin_params):
        if pin_type != 'endstop' or pin_params['pin'] != 'virtual_endstop':
            raise self._foc.printer.config_error(
                "foc_stepper virtual endstop only supports pin name"
                " 'virtual_endstop'")
        return self

    # ---- endstop interface --------------------------------------------------
    def add_stepper(self, stepper_obj):
        self._dispatch.add_stepper(stepper_obj)

    def get_steppers(self):
        return self._dispatch.get_steppers()

    def home_start(self, print_time, sample_time, sample_count,
                   rest_time, triggered=True):
        clock = self._mcu.print_time_to_clock(print_time)
        trsync_oid = self._dispatch.get_oid()
        # Register the FOC stepper's step queue to stop when trsync fires.
        self._stop_on_trigger_cmd.send(
            [self._foc._oid, trsync_oid], reqclock=clock)
        # Arm position-error detection in the FOC ISR.
        self._arm_cmd.send(
            [self._foc._oid,
             trsync_oid,
             REASON_ENDSTOP_HIT,
             _f2u(self._foc.sl_threshold),
             _f2u(self._foc.sl_current)],
            reqclock=clock)
        return self._dispatch.start(print_time)

    def home_wait(self, home_end_time):
        self._dispatch.wait_end(home_end_time)
        res = self._dispatch.stop()
        if res >= mcu_mod.MCU_trsync.REASON_COMMS_TIMEOUT:
            raise self._foc.printer.command_error(
                "Communication timeout during FOC sensorless homing")
        if res != REASON_ENDSTOP_HIT:
            return 0.0
        return home_end_time

    def query_endstop(self, print_time):
        return 0  # not triggered outside active homing


class FocStepper:
    """
    FOC servo axis.  Wraps a PrinterRail (which handles all standard stepper
    kinematics config) and adds FOC-specific MCU commands for motor parameters
    and optional sensorless homing.
    """

    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]

        # --- FOC-specific parameters ---
        self.pole_pairs  = config.getint('pole_pairs', 7, minval=1)
        self.vbus        = config.getfloat('vbus', 24.0, above=0.)
        self.max_current = config.getfloat('max_current', 5.0, above=0.)
        self.kp_d        = config.getfloat('kp_d',  0.01)
        self.ki_d        = config.getfloat('ki_d',  0.1)
        self.kp_q        = config.getfloat('kp_q',  0.01)
        self.ki_q        = config.getfloat('ki_q',  0.1)
        self.kp_pos      = config.getfloat('kp_pos', 1.0)

        # --- Sensorless homing ---
        self.sensorless = config.getboolean('sensorless_homing', False)
        # sensorless_threshold is in Klipper planner steps (microsteps).
        # Peek at full_steps and microsteps with note_valid=False so that
        # PrinterRail still reads and validates them normally via the config.
        _full_steps = config.getint('full_steps_per_rotation', 200,
                                    minval=1, note_valid=False)
        _microsteps = config.getint('microsteps', minval=1, note_valid=False)
        sl_threshold_steps = config.getfloat('sensorless_threshold', 50.,
                                             above=0.)
        self.sl_threshold = (sl_threshold_steps
                             * (2.0 * math.pi / (_full_steps * _microsteps)))
        self.sl_current   = config.getfloat('homing_current', 1.0, above=0.)

        # --- PrinterRail: reads all standard stepper params ---
        # rotation_distance, gear_ratio, reverse_rotation, microsteps,
        # full_steps_per_rotation, endstop_pin, position_min/max/endstop,
        # homing_speed, homing_retract_dist, homing_retract_speed,
        # second_homing_speed, homing_positive_dir
        self.rail = stepper.PrinterRail(config)

        # Connect the FOC axis to the Cartesian kinematics solver.  Using the
        # X axis itersolve gives correct step-to-mm (or step-to-rotation)
        # mapping via rotation_distance.
        self.rail.setup_itersolve('cartesian_stepper_alloc', b'x')

        # --- MCU wiring ---
        mcu_steppers = self.rail.get_steppers()
        self._mcu_stepper = mcu_steppers[0]
        self._mcu = self._mcu_stepper.get_mcu()
        self._oid = self._mcu.create_oid()

        # MCU command handles (populated in _build_config after protocol
        # negotiation).
        self._set_params_cmd = None
        self._calibrate_cmd  = None

        self._mcu.register_config_callback(self._build_config)

        # --- Sensorless virtual endstop chip ---
        if self.sensorless:
            self._sl_endstop = FocSensorlessEndstop(self, self._mcu)
            ppins = self.printer.lookup_object('pins')
            ppins.register_chip('foc_stepper_%s' % (self.name,),
                                self._sl_endstop)

        self.printer.register_event_handler('klippy:connect', self._connect)
        self.printer.register_event_handler('homing:home_rails_begin',
                                            self._on_home_rails_begin)

    def _build_config(self):
        # steps_per_rev from rail: microsteps × full_steps_per_rotation.
        # PrinterRail doesn't directly expose a getter for this; derive it
        # from the itersolve step distance.
        # steps_per_rev = 1.0 / (mcu_stepper.get_step_dist() / 1.0)
        # Simpler: compute from full_steps and microsteps via config.
        mcu_s = self._mcu_stepper
        # get_step_dist() returns mm-per-step; from it we can't easily get
        # steps_per_rev without knowing rotation_distance.  Instead, use the
        # full_steps_per_rotation and microsteps stored on the mcu_stepper.
        # Klipper stores full_steps in MCU_stepper via set_stepper_kinematics.
        # The most reliable way: rotation in steps = 1 rev / step_dist_rev
        # where step_dist_rev = step_dist_mm (since itersolve is X in mm=rev).
        # Actually, step_dist for our itersolve is rotation_distance / steps_per_rev.
        # So steps_per_rev = rotation_distance / step_dist.
        # But we do not have rotation_distance here.  Use the simplest approach:
        # pass steps_per_rev = 1 and let firmware use foc_target_steps directly
        # as an angle accumulator where each step = 2π/steps_per_rev radians.
        # We set steps_per_rev to the full_steps × microsteps product.
        # steps_per_rev: MCU_stepper stores rotation_dist / steps_per_rotation
        # = step_dist.  With our itersolve on the x-axis where "1 unit" = 1 mm
        # = 1 revolution, step_dist = rotation_distance / steps_per_rotation.
        # We need steps_per_rotation (microsteps × full_steps_per_rotation).
        # MCU_stepper._steps_per_rotation is the product; use get_step_dist()
        # and rotation_dist to recover it: steps_per_rev = rotation_dist /
        # step_dist.  PrinterRail.get_max_velocity() is unrelated; instead
        # access the stored attribute directly.
        step_dist = mcu_s.get_step_dist()
        rotation_dist = mcu_s._rotation_dist
        steps_per_rev = int(round(rotation_dist / step_dist)) if step_dist > 0 else 200

        self._mcu.add_config_cmd(
            'config_foc_stepper oid=%d steps_per_rev=%d pole_pairs=%d'
            % (self._oid, steps_per_rev, self.pole_pairs))

        cq = self._mcu_stepper.get_command_queue()
        self._set_params_cmd = self._mcu.lookup_command(
            'set_foc_motor_params oid=%c'
            ' kp_d=%u ki_d=%u kp_q=%u ki_q=%u kp_pos=%u vbus=%u max_current=%u',
            cq=cq)
        self._calibrate_cmd = self._mcu.lookup_command(
            'foc_calibrate_current_sense oid=%c', cq=cq)

    def _connect(self):
        # Calibrate zero-current ADC offset before sending any motor parameters.
        # At klippy:connect time the phases are unenergized; the firmware
        # samples CSENSE_CAL_SAMPLES ADC readings (~1.3 ms) and stores the
        # per-channel average as the runtime offset.
        if self._calibrate_cmd is not None:
            self._calibrate_cmd.send([self._oid])
        # Transmit motor parameters to the MCU after connection.
        if self._set_params_cmd is not None:
            self._set_params_cmd.send([
                self._oid,
                _f2u(self.kp_d),
                _f2u(self.ki_d),
                _f2u(self.kp_q),
                _f2u(self.ki_q),
                _f2u(self.kp_pos),
                _f2u(self.vbus),
                _f2u(self.max_current),
            ])

    def _on_home_rails_begin(self, homing, rails):
        # Re-calibrate zero-current offsets at the start of every homing move.
        # homing:home_rails_begin fires after toolhead.flush_step_generation()
        # and before any homing moves are queued, so the phases are still
        # unenergized and the measurement is valid.
        if self.rail not in rails or self._calibrate_cmd is None:
            return
        toolhead = self.printer.lookup_object('toolhead')
        print_time = toolhead.get_last_move_time()
        clock = self._mcu.print_time_to_clock(print_time)
        self._calibrate_cmd.send([self._oid], reqclock=clock)

    def get_rail(self):
        return self.rail

    def get_steppers(self):
        return self.rail.get_steppers()


def load_config_prefix(config):
    return FocStepper(config)
