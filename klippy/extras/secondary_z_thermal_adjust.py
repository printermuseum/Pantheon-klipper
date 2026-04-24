# Secondary Z Thermal Adjust
#
# This file may be distributed under the terms of the GNU GPLv3 license.

# Independent second instance of z_thermal_adjust. Allows a second frame
# temperature sensor to drive an additional, stacked Z compensation.

from . import z_thermal_adjust


class SecondaryZThermalAdjuster(z_thermal_adjust.ZThermalAdjuster):
    cmd_name = 'SET_SECONDARY_Z_THERMAL_ADJUST'
    stats_name = 'secondary_z_thermal_adjust'


def load_config(config):
    return SecondaryZThermalAdjuster(config)
