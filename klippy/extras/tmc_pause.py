# TMC monitoring pause functionality
#
# This module provides the ability to temporarily pause TMC UART monitoring
# during operations that might be sensitive to UART traffic interference.
#
# Copyright (C) 2025  Alex Wiecke <alex@wiecke.com>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

import logging

class TMCMonitoringPause:
    def __init__(self, printer):
        self.printer = printer
        self.is_paused = False
        self.paused_timers = []  # Store (tmc_obj, timer_attr, timer_value) tuples
        self.pause_reason = None
        
        # Register for ready event to ensure gcode system is fully initialized
        printer.register_event_handler("klippy:ready", self._handle_ready)
        
    def _handle_ready(self):
        # Register gcode commands after Klipper is fully ready
        gcode = self.printer.lookup_object('gcode')
        gcode.register_command('TMC_PAUSE_MONITORING', self.cmd_TMC_PAUSE_MONITORING,
                              desc="Pause TMC monitoring for testing")
        gcode.register_command('TMC_RESUME_MONITORING', self.cmd_TMC_RESUME_MONITORING,
                              desc="Resume TMC monitoring for testing")
        gcode.register_command('TMC_MONITORING_STATUS', self.cmd_TMC_MONITORING_STATUS,
                              desc="Report TMC monitoring status")
        logging.info("TMC monitoring pause commands registered successfully")
        
    def cmd_TMC_PAUSE_MONITORING(self, gcmd):
        reason = gcmd.get('REASON', 'manual test')
        self.pause_monitoring(reason)
        gcmd.respond_info("TMC monitoring paused for: %s" % reason)
        
    def cmd_TMC_RESUME_MONITORING(self, gcmd):
        was_paused = self.is_paused
        reason = self.pause_reason
        self.resume_monitoring()
        if was_paused:
            gcmd.respond_info("TMC monitoring resumed (was paused for: %s)" % reason)
        else:
            gcmd.respond_info("TMC monitoring was not paused")
            
    def cmd_TMC_MONITORING_STATUS(self, gcmd):
        if self.is_paused:
            gcmd.respond_info("TMC monitoring is PAUSED for: %s (%d timers paused)" % 
                            (self.pause_reason, len(self.paused_timers)))
        else:
            gcmd.respond_info("TMC monitoring is ACTIVE")
        
    def pause_monitoring(self, reason="unknown operation"):
        """Pause all TMC monitoring timers"""
        if self.is_paused:
            logging.info("TMC monitoring already paused for: %s", self.pause_reason)
            return
            
        logging.info("Pausing TMC monitoring for: %s", reason)
        self.pause_reason = reason
        self.is_paused = True
        self.paused_timers = []
        
        # Find all TMC objects and pause their timers
        reactor = self.printer.get_reactor()
        
        # Look for TMC driver objects (tmc2209 stepper_x, tmc2130 stepper_y, etc.)
        for name, obj in self.printer.lookup_objects():
            # Check if this is a TMC driver object by looking for get_status method
            # and a name that starts with known TMC drivers
            if (name.startswith(('tmc2130', 'tmc2208', 'tmc2209', 'tmc2240', 'tmc2660', 'tmc5160')) 
                and hasattr(obj, 'get_status')):
                
                logging.debug("Examining TMC object: %s", name)
                
                # The get_status method is bound to a TMCCommandHelper instance
                # We can get the cmdhelper instance from the method's __self__ attribute
                if hasattr(obj.get_status, '__self__'):
                    cmdhelper = obj.get_status.__self__
                    logging.debug("Found TMCCommandHelper for %s", name)
                    
                    # Check for error checker timer
                    if hasattr(cmdhelper, 'echeck_helper') and hasattr(cmdhelper.echeck_helper, 'check_timer'):
                        timer = cmdhelper.echeck_helper.check_timer
                        if timer is not None:
                            try:
                                # Store the original timer but don't unregister it
                                # Instead, replace it with None to disable monitoring
                                self.paused_timers.append((cmdhelper.echeck_helper, 'check_timer', timer))
                                cmdhelper.echeck_helper.check_timer = None
                                logging.debug("Paused TMC error check timer for %s", name)
                            except Exception as e:
                                logging.warning("Failed to pause TMC error timer for %s: %s", name, e)
                                
                    # Check for stallguard recorder timer
                    if hasattr(cmdhelper, 'record_helper') and hasattr(cmdhelper.record_helper, 'query_timer'):
                        timer = cmdhelper.record_helper.query_timer
                        if timer is not None:
                            try:
                                # Store the original timer but don't unregister it
                                # Instead, replace it with None to disable monitoring
                                self.paused_timers.append((cmdhelper.record_helper, 'query_timer', timer))
                                cmdhelper.record_helper.query_timer = None
                                logging.debug("Paused TMC stallguard timer for %s", name)
                            except Exception as e:
                                logging.warning("Failed to pause TMC stallguard timer for %s: %s", name, e)
                        
        logging.info("Paused %d TMC monitoring timers", len(self.paused_timers))
        
    def resume_monitoring(self):
        """Resume all paused TMC monitoring timers"""
        if not self.is_paused:
            return
            
        logging.info("Resuming TMC monitoring (was paused for: %s)", self.pause_reason)
        
        reactor = self.printer.get_reactor()
        restored_count = 0
        
        # Restore all paused timers
        for tmc_obj, timer_attr, timer_value in self.paused_timers:
            try:
                # Restore the timer to the object
                setattr(tmc_obj, timer_attr, timer_value)
                restored_count += 1
                logging.debug("Restored TMC timer %s for object %s", timer_attr, tmc_obj)
            except Exception as e:
                logging.warning("Failed to restore TMC timer %s: %s", timer_attr, e)
                
        logging.info("Restored %d TMC monitoring timers", restored_count)
        
        # Reset state
        self.is_paused = False
        self.paused_timers = []
        self.pause_reason = None

# Global singleton access
def get_tmc_monitoring_pause(printer):
    """Get or create the TMC monitoring pause instance"""
    try:
        return printer.lookup_object('tmc_monitoring_pause')
    except printer.config_error:
        # Create and register the TMC monitoring pause instance
        tmc_pause = TMCMonitoringPause(printer)
        printer.add_object('tmc_monitoring_pause', tmc_pause)
        return tmc_pause

def load_config(config):
    """Load the TMC pause module to make commands available"""
    return get_tmc_monitoring_pause(config.get_printer())