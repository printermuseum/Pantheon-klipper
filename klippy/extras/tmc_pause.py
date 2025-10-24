# Simple TMC monitoring pause system for probing operations
#
# Copyright (C) 2025  Alex Wiecke <alex@pantheondesign.ca>
#
# This file may be distributed under the terms of the GNU GPLv3 license.

######################################################################
# Global TMC monitoring pause system
######################################################################

class TMCMonitoringPause:
    def __init__(self, printer):
        self.printer = printer
        self.is_paused = False
        self.paused_objects = []
        
    def pause_monitoring(self, reason="probing operation"):
        """Pause TMC status monitoring across all TMC objects"""
        if self.is_paused:
            return  # Already paused
            
        self.is_paused = True
        self.paused_objects = []
        
        # Find all TMC objects and pause their monitoring
        for name, obj in self.printer.lookup_objects():
            # Look for TMC driver status objects
            if hasattr(obj, 'check_timer') and hasattr(obj, '_do_periodic_check'):
                try:
                    if obj.check_timer is not None:
                        self.printer.get_reactor().unregister_timer(obj.check_timer)
                        self.paused_objects.append((obj, obj.check_timer))
                        obj.check_timer = None
                except:
                    pass  # Ignore errors
                    
            # Look for TMC stallguard dump objects  
            if hasattr(obj, 'query_timer') and hasattr(obj, '_query_tmc'):
                try:
                    if obj.query_timer is not None:
                        self.printer.get_reactor().unregister_timer(obj.query_timer)
                        self.paused_objects.append((obj, obj.query_timer))
                        obj.query_timer = None
                except:
                    pass  # Ignore errors
        
        import logging
        logging.info(f"TMC monitoring paused for {reason} - {len(self.paused_objects)} timers stopped")
    
    def resume_monitoring(self):
        """Resume TMC status monitoring for all paused objects"""
        if not self.is_paused:
            return  # Not paused
            
        reactor = self.printer.get_reactor()
        resumed_count = 0
        
        # Restore all paused timers
        for obj, timer in self.paused_objects:
            try:
                # Restore the timer with a small delay to avoid immediate conflicts
                if hasattr(obj, '_do_periodic_check'):
                    # TMC driver status object
                    obj.check_timer = reactor.register_timer(obj._do_periodic_check,
                                                           reactor.monotonic() + 0.5)
                elif hasattr(obj, '_query_tmc'):
                    # TMC stallguard object
                    obj.query_timer = reactor.register_timer(obj._query_tmc,
                                                           reactor.monotonic() + 0.5)
                resumed_count += 1
            except:
                pass  # Ignore errors
        
        self.paused_objects = []
        self.is_paused = False
        
        import logging
        logging.info(f"TMC monitoring resumed - {resumed_count} timers restarted")

# Global instance
_tmc_pause_instance = None

def get_tmc_monitoring_pause(printer):
    """Get the global TMC monitoring pause instance"""
    global _tmc_pause_instance
    if _tmc_pause_instance is None:
        _tmc_pause_instance = TMCMonitoringPause(printer)
    return _tmc_pause_instance