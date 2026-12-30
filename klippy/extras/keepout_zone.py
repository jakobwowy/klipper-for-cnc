# Area in X/Y an axis may only enter while it is raised
#
# Example: a tool changer stands on the table of a milling machine.  Above
# it Z (and the dust shoe) must be all the way up.  Only the macro of the
# tool change opens the zone for its own moves.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

EPSILON = 0.000001

class KeepoutZone:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.axis = config.get('axis', 'Z').upper()
        if len(self.axis) != 1 or self.axis in "XYEFN":
            raise config.error("axis must be Z or an extra gcode axis")
        self.box = []
        for axis in "xy":
            low = config.getfloat(axis + '_min')
            self.box.append((low, config.getfloat(axis + '_max', above=low)))
        self.clear_position = config.getfloat('clear_position')
        self.message = config.get(
            'message', "%s must be raised in zone %s" % (self.axis, self.name))
        # Locked: no way in at all, no matter how high the axis is
        self.locked = config.getboolean('locked', False)
        self.locked_message = config.get(
            'locked_message', "Zone %s is locked" % (self.name,))
        self.enabled = True
        self.homing = self.homing_xy = False
        self.toolhead = None
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        self.printer.register_event_handler("homing:home_rails_begin",
                                            self._handle_home_begin)
        self.printer.register_event_handler("homing:home_rails_end",
                                            self._handle_home_end)
        self.printer.register_event_handler("gcode:command_error",
                                            self._handle_command_error)
        self.gcode = gcode = self.printer.lookup_object('gcode')
        gcode.register_mux_command("SET_KEEPOUT_ZONE", "ZONE", self.name,
                                   self.cmd_SET_KEEPOUT_ZONE,
                                   desc=self.cmd_SET_KEEPOUT_ZONE_help)
    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        self.toolhead.register_move_check(self._check_move)
    def _handle_command_error(self):
        self.enabled = True
        self.homing = self.homing_xy = False
    # The axis itself backs off its endstop a little while it homes
    def _handle_home_begin(self, homing_state, rails):
        axes = homing_state.get_axes()
        self.homing_xy = 0 in axes or 1 in axes
        if self.axis == 'Z':
            self.homing = 2 in axes
        else:
            index, ea = self._find_extra_axis()
            self.homing = ea is not None and getattr(ea, 'rail', None) in rails
    def _handle_home_end(self, homing_state, rails):
        self.homing = self.homing_xy = False
    def _find_extra_axis(self):
        # The extra axis registers itself in its own connect handler
        for index, ea in enumerate(self.toolhead.get_extra_axes()):
            if ea is not None and ea.get_axis_gcode_id() == self.axis:
                return index, ea
        return None, None
    def _homed_axes(self):
        eventtime = self.printer.get_reactor().monotonic()
        kin = self.toolhead.get_kinematics()
        return kin.get_status(eventtime)['homed_axes']
    def _find_overlap(self, move, homed_axes):
        # Part of the move above the zone, as fractions of its length
        first, last = 0., 1.
        for i, (low, high) in enumerate(self.box):
            if "xy"[i] not in homed_axes:
                # Not homed: may be anywhere, so also in the zone
                continue
            start, dist = move.start_pos[i], move.axes_d[i]
            if not dist:
                if start <= low or start >= high:
                    return None
                continue
            t1, t2 = sorted([(low - start) / dist, (high - start) / dist])
            first, last = max(first, t1), min(last, t2)
        if first >= last:
            return None
        return first, last
    def _is_inside(self, pos):
        return all(low < pos[i] < high
                   for i, (low, high) in enumerate(self.box))
    def _is_locked_for(self, move, homed_axes):
        if not self.locked or self.homing_xy:
            return False
        if 'x' not in homed_axes or 'y' not in homed_axes:
            # The position is not known, only homing gets the machine out
            return False
        # Whoever stands inside may still leave (raised, checked below)
        return (not self._is_inside(move.start_pos)
                or self._is_inside(move.end_pos))
    def _check_move(self, move):
        if not self.enabled:
            return
        index, ea = 2, None
        if self.axis != 'Z':
            index, ea = self._find_extra_axis()
            if ea is None:
                return
        if not move.axes_d[0] and not move.axes_d[1]:
            # Raising the axis (or not moving it) is always allowed
            if move.axes_d[index] >= 0. or self.homing:
                return
        homed_axes = self._homed_axes()
        overlap = self._find_overlap(move, homed_axes)
        if overlap is None:
            return
        if self._is_locked_for(move, homed_axes):
            raise self.printer.command_error(self.locked_message)
        if ea is None:
            is_homed = 'z' in homed_axes
        else:
            is_homed = bool(ea.get_status(0.)['homed_axes'])
        if not is_homed:
            raise self.printer.command_error(
                "%s (%s not homed)" % (self.message, self.axis))
        lowest = min([move.start_pos[index] + t * move.axes_d[index]
                      for t in overlap])
        if lowest < self.clear_position - EPSILON:
            raise self.printer.command_error(
                "%s (%s %.1f, needs %.1f)" % (self.message, self.axis, lowest,
                                              self.clear_position))
    def _close_after_script(self, eventtime):
        # The mutex is free once the outermost script has ended, no matter
        # how: a macro that failed or was aborted never closes the zone itself
        with self.gcode.get_mutex():
            self.enabled = True
    cmd_SET_KEEPOUT_ZONE_help = "Open, close or lock a keepout zone"
    def cmd_SET_KEEPOUT_ZONE(self, gcmd):
        lock = gcmd.get_int('LOCK', None, minval=0, maxval=1)
        if lock is not None:
            self.locked = bool(lock)
            if gcmd.get('ENABLE', None) is None:
                return
        self.enabled = bool(gcmd.get_int('ENABLE', minval=0, maxval=1))
        if not self.enabled:
            reactor = self.printer.get_reactor()
            reactor.register_callback(self._close_after_script)
    def get_status(self, eventtime):
        (x_min, x_max), (y_min, y_max) = self.box
        return {'enabled': self.enabled, 'locked': self.locked,
                'axis': self.axis,
                'x_min': x_min, 'x_max': x_max,
                'y_min': y_min, 'y_max': y_max,
                'clear_position': self.clear_position}

def load_config_prefix(config):
    return KeepoutZone(config)
