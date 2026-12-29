# Limit the gap between two axes that can collide with each other
#
# Example: a motorized dust shoe (axis C) hangs on the gantry below the
# spindle clamp, which moves with Z.  The clamp hits the shoe when the
# shoe is up and Z goes down: "C - Z" must not exceed a fixed value.
#
# This file may be distributed under the terms of the GNU GPLv3 license.

EPSILON = 0.000001

class AxisGapLimit:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.name = config.get_name().split()[-1]
        self.upper = config.get('upper_axis').upper()
        self.lower = config.get('lower_axis', 'Z').upper()
        if len(self.upper) != 1 or self.upper in "XYZEFN":
            raise config.error("upper_axis must be an extra gcode axis")
        if self.lower not in ("X", "Y", "Z"):
            raise config.error("lower_axis must be X, Y or Z")
        self.lower_index = "XYZ".index(self.lower)
        self.max_gap = config.getfloat('max_gap')
        self.toolhead = None
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        self.printer.register_event_handler("homing:home_rails_begin",
                                            self._handle_home_begin)
    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        self.toolhead.register_move_check(self._check_move)
    def _find_upper(self):
        # The extra axis registers itself in its own connect handler
        for index, ea in enumerate(self.toolhead.get_extra_axes()):
            if ea is not None and ea.get_axis_gcode_id() == self.upper:
                return index, ea
        return None, None
    def _lower_status(self):
        eventtime = self.printer.get_reactor().monotonic()
        return self.toolhead.get_kinematics().get_status(eventtime)
    def _is_lower_homed(self):
        return self.lower.lower() in self._lower_status()['homed_axes']
    def _describe(self, upper_pos, lower_pos):
        return ("%s %.1f with %s %.1f would collide (%s: %s may be at most"
                " %.1f above %s)" % (self.upper, upper_pos, self.lower,
                                     lower_pos, self.name, self.upper,
                                     self.max_gap, self.lower))
    def _check_move(self, move):
        index, ea = self._find_upper()
        if ea is None:
            return
        upper_d = move.axes_d[index]
        lower_d = move.axes_d[self.lower_index]
        # Moving apart is always allowed (homing, getting out of the limit)
        if upper_d - lower_d <= EPSILON:
            return
        upper_pos = move.end_pos[index]
        lower_pos = move.end_pos[self.lower_index]
        # An axis without a reference may be anywhere: assume the worst
        if not ea.get_status(0.)['homed_axes']:
            upper_pos = ea.get_range()[1]
            if upper_pos is None:
                return
        if not self._is_lower_homed():
            lower_pos = self._lower_status()['axis_minimum'][self.lower_index]
        if upper_pos - lower_pos > self.max_gap + EPSILON:
            raise self.printer.command_error(
                self._describe(upper_pos, lower_pos))
    def _handle_home_begin(self, homing_state, rails):
        index, ea = self._find_upper()
        if ea is None or getattr(ea, 'rail', None) not in rails:
            return
        hi = ea.rail.get_homing_info()
        if not hi.positive_dir:
            return
        if not self._is_lower_homed():
            raise self.printer.command_error(
                "Home %s before %s (%s)" % (self.lower, self.upper, self.name))
        lower_pos = self.toolhead.get_position()[self.lower_index]
        if hi.position_endstop - lower_pos > self.max_gap + EPSILON:
            raise self.printer.command_error(
                self._describe(hi.position_endstop, lower_pos))
    def get_status(self, eventtime):
        return {'upper_axis': self.upper, 'lower_axis': self.lower,
                'max_gap': self.max_gap}

def load_config_prefix(config):
    return AxisGapLimit(config)
