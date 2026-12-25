# Directional G38 probe support
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import logging
from .homing import HomingMove


class ProbeG38:
    def __init__(self, config, endstop_name='probe'):
        self.printer = config.get_printer()
        self.section_name = config.get_name()
        self.recovery_time = config.getfloat('recovery_time', 0.4, minval=0.)
        # Extra axes (manual steppers with a gcode_axis) that this probe may
        # move. Empty by default, which keeps probing limited to X, Y and Z.
        self.extra_axes = self._parse_extra_axes(config)
        self.extra_axis_steppers = {}
        self.extra_axis_stepper_names = set()
        # Create the probe endstop from the configured pin.
        self.mcu_endstop = self.printer.lookup_object('pins').setup_pin(
            'endstop', config.get('pin'))
        # Expose the probe through QUERY_ENDSTOPS / M119.
        self.endstop_name = endstop_name
        query_endstops = self.printer.load_object(config, 'query_endstops')
        query_endstops.register_endstop(self.mcu_endstop, self.endstop_name)
        # Register g-code commands.
        self.gcode = self.printer.lookup_object('gcode')
        self.toolhead = None
        self.gcode_move = None
        self.register_commands()
        self.printer.register_event_handler('klippy:mcu_identify',
                                            self._handle_mcu_identify)

    def register_commands(self):
        gcode = self.gcode
        gcode.register_command('G38.2', self.cmd_G38_2,
                               when_not_ready=False, desc=self.cmd_G38_2_help)
        gcode.register_command('G38.3', self.cmd_G38_3,
                               when_not_ready=False, desc=self.cmd_G38_3_help)
        gcode.register_command('G38.4', self.cmd_G38_4,
                               when_not_ready=False, desc=self.cmd_G38_4_help)
        gcode.register_command('G38.5', self.cmd_G38_5,
                               when_not_ready=False, desc=self.cmd_G38_5_help)
        gcode.register_command('QUERY_PROBE', self.cmd_QUERY_PROBE,
                               desc=self.cmd_QUERY_PROBE_help)

    def _parse_extra_axes(self, config):
        axes = []
        for axis in config.get('extra_axes', '').split(','):
            axis = axis.strip().upper()
            if not axis:
                continue
            if len(axis) != 1 or not axis.isalpha() or axis in "XYZEFN":
                raise config.error(
                    "Option 'extra_axes' in section '%s' has an invalid"
                    " axis '%s'" % (self.section_name, axis))
            if axis in axes:
                raise config.error(
                    "Option 'extra_axes' in section '%s' lists axis '%s'"
                    " twice" % (self.section_name, axis))
            axes.append(axis)
        return axes

    def _handle_mcu_identify(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        self.gcode_move = self.printer.lookup_object('gcode_move')
        # Associate the X, Y and Z steppers with the probe endstop so that
        # HomingMove can stop the move when the probe triggers.
        kin = self.toolhead.get_kinematics()
        for stepper in kin.get_steppers():
            if (stepper.is_active_axis('x')
                    or stepper.is_active_axis('y')
                    or stepper.is_active_axis('z')):
                self.mcu_endstop.add_stepper(stepper)
        if self.extra_axes:
            self._attach_extra_axes()

    def _attach_extra_axes(self):
        # The steppers have to be attached while the MCUs are identified,
        # because the trigger synchronization is configured at that point.
        # The extra axes only register with the toolhead later, on
        # klippy:connect, so the manual steppers are matched by the
        # gcode_axis option they declare.
        by_axis = {}
        for name, obj in self.printer.lookup_objects('manual_stepper'):
            axis = getattr(obj, 'decl_gcode_axis', None)
            if axis:
                by_axis[axis] = obj
        for axis in self.extra_axes:
            mstepper = by_axis.get(axis)
            if mstepper is None:
                raise self.printer.config_error(
                    "Option 'extra_axes' in section '%s': no [manual_stepper]"
                    " section declares 'gcode_axis: %s'"
                    % (self.section_name, axis))
            self.extra_axis_steppers[axis] = mstepper
            for stepper in mstepper.get_steppers():
                self.mcu_endstop.add_stepper(stepper)
                self.extra_axis_stepper_names.add(stepper.get_name())

    cmd_QUERY_PROBE_help = "Return the status of the G38 probe"
    def cmd_QUERY_PROBE(self, gcmd):
        toolhead = self.printer.lookup_object('toolhead')
        print_time = toolhead.get_last_move_time()
        res = self.mcu_endstop.query_endstop(print_time)
        gcmd.respond_info("%s: %s" % (self.endstop_name,
                                      ["open", "TRIGGERED"][not not res],))

    def _get_probe_move(self, gcmd):
        # Parse the target position and feedrate for a G38 move, mirroring
        # the coordinate handling of G1 (absolute/relative and base position).
        params = gcmd.get_command_parameters()
        pos = list(self.toolhead.get_position())
        base_position = self.gcode_move.base_position
        absolute_coord = self.gcode_move.absolute_coord
        probe_axes = []
        extra_axes = []
        try:
            for axis, index in self.gcode_move.axis_map.items():
                if axis in 'XYZ':
                    axes = probe_axes
                elif axis in self.extra_axes:
                    axes = extra_axes
                else:
                    continue
                if axis in params:
                    v = float(params[axis])
                    if not absolute_coord:
                        pos[index] += v
                    else:
                        pos[index] = v + base_position[index]
                    axes.append(axis.lower())
            speed = self.gcode_move.speed
            if 'F' in params:
                gcode_speed = float(params['F'])
                if gcode_speed <= 0.:
                    raise gcmd.error("Invalid speed in '%s'"
                                     % (gcmd.get_commandline(),))
                speed = gcode_speed * self.gcode_move.speed_factor
        except ValueError:
            raise gcmd.error("Unable to parse probe move '%s'"
                             % (gcmd.get_commandline(),))
        if extra_axes:
            if probe_axes:
                raise gcmd.error("G38 can not probe X, Y or Z together with"
                                 " an extra axis in '%s'"
                                 % (gcmd.get_commandline(),))
            if len(extra_axes) > 1:
                raise gcmd.error("G38 can probe only one extra axis at a"
                                 " time in '%s'" % (gcmd.get_commandline(),))
            return pos, speed, extra_axes
        if not probe_axes:
            if self.extra_axes:
                raise gcmd.error("G38 requires one of X, Y, Z or %s"
                                 % (", ".join(self.extra_axes),))
            raise gcmd.error("G38 requires at least one of X, Y, or Z")
        return pos, speed, probe_axes

    def _check_no_movement(self, hmove, probe_axes):
        if self.printer.get_start_args().get('debuginput') is not None:
            return None
        for sp in hmove.stepper_positions:
            if sp.start_pos != sp.trig_pos:
                continue
            sp_name = sp.stepper_name
            # Extra axis steppers stand still during an XYZ probe.
            if sp_name in self.extra_axis_stepper_names:
                continue
            if any(axis in sp_name.lower() for axis in probe_axes):
                return sp.endstop_name
        return None

    def _check_extra_axis_no_movement(self, hmove, mstepper):
        # Match by stepper name: a substring test on the axis letter would
        # also match unrelated names, such as 'a' in "manual_stepper".
        if self.printer.get_start_args().get('debuginput') is not None:
            return None
        names = set(s.get_name() for s in mstepper.get_steppers())
        for sp in hmove.stepper_positions:
            if sp.stepper_name in names and sp.start_pos == sp.trig_pos:
                return sp.endstop_name
        return None

    def _report(self, status, epos):
        msg = " ".join(["%s=%.3f" % (axis.lower(), epos[index])
                        for axis, index in self.gcode_move.axis_map.items()])
        self.gcode.respond_info("%s at %s" % (status, msg))

    def _probe(self, gcmd, error_out, trigger_invert):
        pos, speed, probe_axes = self._get_probe_move(gcmd)
        # A probe move shorter than one step has no length: no stepper would
        # move, and the no-movement check below would report a trigger.
        # Macros compute targets and may land on the current position (or
        # a rounding error away), so this is not an error for the
        # non-failing variants (G38.3, G38.5).
        cur = self.toolhead.get_position()
        step = max(s.get_step_dist() for s in self.mcu_endstop.get_steppers())
        if all(abs(p - c) < step for p, c in zip(pos, cur)):
            if error_out:
                raise gcmd.error("Probe move has no length in '%s'"
                                 % (gcmd.get_commandline(),))
            self._report("probe ended without trigger", cur)
            return cur
        if probe_axes[0].upper() in self.extra_axis_steppers:
            return self._probe_extra_axis(gcmd, probe_axes[0].upper(), pos,
                                          speed, error_out, trigger_invert)
        if self.recovery_time:
            self.toolhead.dwell(self.recovery_time)
        hmove = HomingMove(self.printer, [(self.mcu_endstop,
                                           self.endstop_name)])
        try:
            epos = hmove.homing_move(pos, speed, probe_pos=True,
                                     triggered=trigger_invert,
                                     check_triggered=error_out)
        except self.printer.command_error:
            if self.printer.is_shutdown():
                raise self.printer.command_error(
                    "Probing failed due to printer shutdown")
            raise
        if self._check_no_movement(hmove, probe_axes) is not None:
            raise self.printer.command_error(
                "Probe triggered prior to movement")
        # Report the trigger position.
        haltpos = self.toolhead.get_position()
        status = "probe trigger"
        if haltpos == pos:
            status = "probe ended without trigger"
        self._report(status, epos)
        return epos

    def _probe_extra_axis(self, gcmd, axis, pos, speed, error_out,
                          trigger_invert):
        # An extra axis is not driven by the toolhead's drip moves, so the
        # probing move runs on the manual stepper itself, the same way it
        # homes its axis, with the probe as the endstop.
        mstepper = self.extra_axis_steppers[axis]
        if mstepper.get_axis_gcode_id() != axis:
            raise gcmd.error("Axis %s is not registered as a g-code axis"
                             % (axis,))
        if mstepper.can_home and not mstepper.homed:
            raise gcmd.error("Must home axis %s first" % (axis,))
        index = self.gcode_move.axis_map[axis]
        target = pos[index]
        pos_min, pos_max = mstepper.get_range()
        if self.toolhead.are_limits_enabled() and (
                (pos_min is not None and target < pos_min)
                or (pos_max is not None and target > pos_max)):
            raise gcmd.error("Move out of range: %s=%.3f" % (axis, target))
        if self.recovery_time:
            self.toolhead.dwell(self.recovery_time)
        mstepper.homing_accel = mstepper.accel
        hmove = HomingMove(self.printer, [(self.mcu_endstop,
                                           self.endstop_name)], mstepper)
        try:
            trigpos = hmove.homing_move([target, 0., 0., 0.], speed,
                                        probe_pos=True,
                                        triggered=trigger_invert,
                                        check_triggered=error_out)
        except self.printer.command_error:
            if self.printer.is_shutdown():
                raise self.printer.command_error(
                    "Probing failed due to printer shutdown")
            raise
        finally:
            # Let the toolhead wait for the probing move, and make the next
            # G-Code move start from the position the axis stopped at.
            mstepper.sync_print_time()
            self.gcode_move.reset_last_position()
        if self._check_extra_axis_no_movement(hmove, mstepper) is not None:
            raise self.printer.command_error(
                "Probe triggered prior to movement")
        haltpos = self.toolhead.get_position()
        status = "probe trigger"
        if haltpos[index] == target:
            status = "probe ended without trigger"
        epos = list(haltpos)
        epos[index] = trigpos[0]
        self._report(status, epos)
        return epos

    cmd_G38_2_help = "Probe toward workpiece, stop on contact, error on failure"
    def cmd_G38_2(self, gcmd):
        self._probe(gcmd, error_out=True, trigger_invert=True)

    cmd_G38_3_help = "Probe toward workpiece, stop on contact"
    def cmd_G38_3(self, gcmd):
        self._probe(gcmd, error_out=False, trigger_invert=True)

    cmd_G38_4_help = ("Probe away from workpiece, stop on loss of contact,"
                      " error on failure")
    def cmd_G38_4(self, gcmd):
        self._probe(gcmd, error_out=True, trigger_invert=False)

    cmd_G38_5_help = "Probe away from workpiece, stop on loss of contact"
    def cmd_G38_5(self, gcmd):
        self._probe(gcmd, error_out=False, trigger_invert=False)


def load_config(config):
    return ProbeG38(config)
