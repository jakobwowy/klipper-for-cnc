# Stop a running program quickly, lift the tool and switch the spindle off
#
# Copyright (C) 2026  Jakob Wowy
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import collections, logging, math
import chelper, mcu

# How long finished moves are kept to look up the position at the request
HISTORY_TIME = 2.
TIME_EPSILON = 1e-6
# Z counts as lifted when less than this is missing
MIN_LIFT = .001


######################################################################
# Braking on the planned path
######################################################################

# Return distance along the move and velocity at time t after its start
def _state_in_move(move, t):
    t = max(0., min(t, move.accel_t + move.cruise_t + move.decel_t))
    if t < move.accel_t:
        return ((move.start_v + .5 * move.accel * t) * t,
                move.start_v + move.accel * t)
    dist = .5 * (move.start_v + move.cruise_v) * move.accel_t
    t -= move.accel_t
    if t < move.cruise_t:
        return dist + move.cruise_v * t, move.cruise_v
    dist += move.cruise_v * move.cruise_t
    t -= move.cruise_t
    return (dist + (move.cruise_v - .5 * move.accel * t) * t,
            max(0., move.cruise_v - move.accel * t))

def _move_end_time(print_time, move):
    return print_time + move.accel_t + move.cruise_t + move.decel_t

def _move_pos(move, dist):
    return [p + r * dist for p, r in zip(move.start_pos, move.axes_r)]

# Return the position at print_time.  'planned' is a time ordered list of
# (start_time, move) and default_pos is the position without any motion.  A
# finished move says nothing about the position, as the coordinates may have
# been set anew since (eg, by homing).
def position_at(planned, print_time, default_pos):
    for start_time, move in planned:
        if start_time > print_time:
            return list(move.start_pos)
        if print_time < _move_end_time(start_time, move):
            dist, v = _state_in_move(move, print_time - start_time)
            return _move_pos(move, dist)
    return list(default_pos)

# A stretch of constant deceleration, in the form process_move() expects
class BrakeSegment:
    accel_t = cruise_t = 0.
    def __init__(self, move, start_dist, start_v, accel, dist, decel_t):
        self.is_kinematic_move = move.is_kinematic_move
        self.axes_r = move.axes_r
        self.start_pos = _move_pos(move, start_dist)
        self.end_pos = _move_pos(move, start_dist + dist)
        self.start_v = self.cruise_v = start_v
        self.accel = accel
        self.decel_t = decel_t

# Replace the motion after print_time by a stop on the same path.  Returns the
# velocity at print_time and the segments.  calc_accel(move) gives the wanted
# deceleration.  A move is never braked slower than it was planned with, thus
# the velocity stays below the plan everywhere, also in corners.
def plan_brake(planned, print_time, calc_accel):
    segments = []
    start_v = v = None
    for start_time, move in planned:
        if _move_end_time(start_time, move) <= print_time:
            continue
        dist = 0.
        if v is None:
            if start_time > print_time + TIME_EPSILON:
                # Not moving at this time
                return 0., segments
            dist, v = _state_in_move(move, print_time - start_time)
            start_v = v
        accel = max(move.accel, calc_accel(move))
        remain = max(0., move.move_d - dist)
        need = v**2 / (2. * accel)
        if need <= remain:
            if v:
                segments.append(BrakeSegment(move, dist, v, accel,
                                             need, v / accel))
            return start_v, segments
        end_v = math.sqrt(max(0., v**2 - 2. * accel * remain))
        if end_v < v:
            segments.append(BrakeSegment(move, dist, v, accel,
                                         remain, (v - end_v) / accel))
        v = end_v
    return start_v or 0., segments


######################################################################
# Request handling
######################################################################

class QuickStop:
    def __init__(self, config):
        self.printer = config.get_printer()
        self.reactor = self.printer.get_reactor()
        self.gcode = self.printer.lookup_object('gcode')
        self.motion_queuing = self.printer.load_object(config,
                                                       'motion_queuing')
        # Configuration
        self.brake_accel = config.getfloat('brake_accel', 500., above=0.)
        self.brake_z_accel = config.getfloat('brake_z_accel', None, above=0.)
        self.lift_position = config.getfloat('lift_position', None)
        self.lift_speed = config.getfloat('lift_speed', None, above=0.)
        self.lift_accel = config.getfloat('lift_accel', None, above=0.)
        self.spindle_off_lift = config.getfloat('spindle_off_lift', 5.,
                                                minval=0.)
        self.spindle_pin_names = config.getlist('spindle_pins', ())
        self.short_window = config.getfloatlist('short_step_window',
                                                (.150, .200), count=2)
        if not .110 <= self.short_window[0] < self.short_window[1] <= .700:
            raise config.error("Invalid short_step_window in section '%s'"
                               % (config.get_name(),))
        gcode_macro = self.printer.load_object(config, 'gcode_macro')
        self.finish_gcode = gcode_macro.load_template(
            config, 'finish_gcode', '')
        # State
        self.toolhead = None
        self.spindle_pins = []
        self.planned = collections.deque()
        self.is_active = self.is_own_move = False
        self.last = {'mode': None, 'request_position': None,
                     'stop_position': None}
        # Used to discard steps already in the micro-controllers
        ffi_main, ffi_lib = chelper.get_ffi()
        self.trdispatch = ffi_main.gc(ffi_lib.trdispatch_alloc(), ffi_lib.free)
        self.trsyncs = {}
        # Register handlers
        self.printer.register_event_handler("klippy:mcu_identify",
                                            self._handle_mcu_identify)
        self.printer.register_event_handler("klippy:connect",
                                            self._handle_connect)
        self.printer.register_event_handler("klippy:ready",
                                            self._handle_ready)
        self.printer.register_event_handler("virtual_sdcard:reset_file",
                                            self._handle_reset_file)
        webhooks = self.printer.lookup_object('webhooks')
        webhooks.register_endpoint('quick_stop/ramp', self._handle_ramp)
        webhooks.register_endpoint('quick_stop/hard', self._handle_hard)
        self.gcode.register_command('SET_STEP_WINDOW', self.cmd_SET_STEP_WINDOW,
                                    desc=self.cmd_SET_STEP_WINDOW_help)
    def _handle_mcu_identify(self):
        kin = self.printer.lookup_object('toolhead').get_kinematics()
        for s in kin.get_steppers():
            s_mcu = s.get_mcu()
            if s_mcu not in self.trsyncs:
                self.trsyncs[s_mcu] = mcu.MCU_trsync(s_mcu, self.trdispatch)
            self.trsyncs[s_mcu].add_stepper(s)
    def _handle_connect(self):
        self.toolhead = self.printer.lookup_object('toolhead')
        self.toolhead.register_queued_move_callback(self._note_move)
        self.toolhead.register_move_check(self._check_move)
        for name in self.spindle_pin_names:
            pin = self.printer.lookup_object(name, None)
            if not hasattr(pin, 'set_value_at'):
                raise self.printer.config_error(
                    "Unknown pin '%s' in spindle_pins of quick_stop" % (name,))
            self.spindle_pins.append(pin)
    def _handle_ready(self):
        # With input shaping steps depend on motion before and after them
        if self.motion_queuing.get_kin_flush_delay() > .0015:
            raise self.printer.config_error(
                "quick_stop can't be used with input_shaper"
                " or pressure_advance")
    def _handle_reset_file(self):
        self.motion_queuing.set_step_gen_window()
    # Tracking of planned moves
    def _note_move(self, print_time, move):
        planned = self.planned
        planned.append((print_time, move))
        expire_time = self._est_print_time() - HISTORY_TIME
        while planned and _move_end_time(*planned[0]) < expire_time:
            planned.popleft()
    def _check_move(self, move):
        # A command may queue many moves (eg, G2) - end it as well
        if not self.is_own_move:
            self.gcode.check_abort()
    def _est_print_time(self):
        return self.toolhead.mcu.estimated_print_time(self.reactor.monotonic())
    # Shared steps of both modes
    def _begin(self, mode):
        # Returns a result if there is nothing to stop
        if self.is_active:
            return {'result': 'active'}
        est_print_time = self._est_print_time()
        sdcard = self.printer.lookup_object('virtual_sdcard', None)
        is_running = sdcard is not None and sdcard.is_active()
        is_moving = (self.toolhead.print_time > est_print_time
                     or not self.toolhead.lookahead.is_empty())
        if not (is_running or is_moving or self.gcode.get_mutex().test()):
            return {'result': 'idle'}
        self.is_active = True
        self.gcode.abort_commands("Stopped by quick_stop")
        if sdcard is not None:
            sdcard.must_pause_work = True
        self.last = {'mode': mode, 'request_position': None,
                     'stop_position': None}
        return None
    def _discard_plan(self):
        # Take over all planned motion.  Returns it and the earliest time at
        # which something else can happen.
        th = self.toolhead
        est_print_time = self._est_print_time()
        restart_time = self.motion_queuing.commit_step_gen()
        planned = list(self.planned)
        next_time = max([th.print_time, restart_time]
                        + [_move_end_time(*p) for p in planned[-1:]])
        for move in th.take_lookahead_moves():
            planned.append((next_time, move))
            next_time = _move_end_time(next_time, move)
        self.planned.clear()
        self.last['request_position'] = position_at(
            planned, est_print_time, th.commanded_pos)[:3]
        pos = position_at(planned, restart_time, th.commanded_pos)
        th.restart_from(restart_time, pos)
        # Same for the extra axes that took part in the discarded moves
        for i, ea in enumerate(th.get_extra_axes()):
            if ea is None or not [1 for t, m in planned if m.axes_d[i]
                                  and _move_end_time(t, m) > restart_time]:
                continue
            ffi_main, ffi_lib = chelper.get_ffi()
            ffi_lib.trapq_set_position(ea.get_trapq(), restart_time,
                                       pos[i], 0., 0.)
            ea.commanded_pos = pos[i]
        return planned, restart_time
    def _calc_brake_accel(self, move):
        if not move.is_kinematic_move or [1 for d in move.axes_d[3:] if d]:
            # Keep to the limits of the extra axes
            return move.accel
        accel = self.brake_accel
        z_r = abs(move.axes_r[2])
        if z_r:
            z_accel = self.brake_z_accel
            if z_accel is None:
                z_accel = self.toolhead.get_kinematics().max_z_accel
            accel = min(accel, z_accel / z_r)
        return accel
    def _queue_brake(self, segments, print_time):
        th = self.toolhead
        for seg in segments:
            if seg.is_kinematic_move:
                th.trapq_append(
                    th.trapq, print_time, 0., 0., seg.decel_t,
                    seg.start_pos[0], seg.start_pos[1], seg.start_pos[2],
                    seg.axes_r[0], seg.axes_r[1], seg.axes_r[2],
                    seg.start_v, seg.cruise_v, seg.accel)
            for i, ea in enumerate(th.get_extra_axes()):
                if ea is not None and seg.axes_r[i]:
                    ea.process_move(print_time, seg, i)
            print_time += seg.decel_t
            th.commanded_pos[:] = seg.end_pos
        th.print_time = print_time
        self.motion_queuing.note_mcu_movequeue_activity(print_time)
        return print_time
    def _spindle_off(self, print_time):
        for pin in self.spindle_pins:
            pin.set_value_at(print_time, 0.)
    def _queue_lift(self):
        # Queue the way up as a whole, as the program that was stopped may
        # still sleep in one of its commands for a while.
        th = self.toolhead
        kin = th.get_kinematics()
        kin_status = kin.get_status(self.reactor.monotonic())
        z = th.commanded_pos[2]
        top = self.lift_position
        if top is None:
            top = kin_status['axis_maximum'][2] - .01
        # The toolhead ignores a distance that is only a rounding error
        if ('z' not in kin_status['homed_axes']
            or top - z < MIN_LIFT):
            self._spindle_off(th.print_time)
            return
        old_limits = th.max_accel, kin.max_z_accel, kin.max_z_velocity
        try:
            self.is_own_move = True
            if self.lift_accel is not None:
                th.max_accel = kin.max_z_accel = self.lift_accel
            if self.lift_speed is not None:
                kin.max_z_velocity = self.lift_speed
            pos = list(th.commanded_pos)
            pos[2] = min(top, z + self.spindle_off_lift)
            if pos[2] - z >= MIN_LIFT:
                th.move(pos, kin.max_z_velocity)
                th.lookahead.get_last().timing_callbacks.append(
                    self._spindle_off)
            else:
                self._spindle_off(th.print_time)
            pos[2] = top
            th.move(pos, kin.max_z_velocity)
        finally:
            self.is_own_move = False
            th.max_accel, kin.max_z_accel, kin.max_z_velocity = old_limits
    def _complete(self, clear_reference):
        self.printer.lookup_object('gcode_move').reset_last_position()
        self.reactor.register_callback(
            lambda eventtime: self._finish(clear_reference))
    def _finish(self, clear_reference):
        # Runs once the stopped commands have returned
        try:
            with self.gcode.get_mutex():
                self.gcode.clear_abort()
                self.motion_queuing.set_step_gen_window()
                sdcard = self.printer.lookup_object('virtual_sdcard', None)
                if sdcard is not None:
                    sdcard.do_cancel()
                self.toolhead.wait_moves()
                self.printer.lookup_object('gcode_move').reset_last_position()
                if clear_reference:
                    self.toolhead.clear_homing_state("xyz")
                self.gcode.run_script_from_command(self.finish_gcode.render())
        except self.gcode.error as e:
            logging.exception("quick_stop finish_gcode")
            self.gcode.respond_raw("!! quick_stop: %s" % (e,))
        finally:
            self.is_active = False
    def _fail(self):
        # Never leave the machine moving after a stop was requested
        logging.exception("quick_stop")
        self.printer.invoke_shutdown("Internal error in quick_stop")
    # Stop with a ramp, keeps the reference
    def _handle_ramp(self, web_request):
        res = self._begin('ramp')
        if res is not None:
            web_request.send(res)
            return
        try:
            if self.motion_queuing.check_drip_timing() is not None:
                # Homing and probing moves end on their own trigger
                self._complete(False)
                web_request.send({'result': 'after_probe'})
                return
            with self.reactor.assert_no_pause():
                est_print_time = self._est_print_time()
                planned, restart_time = self._discard_plan()
                v, segments = plan_brake(planned, restart_time,
                                         self._calc_brake_accel)
                stop_time = self._queue_brake(segments, restart_time)
                self.last['stop_position'] = self.toolhead.commanded_pos[:3]
                self._queue_lift()
                self.toolhead.finish_restart()
        except Exception:
            self._fail()
            raise
        self._complete(False)
        web_request.send({
            'result': 'stopping', 'velocity': v,
            'step_window': restart_time - est_print_time,
            'stop_time': stop_time - est_print_time,
            'lift_time': self.toolhead.print_time - est_print_time,
            'request_position': self.last['request_position'],
            'stop_position': self.last['stop_position']})
    # Stop at once, steps may get lost
    def _handle_hard(self, web_request):
        if self.motion_queuing.check_drip_timing() is not None:
            self.printer.invoke_shutdown("quick_stop during homing or probing")
            web_request.send({'result': 'shutdown'})
            return
        res = self._begin('hard')
        if res is not None:
            web_request.send(res)
            return
        try:
            # Discard everything the micro-controllers have queued
            for ts in self.trsyncs.values():
                ts.trigger_now()
            th = self.toolhead
            kin = th.get_kinematics()
            with self.reactor.assert_no_pause():
                est_print_time = self._est_print_time()
                self._discard_plan()
                before = [(s, s.get_commanded_position(), s.get_mcu_position())
                          for s in kin.get_steppers()]
            for ts in self.trsyncs.values():
                ts.finish_trigger_now()
            kin_spos = {
                s.get_name(): cpos + ((s.get_mcu_position() - mpos)
                                      * s.get_step_dist())
                for s, cpos, mpos in before}
            pos = list(kin.calc_position(kin_spos)) + th.commanded_pos[3:]
            th.set_position(pos)
            self.last['stop_position'] = pos[:3]
            with self.reactor.assert_no_pause():
                restart_time = self.motion_queuing.commit_step_gen()
                th.restart_from(restart_time, pos)
                self._queue_lift()
                th.finish_restart()
        except Exception:
            self._fail()
            raise
        self._complete(True)
        web_request.send({
            'result': 'stopping',
            'lift_time': th.print_time - est_print_time,
            'request_position': self.last['request_position'],
            'stop_position': self.last['stop_position']})
    # Step window
    cmd_SET_STEP_WINDOW_help = "Generate steps less far ahead (SHORT=1)"
    def cmd_SET_STEP_WINDOW(self, gcmd):
        if gcmd.get_int('SHORT', minval=0, maxval=1):
            self.motion_queuing.set_step_gen_window(*self.short_window)
        else:
            self.motion_queuing.set_step_gen_window()
        gcmd.respond_info("Step window: %.3f to %.3f seconds"
                          % self.motion_queuing.get_step_gen_window())
    def get_status(self, eventtime):
        res = dict(self.last)
        res['active'] = self.is_active
        res['step_window'] = self.motion_queuing.get_step_gen_window()[1]
        return res

def load_config(config):
    return QuickStop(config)
