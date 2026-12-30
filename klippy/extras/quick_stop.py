# Stop a running program quickly, lift the tool and switch the spindle off
#
# Copyright (C) 2026  Jakob Wowy
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import collections, logging, math, re
import chelper, mcu

# How long finished moves are kept to look up the position at the request
HISTORY_TIME = 2.
TIME_EPSILON = 1e-6
# Z counts as lifted when less than this is missing
MIN_LIFT = .001
# Permitted distance to the place at which a program goes on
RESUME_TOLERANCE = .05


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
        self.move = move
        self.end_dist = start_dist + dist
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

# A move to be made later.  The limits are those that were valid when the
# program asked for it.
class PendingMove:
    def __init__(self, end_pos, speed, accel, junction_deviation):
        self.end_pos = list(end_pos)
        self.speed = speed
        self.accel = accel
        self.junction_deviation = junction_deviation

# Return the motion that is missing after a stop by plan_brake() as a list of
# (start_pos, move).  The first start_pos is where the stop ended.
def rest_of_plan(planned, print_time, segments):
    if segments:
        stop_move, dist = segments[-1].move, segments[-1].end_dist
        idx = [m for t, m in planned].index(stop_move)
    else:
        unfinished = [i for i, p in enumerate(planned)
                      if _move_end_time(*p) > print_time]
        if not unfinished:
            return []
        idx = unfinished[0]
        start_time, stop_move = planned[idx]
        dist, v = _state_in_move(stop_move, print_time - start_time)
    rest = [(m.start_pos, m) for t, m in planned[idx+1:]]
    if stop_move.move_d - dist > TIME_EPSILON:
        rest.insert(0, (_move_pos(stop_move, dist), stop_move))
    return rest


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
        self.can_resume = config.getboolean('resume', False)
        self.pause_state_name = config.get('pause_state_name', 'PAUSE_state')
        gcode_macro = self.printer.load_object(config, 'gcode_macro')
        self.finish_gcode = gcode_macro.load_template(
            config, 'finish_gcode', '')
        # State
        self.toolhead = None
        self.spindle_pins = []
        self.planned = collections.deque()
        self.is_active = self.is_own_move = False
        self.last = {'mode': None, 'request_position': None,
                     'stop_position': None, 'program': None,
                     'during_pause': False, 'resume_position': None}
        # Going on after a ramp: the moves that are missing, the file they
        # belong to and the g-code state after them
        self.rest = None
        self.captured = []
        self.is_replay = False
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
        self.gcode.register_command(
            'QUICK_STOP_CONTINUE', self.cmd_QUICK_STOP_CONTINUE,
            desc=self.cmd_QUICK_STOP_CONTINUE_help)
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
        self.rest = None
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
        move.is_program = self.is_replay or (
            self._is_cmd_from_sd() and not self._is_pausing())
    def _est_print_time(self):
        return self.toolhead.mcu.estimated_print_time(self.reactor.monotonic())
    # State of the program
    def _is_cmd_from_sd(self):
        sdcard = self.printer.lookup_object('virtual_sdcard', None)
        return sdcard is not None and sdcard.is_cmd_from_sd()
    def _is_pausing(self):
        macro = self.printer.lookup_object('gcode_macro PAUSE', None)
        return macro is not None and macro.in_script
    def _get_line_handler(self, line):
        # Name of the function that executes the line.  It is not the usual
        # one if a macro replaced the command.
        m = re.match(r'\s*(?:N\d+\s*)?([A-Z]\d+)(?![0-9.])', line.upper())
        if m is None:
            return None
        handler = self.gcode.gcode_handlers.get(m.group(1))
        return getattr(handler, '__name__', None)
    def _is_motion_line(self, line):
        # A line that only queues moves can be completed without making them
        return self._get_line_handler(line) in ('cmd_G1', 'cmd_G2', 'cmd_G3')
    def _is_wait_line(self, line):
        # A line that only waits can be executed a second time
        return self._get_line_handler(line) in ('cmd_G4', 'cmd_M400')
    def _check_program(self):
        # What becomes of the program: None (it ends), 'line' (goes on after
        # the line that runs), 'pause' (PAUSE was at work already) or 'kept'
        # (it is paused and remains so)
        sdcard = self.printer.lookup_object('virtual_sdcard', None)
        pause_resume = self.printer.lookup_object('pause_resume', None)
        if (not self.can_resume or sdcard is None or pause_resume is None
            or sdcard.current_file is None):
            return None
        if self.is_replay:
            return 'line'
        if not sdcard.is_active():
            return 'kept' if pause_resume.sd_paused else None
        if self._is_pausing():
            if self.pause_state_name in self._gcode_move().saved_states:
                return 'pause'
            return None
        if sdcard.is_cmd_from_sd():
            line = sdcard.get_current_line()
            if self._is_motion_line(line) or self._is_wait_line(line):
                return 'line'
            return None
        if self.gcode.get_mutex().test():
            # Some other command is running
            return None
        return 'line'
    def _gcode_move(self):
        return self.printer.lookup_object('gcode_move')
    def _get_rest(self):
        # The file may have been closed in the meantime
        rest = self.rest
        if rest is not None:
            sdcard = self.printer.lookup_object('virtual_sdcard')
            if sdcard.current_file is not rest['file']:
                self.rest = rest = None
        return rest
    def _changes_spindle(self, rest, restart_time, end_time):
        # The program switched the spindle for a time after the stop
        return bool([1 for start_pos, m in rest if m.timing_callbacks]
                    or [1 for pin in self.spindle_pins
                        if pin.has_change_in(restart_time, end_time)])
    def _store_rest(self, program, planned, restart_time, segments, end_pos):
        # Called right after the stop was queued.  Returns the new 'program'.
        rest = rest_of_plan(planned, restart_time, segments)
        stopped_in_program = bool(rest) and rest[0][1].is_program
        end_time = max([restart_time] + [_move_end_time(t, m)
                                         for t, m in planned if m.is_program])
        rest = [(s, m) for s, m in rest if m.is_program]
        if program == 'pause':
            if rest and self._changes_spindle(rest, restart_time, end_time):
                return None
            state = self._gcode_move().saved_states[self.pause_state_name]
            end_pos = state['last_position']
        else:
            if self._changes_spindle(rest, restart_time,
                                     self.reactor.NEVER):
                return None
            state = None
        start_pos = end_pos
        if rest:
            start_pos = rest[0][0]
        elif stopped_in_program:
            start_pos = self.toolhead.commanded_pos
        sdcard = self.printer.lookup_object('virtual_sdcard')
        self.captured = []
        file_position = None
        if sdcard.is_cmd_from_sd():
            if program == 'pause':
                # A pause called by the file itself is over
                file_position = sdcard.get_file_position()
            elif self._is_wait_line(sdcard.get_current_line()):
                file_position = sdcard.file_position
        self.rest = {
            'file': sdcard.current_file, 'state': state,
            'start_pos': list(start_pos),
            'moves': [PendingMove(m.end_pos, math.sqrt(m.max_cruise_v2),
                                  m.accel if m.is_kinematic_move else None,
                                  m.junction_deviation)
                      for s, m in rest],
            'file_position': file_position}
        if program == 'line':
            self.toolhead.set_move_capture(self._capture_move)
        return program
    def _capture_move(self, newpos, speed):
        if self.is_own_move:
            return False
        th = self.toolhead
        self.captured.append(PendingMove(newpos, speed, th.max_accel,
                                         th.junction_deviation))
        return True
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
                     'stop_position': None, 'program': 'ended',
                     'during_pause': False, 'resume_position': None}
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
    def _complete(self, clear_reference, program=None):
        if program != 'line':
            self._gcode_move().reset_last_position()
        self.last['program'] = {
            None: 'ended', 'kept': 'still_paused'}.get(program, 'paused')
        self.last['during_pause'] = program == 'pause'
        rest = self._get_rest()
        if program in ('line', 'pause'):
            self.last['resume_position'] = rest['start_pos'][:3]
        self.reactor.register_callback(
            lambda eventtime: self._finish(clear_reference, program))
    def _finish(self, clear_reference, program):
        # Runs once the stopped commands have returned
        try:
            with self.gcode.get_mutex():
                self.toolhead.set_move_capture(None)
                self.gcode.clear_abort()
                if (program is None
                    or program != 'kept' and not self._pause_program()):
                    self._cancel_program()
                self.toolhead.wait_moves()
                self._gcode_move().reset_last_position()
                if clear_reference:
                    self.toolhead.clear_homing_state("xyz")
                self.gcode.run_script_from_command(self.finish_gcode.render())
        except self.gcode.error as e:
            logging.exception("quick_stop finish_gcode")
            self.gcode.respond_raw("!! quick_stop: %s" % (e,))
        finally:
            self.is_active = False
    def _cancel_program(self):
        self.rest = None
        self.last['program'] = 'ended'
        self.last['during_pause'] = False
        self.last['resume_position'] = None
        self.motion_queuing.set_step_gen_window()
        sdcard = self.printer.lookup_object('virtual_sdcard', None)
        if sdcard is not None:
            sdcard.do_cancel()
        pause_resume = self.printer.lookup_object('pause_resume', None)
        if pause_resume is not None:
            pause_resume.clear_pause()
    def _pause_program(self):
        # The line that was running has returned.  Returns false if the
        # program did not get to a state from which it can go on.
        sdcard = self.printer.lookup_object('virtual_sdcard')
        sdcard.do_pause()
        rest = self._get_rest()
        if rest is None or sdcard.is_active():
            return False
        rest['moves'].extend(self.captured)
        self.captured = []
        if rest['state'] is None:
            rest['state'] = self._gcode_move().get_gcode_state()
        if rest['file_position'] is not None:
            sdcard.file_position = rest['file_position']
        self.printer.lookup_object('pause_resume').note_sd_paused()
        return True
    def _fail(self):
        # Never leave the machine moving after a stop was requested
        logging.exception("quick_stop")
        self.printer.invoke_shutdown("Internal error in quick_stop")
    # Stop with a ramp, keeps the reference
    def _handle_ramp(self, web_request):
        program = self._check_program()
        res = self._begin('ramp')
        if res is not None:
            web_request.send(res)
            return
        try:
            if self.motion_queuing.check_drip_timing() is not None:
                # Homing and probing moves end on their own trigger
                if program != 'kept':
                    program = None
                self._complete(False, program)
                web_request.send({'result': 'after_probe',
                                  'program': self.last['program']})
                return
            with self.reactor.assert_no_pause():
                est_print_time = self._est_print_time()
                program_end_pos = list(self.toolhead.commanded_pos)
                planned, restart_time = self._discard_plan()
                v, segments = plan_brake(planned, restart_time,
                                         self._calc_brake_accel)
                stop_time = self._queue_brake(segments, restart_time)
                self.last['stop_position'] = self.toolhead.commanded_pos[:3]
                if program in ('line', 'pause'):
                    program = self._store_rest(program, planned, restart_time,
                                               segments, program_end_pos)
                self._queue_lift()
                self.toolhead.finish_restart()
        except Exception:
            self._fail()
            raise
        self._complete(False, program)
        web_request.send({
            'result': 'stopping', 'velocity': v,
            'program': self.last['program'],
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
    # Going on with the program
    cmd_QUICK_STOP_CONTINUE_help = "Make the moves a quick stop left out"
    def cmd_QUICK_STOP_CONTINUE(self, gcmd):
        rest = self._get_rest()
        if rest is None:
            raise gcmd.error("quick_stop: no program to go on with")
        th = self.toolhead
        gcode_move = self._gcode_move()
        state = rest['state']
        # The offsets may have been changed since (eg, by a new tool)
        shift = [n - o for n, o in zip(gcode_move.homing_position,
                                       state['homing_position'])]
        th.get_last_move_time()
        pos = th.get_position()
        start_pos = [p + s for p, s in zip(rest['start_pos'], shift)]
        if math.dist(pos[:3], start_pos[:3]) > RESUME_TOLERANCE:
            raise gcmd.error(
                "quick_stop: the program goes on at X%.3f Y%.3f Z%.3f"
                " - move there first" % tuple(start_pos[:3]))
        # From here on a further stop collects the moves anew
        self.rest = None
        prev_pos = rest['start_pos']
        old_limits = th.max_accel, th.junction_deviation
        self.is_replay = True
        try:
            for pm in rest['moves']:
                for i, (o, n) in enumerate(zip(prev_pos, pm.end_pos)):
                    # Other axes stay where they are unless they take part
                    if i < 3 or n != o:
                        pos[i] = n + shift[i]
                prev_pos = pm.end_pos
                if pm.accel is not None:
                    th.max_accel = pm.accel
                th.junction_deviation = pm.junction_deviation
                th.move(pos, pm.speed)
        except self.gcode.aborted_error as e:
            raise
        except self.gcode.error as e:
            self._cancel_program()
            self._spindle_off(th.get_last_move_time())
            raise
        finally:
            self.is_replay = False
            th.max_accel, th.junction_deviation = old_limits
        # Same state as after the last line of the program.  The toolhead is
        # not there if the program was stopped again.
        gcode_move.absolute_coord = state['absolute_coord']
        gcode_move.allow_absolute_extrude = state['allow_absolute_extrude']
        gcode_move.base_position = [
            p + s for p, s in zip(state['base_position'], shift)]
        gcode_move.last_position = list(pos)
        gcode_move.speed = state['speed']
        gcode_move.speed_factor = state['speed_factor']
        gcode_move.extrude_factor = state['extrude_factor']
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
        res['can_continue'] = self._get_rest() is not None
        res['step_window'] = self.motion_queuing.get_step_gen_window()[1]
        return res

def load_config(config):
    return QuickStop(config)
