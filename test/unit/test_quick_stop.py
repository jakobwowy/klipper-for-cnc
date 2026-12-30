#!/usr/bin/env python3
# Unit tests for extras/quick_stop.py and the abort support in gcode.py
#
# The klippy test harness has no way to send a webhook request while a program
# runs, so the braking math and the abort rules are tested here directly.  The
# plans come from the real look-ahead queue.
#
# Run with:  python3 test/unit/test_quick_stop.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import collections, math, os, random, sys, unittest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO_ROOT, 'klippy'))

import gcode, toolhead
from extras import output_pin, pwm_tool, quick_stop


class StubToolhead:
    max_velocity = 300.
    max_accel = 100.
    junction_deviation = 5.**2 * (math.sqrt(2.) - 1.) / 100.
    mcr_pseudo_accel = 50.
    extra_axes = []


def make_plan(points, speed, start_time=10.):
    th = StubToolhead()
    queue = toolhead.LookAheadQueue()
    for p1, p2 in zip(points, points[1:]):
        queue.add_move(toolhead.Move(th, p1, p2, speed))
    planned = []
    for move in queue.flush():
        planned.append((start_time, move))
        start_time += move.accel_t + move.cruise_t + move.decel_t
    return planned, start_time

def random_points(rnd, count):
    pos = [0., 0., 0.]
    points = [tuple(pos)]
    for i in range(count):
        pos = [p + rnd.uniform(-6., 6.) for p in pos]
        points.append(tuple(pos))
    return points

def plan_length_at(planned, t):
    done = 0.
    for start_time, move in planned:
        dist, v = quick_stop._state_in_move(move, t - start_time)
        if t <= quick_stop._move_end_time(start_time, move):
            return done + max(0., dist), v
        done += move.move_d
    return done, 0.

# Highest planned velocity at a given length of the path
def plan_velocity_at(planned, length):
    for start_time, m in planned:
        if length <= m.move_d + 1e-9:
            end_v = m.cruise_v - m.accel * m.decel_t
            return math.sqrt(max(0., min(
                m.start_v**2 + 2. * m.accel * length,
                m.cruise_v**2,
                end_v**2 + 2. * m.accel * max(0., m.move_d - length))))
        length -= m.move_d
    return 0.


class PlanBrakeTest(unittest.TestCase):
    def check(self, planned, end_time, stop_at, accel):
        start_v, segments = quick_stop.plan_brake(planned, stop_at,
                                                  lambda move: accel)
        length, plan_v = plan_length_at(planned, stop_at)
        self.assertAlmostEqual(start_v, plan_v, places=6)
        pos = quick_stop.position_at(planned, stop_at, (0., 0., 0.))
        v = start_v
        dist = 0.
        for seg in segments:
            # Position and velocity continue without a jump
            for a, b in zip(seg.start_pos, pos):
                self.assertAlmostEqual(a, b, places=6)
            self.assertAlmostEqual(seg.start_v, v, places=6)
            # Never faster than planned, thus also not in corners
            self.assertLessEqual(
                v, plan_velocity_at(planned, length + dist) + 1e-5)
            seg_dist = (v - .5 * seg.accel * seg.decel_t) * seg.decel_t
            self.assertAlmostEqual(seg_dist,
                                   math.dist(seg.start_pos, seg.end_pos),
                                   places=6)
            dist += seg_dist
            v -= seg.accel * seg.decel_t
            pos = seg.end_pos
        self.assertAlmostEqual(v, 0., places=3)
        self.assertLessEqual(dist, start_v**2 / (2. * accel) + 1e-6)
        return dist
    def test_random_paths(self):
        rnd = random.Random(1)
        moving = 0
        for i in range(400):
            planned, end_time = make_plan(random_points(rnd, 12),
                                          rnd.uniform(5., 60.))
            stop_at = rnd.uniform(10., end_time)
            dist = self.check(planned, end_time, stop_at,
                              rnd.choice([100., 250., 500.]))
            moving += dist > .01
        self.assertGreater(moving, 300)
    def test_straight_line(self):
        planned, end_time = make_plan([(0., 0., 0.), (400., 0., 0.)], 33.333)
        dist = self.check(planned, end_time, 15., 500.)
        self.assertAlmostEqual(dist, 33.333**2 / 1000., places=6)
    def test_never_slower_than_planned_deceleration(self):
        # A low limit must not make the tool overrun a planned stop
        planned, end_time = make_plan([(0., 0., 0.), (50., 0., 0.)], 33.)
        start_v, segments = quick_stop.plan_brake(planned, end_time - .2,
                                                  lambda move: 1.)
        self.assertLessEqual(segments[-1].end_pos[0], 50. + 1e-9)
        self.assertEqual(segments[-1].accel, 100.)
    def test_not_moving(self):
        planned, end_time = make_plan([(1., 2., 3.), (50., 0., 0.)], 33.)
        self.assertEqual(quick_stop.plan_brake(planned, 5., lambda m: 500.),
                         (0., []))
        self.assertEqual(quick_stop.position_at(planned, 5., (9., 9., 9.)),
                         [1., 2., 3.])
        # Finished moves do not count: homing may have set a new position
        self.assertEqual(
            quick_stop.position_at(planned, end_time + 1., (9., 9., 9.)),
            [9., 9., 9.])
        self.assertEqual(
            quick_stop.plan_brake(planned, end_time + 1., lambda m: 500.),
            (0., []))
        self.assertEqual(quick_stop.position_at([], 5., (9., 9., 9.)),
                         [9., 9., 9.])


class RestOfPlanTest(unittest.TestCase):
    # The part driven plus the rest must be the planned path, exactly once
    def check(self, planned, end_time, stop_at, accel):
        v, segments = quick_stop.plan_brake(planned, stop_at, lambda m: accel)
        rest = quick_stop.rest_of_plan(planned, stop_at, segments)
        done, _v = plan_length_at(planned, stop_at)
        done += sum([s.end_dist for s in segments])
        done -= sum([math.dist(s.start_pos, s.move.start_pos)
                     for s in segments])
        total = sum([m.move_d for t, m in planned])
        missing = sum([math.dist(p, m.end_pos) for p, m in rest])
        self.assertAlmostEqual(done + missing, total, places=5)
        if not rest:
            return
        if segments:
            self.assertLess(math.dist(rest[0][0], segments[-1].end_pos), 1e-5)
        for (p1, m1), (p2, m2) in zip(rest, rest[1:]):
            self.assertLess(math.dist(m1.end_pos, p2), 1e-9)
        self.assertEqual(rest[-1][1].end_pos, planned[-1][1].end_pos)
    def test_random_paths(self):
        rnd = random.Random(7)
        for i in range(300):
            planned, end_time = make_plan(random_points(rnd, 25), 40.)
            self.check(planned, end_time, rnd.uniform(10., end_time),
                       rnd.choice([100., 300., 2000.]))
    def test_before_and_after_the_motion(self):
        planned, end_time = make_plan([(0., 0., 0.), (10., 0., 0.)], 40.)
        self.check(planned, end_time, 9., 300.)
        self.assertEqual(
            quick_stop.rest_of_plan(planned, end_time + 1., []), [])


class SpindleChangeTest(unittest.TestCase):
    def test_changes_are_found_by_time(self):
        class Pin:
            def set_pwm(self, print_time, value):
                pass
        pin = pwm_tool.PrinterOutputPin.__new__(pwm_tool.PrinterOutputPin)
        pin.mcu_pin = Pin()
        pin.last_value = pin.last_print_time = 0.
        pin.change_times = collections.deque()
        pin._set_pin(5., .5)
        pin._set_pin(6., .5)
        pin._set_pin(8., .7)
        self.assertTrue(pin.has_change_in(4., 5.))
        self.assertFalse(pin.has_change_in(5., 7.))
        self.assertTrue(pin.has_change_in(5., 9.))


class LiftTest(unittest.TestCase):
    def lift(self, z, off_lift=5.):
        # Returns the queued Z targets and at which one the spindle goes off
        targets = []
        off = []
        class Lookahead:
            timing_callbacks = property(lambda self: self)
            def get_last(self):
                return self if targets else None
            def append(self, cb):
                off.append(targets[-1])
        class Kin:
            max_z_accel = max_z_velocity = 10.
            def get_status(self, eventtime):
                return {'homed_axes': 'xyz', 'axis_maximum': (0., 0., 75.)}
        class Toolhead:
            max_accel = print_time = 10.
            lookahead = Lookahead()
            commanded_pos = [1., 2., z]
            def get_kinematics(self):
                return kin
            def move(self, pos, speed):
                if abs(pos[2] - self.commanded_pos[2]) >= .000000001:
                    targets.append(pos[2])
                self.commanded_pos = list(pos)
        kin = Kin()
        qs = quick_stop.QuickStop.__new__(quick_stop.QuickStop)
        qs.toolhead = Toolhead()
        qs.reactor = StubReactor()
        qs.lift_position = qs.lift_accel = qs.lift_speed = None
        qs.spindle_off_lift = off_lift
        qs._spindle_off = lambda print_time: off.append('now')
        qs._queue_lift()
        return targets, off
    def test_lift(self):
        self.assertEqual(self.lift(50.), ([55., 74.99], [55.]))
        self.assertEqual(self.lift(73.), ([74.99], [74.99]))
        self.assertEqual(self.lift(50., off_lift=0.), ([74.99], ['now']))
    def test_already_up(self):
        for z in (75., 74.99, 74.99 - 1.3e-14, 74.99 - 1e-7):
            self.assertEqual(self.lift(z), ([], ['now']))


class StubMutex:
    def __enter__(self):
        pass
    def __exit__(self, *args):
        pass


class StubReactor:
    def __init__(self):
        self.on_pause = None
    def mutex(self):
        return StubMutex()
    def monotonic(self):
        return 0.
    def pause(self, waketime):
        self.on_pause()


class StubPrinter:
    config_error = Exception
    def __init__(self):
        self.reactor = StubReactor()
        self.events = []
    def get_start_args(self):
        return {}
    def get_reactor(self):
        return self.reactor
    def register_event_handler(self, name, cb):
        pass
    def send_event(self, name, *args):
        self.events.append(name)


class AbortTest(unittest.TestCase):
    def setUp(self):
        self.printer = StubPrinter()
        self.gcode = gcode.GCodeDispatch(self.printer)
        self.output = []
        self.ran = []
        self.gcode.register_output_handler(self.output.append)
        self.gcode._handle_ready()
        self.output.clear()
        self.gcode.register_command('ABORT', self.cmd_ABORT)
        self.gcode.register_command('NEXT', lambda g: self.ran.append('NEXT'))
        self.gcode.register_command(
            'OUTER', lambda g: self.gcode.run_script_from_command(
                "ABORT\nNEXT"))
    def cmd_ABORT(self, gcmd):
        self.gcode.abort_commands("test")
    def test_rest_of_macro_and_script_is_dropped(self):
        with self.assertRaises(self.gcode.aborted_error):
            self.gcode.run_script("OUTER\nNEXT", can_abort=True)
        self.assertEqual(self.ran, [])
        # Not reported as an error
        self.assertEqual(self.output, [])
        self.assertEqual(self.printer.events, [])
        self.gcode.clear_abort()
        self.gcode.run_script("NEXT")
        self.assertEqual(self.ran, ['NEXT'])
    def test_waiting_script_is_dropped(self):
        self.gcode.abort_commands("test")
        with self.assertRaises(self.gcode.aborted_error):
            self.gcode.run_script("NEXT", can_abort=True)
        self.assertEqual(self.ran, [])
    def test_other_scripts_run_afterwards(self):
        self.gcode.abort_commands("test")
        self.printer.reactor.on_pause = self.gcode.clear_abort
        self.gcode.run_script("NEXT")
        self.assertEqual(self.ran, ['NEXT'])


class ReplaceRequestsTest(unittest.TestCase):
    def test_later_requests_are_dropped(self):
        # A program may have queued "spindle on" for many seconds later
        rq = output_pin.GCodeRequestQueue.__new__(output_pin.GCodeRequestQueue)
        noted = []
        class MQ:
            def note_mcu_movequeue_activity(self, pt, is_step_gen):
                noted.append(pt)
        rq.motion_queuing = MQ()
        rq.rqueue = [(1., 1.), (9., 1.), (15., 0.)]
        rq.replace_requests(5., 0.)
        self.assertEqual(rq.rqueue, [(1., 1.), (5., 0.)])
        self.assertEqual(noted, [5.])


if __name__ == '__main__':
    unittest.main()
