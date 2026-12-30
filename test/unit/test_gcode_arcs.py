#!/usr/bin/env python3
# Unit tests for full circles in extras/gcode_arcs.py
#
# G2/G3 with the current position as target is a full circle.  The current
# position is calculated from the machine position and the g-code offset, so
# it often differs from the target in the last digit.  Such a circle was
# silently left out.  The klippy test harness only inspects the exit status,
# therefore the generated moves are checked here.
#
# Run with:  python3 test/unit/test_gcode_arcs.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import math, os, sys, unittest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO_ROOT, 'klippy'))
from extras import gcode_arcs

class StubCommand:
    def __init__(self, params):
        self.params = params
    def get_float(self, name, default=None):
        return float(self.params.get(name, default)) \
            if self.params.get(name, default) is not None else None
    def get_command_parameters(self):
        return self.params
    def error(self, msg):
        return Exception(msg)

class StubGCode:
    def register_command(self, name, handler, *args, **kwargs):
        pass
    def create_gcode_command(self, command, commandline, params):
        return StubCommand(params)

# The arithmetic of GCodeMove: last_position includes the offset
class StubGCodeMove:
    axis_map = {'X': 0, 'Y': 1, 'Z': 2, 'E': 3}
    def __init__(self, offset):
        self.base = list(offset) + [0.]
        self.last = list(self.base)
        self.points = []
    def get_status(self, eventtime=None):
        return {'absolute_coordinates': True, 'absolute_extrude': True,
                'gcode_position': [l - b for l, b in zip(self.last,
                                                         self.base)]}
    def cmd_G1(self, gcmd):
        for axis, i in self.axis_map.items():
            if axis in gcmd.params:
                self.last[i] = float(gcmd.params[axis]) + self.base[i]
        self.points.append(self.get_status()['gcode_position'])

class StubConfig:
    def __init__(self, gcode_move):
        self.objects = {'gcode': StubGCode(), 'gcode_move': gcode_move}
    def get_printer(self):
        return self
    def lookup_object(self, name):
        return self.objects[name]
    def load_object(self, config, name):
        return self.objects[name]
    def getfloat(self, name, default, **kwargs):
        return default

# Drive one arc.  Returns the travelled angle (counterclockwise is positive),
# the length and the last position.
def drive(cmd, start, end, center, offset=(0., 0., 0.), z=None):
    gcode_move = StubGCodeMove(offset)
    arcs = gcode_arcs.ArcSupport(StubConfig(gcode_move))
    gcode_move.cmd_G1(StubCommand({'X': start[0], 'Y': start[1], 'Z': 0.}))
    params = {'X': end[0], 'Y': end[1],
              'I': center[0] - start[0], 'J': center[1] - start[1]}
    if z is not None:
        params['Z'] = z
    getattr(arcs, 'cmd_' + cmd)(StubCommand(params))
    pts = gcode_move.points
    angle = 0.
    for a, b in zip(pts, pts[1:]):
        d = (math.atan2(b[1] - center[1], b[0] - center[0])
             - math.atan2(a[1] - center[1], a[0] - center[0]))
        angle += (d + math.pi) % (2. * math.pi) - math.pi
    length = sum([math.dist(a[:3], b[:3]) for a, b in zip(pts, pts[1:])])
    return angle, length, pts[-1]

class TestFullCircle(unittest.TestCase):
    def test_every_start_with_offset(self):
        # Exact comparison left out many of these circles
        offset = (159.76999999999998, 467.5, 59.91749999998787)
        for i in range(500):
            x, y = round(190.23 + i * .137, 3), round(332.5 - i * .211, 3)
            for cmd, turn in (('G2', -2. * math.pi), ('G3', 2. * math.pi)):
                angle, length, end = drive(cmd, (x, y), (x, y), (x + 5., y),
                                           offset)
                self.assertAlmostEqual(angle, turn, 6, (cmd, x, y))
                self.assertAlmostEqual(length, 10. * math.pi, delta=.1)
                self.assertAlmostEqual(end[0], x, 9)
                self.assertAlmostEqual(end[1], y, 9)
    def test_without_offset(self):
        self.assertAlmostEqual(
            drive('G2', (10., 0.), (10., 0.), (0., 0.))[0], -2. * math.pi)
        self.assertAlmostEqual(
            drive('G3', (10., 0.), (10., 0.), (0., 0.))[0], 2. * math.pi)
    def test_helix(self):
        angle, length, end = drive('G2', (30.1, 20.2), (30.1, 20.2),
                                   (25.1, 20.2), (159.77, 467.5, 60.), -1.)
        self.assertAlmostEqual(angle, -2. * math.pi, 6)
        self.assertAlmostEqual(end[2], -1., 9)

class TestPartialArc(unittest.TestCase):
    def test_quarter_and_three_quarters(self):
        start, end, center = (10., 0.), (0., 10.), (0., 0.)
        self.assertAlmostEqual(drive('G3', start, end, center)[0],
                               .5 * math.pi)
        self.assertAlmostEqual(drive('G2', start, end, center)[0],
                               -1.5 * math.pi)
    def test_short_arc_stays_short(self):
        # The smallest distance that programs contain
        for d in (.0001, .001, .01):
            angle, length, end = drive('G3', (10., 0.), (10., d), (0., 0.),
                                       (159.77, 467.5, 60.))
            self.assertLess(length, 2. * d)

if __name__ == '__main__':
    unittest.main()
