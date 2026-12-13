#!/usr/bin/env python3
# Unit tests for extras/probe_G38.py and extras/probe_G38_multi.py
#
# The klippy test harness only inspects the exit status of a klippy run and
# always feeds the printer with a pre-recorded g-code file, so it cannot
# assert which object owns the plain G38 commands, cannot observe the probe
# selection rules and can never reach _check_no_movement (debuginput is always
# set for file input).  The classes are instantiated here directly against
# stubs instead, which is what makes the rules below testable at all.
#
# Run with:  python3 test/unit/test_probe_g38.py
#
# This file may be distributed under the terms of the GNU GPLv3 license.
import os, sys, unittest

REPO_ROOT = os.path.dirname(os.path.dirname(os.path.dirname(
    os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(REPO_ROOT, 'klippy'))

from extras.probe_G38 import ProbeG38
import extras.probe_G38 as probe_G38_module
from extras.probe_G38_multi import ProbeG38Multi

PLAIN_COMMANDS = ("G38.2", "G38.3", "G38.4", "G38.5", "QUERY_PROBE")


class StubConfigError(Exception):
    pass


class StubGCode:
    """Command registry with the duplicate rules of gcode.GCode."""
    def __init__(self):
        self.ready_gcode_handlers = {}
        self.mux_commands = {}
    def register_command(self, cmd, func, when_not_ready=False, desc=None):
        if cmd in self.ready_gcode_handlers:
            raise StubConfigError("gcode command %s already registered" % cmd)
        self.ready_gcode_handlers[cmd] = func
    def register_mux_command(self, cmd, key, value, func, desc=None):
        key, values = self.mux_commands.setdefault(cmd, (key, {}))
        if value in values:
            raise StubConfigError("mux command %s %s already registered"
                                  % (cmd, value))
        values[value] = func
        if cmd not in self.ready_gcode_handlers:
            self.register_command(cmd, lambda gcmd: None, desc=desc)
    def owner(self, cmd):
        return getattr(self.ready_gcode_handlers[cmd], '__self__', None)


class StubPins:
    def setup_pin(self, pin_type, pin_desc):
        return StubEndstop(pin_desc)


class StubEndstop:
    def __init__(self, desc):
        self.desc = desc
    def register_endstop(self, endstop, name):
        pass


class StubQueryEndstops:
    def __init__(self):
        self.endstops = []
    def register_endstop(self, endstop, name):
        self.endstops.append((endstop, name))


class StubExtruder:
    def __init__(self, name):
        self.name = name
    def get_name(self):
        return self.name


class StubToolhead:
    def __init__(self, extruder_name):
        self.extruder = StubExtruder(extruder_name)
    def get_extruder(self):
        return self.extruder


class StubPrinter:
    def __init__(self):
        self.objects = {'gcode': StubGCode(), 'pins': StubPins(),
                        'query_endstops': StubQueryEndstops(),
                        'toolhead': StubToolhead('')}
        self.handlers = {}
        self.start_args = {}
    def lookup_object(self, name):
        return self.objects[name]
    def load_object(self, config, name):
        return self.objects[name]
    def lookup_objects(self, module=None):
        return [(name, obj) for name, obj in self.objects.items()
                if obj.__class__.__module__.endswith(module)]
    def register_event_handler(self, event, callback):
        self.handlers.setdefault(event, []).append(callback)
    def send_event(self, event, *args):
        for callback in self.handlers.get(event, []):
            callback(*args)
    def get_start_args(self):
        return self.start_args
    def config_error(self, msg):
        raise StubConfigError(msg)


class StubConfig:
    def __init__(self, printer, name, pin='^PJ2'):
        self.printer = printer
        self.name = name
        self.values = {'pin': pin, 'recovery_time': 0.4}
    def get_printer(self):
        return self.printer
    def get_name(self):
        return self.name
    def get(self, name, default=None):
        return self.values.get(name, default)
    def getfloat(self, name, default=None, minval=None, **kwargs):
        return self.values.get(name, default)
    def error(self, msg):
        raise StubConfigError(msg)


def load_sections(printer, section_names):
    """Instantiate probe sections in config file order."""
    loaded = {}
    for section in section_names:
        if section == 'probe_G38':
            obj = ProbeG38(StubConfig(printer, section))
        else:
            name = section.split(None, 1)[1]
            obj = ProbeG38Multi(StubConfig(printer, section))
            printer.objects[section] = obj
        loaded[section] = obj
    return loaded


class TestPlainCommandOwnership(unittest.TestCase):
    def check_ownership(self, sections, expected):
        printer = StubPrinter()
        loaded = load_sections(printer, sections)
        gcode = printer.lookup_object('gcode')
        # The plain commands are only claimed once every section is loaded.
        printer.send_event('klippy:connect')
        for cmd in PLAIN_COMMANDS:
            self.assertIs(gcode.owner(cmd), loaded[expected], cmd)
        return gcode

    def test_plain_section_first(self):
        self.check_ownership(['probe_G38', 'probe_G38_multi left',
                              'probe_G38_multi right'], 'probe_G38')

    def test_plain_section_last(self):
        # Regression: listing [probe_G38_multi] before [probe_G38] used to
        # raise "gcode command G38.2 already registered" at config load.
        self.check_ownership(['probe_G38_multi left',
                              'probe_G38_multi right', 'probe_G38'],
                             'probe_G38')

    def test_multi_fallback_without_plain_section(self):
        # Without a [probe_G38] section the first multi probe still owns the
        # plain commands, so a bare QUERY_PROBE keeps working.
        gcode = self.check_ownership(['probe_G38_multi left',
                                      'probe_G38_multi right'],
                                     'probe_G38_multi left')
        for cmd in ('SET_PROBE_G38', 'QUERY_PROBE_MUX', 'MULTIPROBE_TOWARD'):
            self.assertIn(cmd, gcode.ready_gcode_handlers)

    def test_mux_commands_survive_plain_section(self):
        printer = StubPrinter()
        load_sections(printer, ['probe_G38', 'probe_G38_multi left'])
        gcode = printer.lookup_object('gcode')
        values = gcode.mux_commands['SET_PROBE_G38'][1]
        self.assertEqual(list(values), ['left'])


class TestProbeSelection(unittest.TestCase):
    class FakeMulti:
        _all_probes = ProbeG38Multi._all_probes
        _selected_probe = ProbeG38Multi._selected_probe
        def __init__(self, printer):
            self.printer = printer

    def make(self, probe_names, extruder_name, selected=None):
        printer = StubPrinter()
        printer.objects['toolhead'] = StubToolhead(extruder_name)
        probes = []
        for name in probe_names:
            probe = ProbeG38Multi.__new__(ProbeG38Multi)
            probe.probe_name = name
            probe.selected = name == selected
            printer.objects['probe_G38_multi ' + name] = probe
            probes.append(probe)
        return self.FakeMulti(printer), probes

    def test_extruder_name_wins_over_selection(self):
        multi, probes = self.make(['left', 'right'], 'right', selected='left')
        self.assertIs(multi._selected_probe(), probes[1])

    def test_selection_wins_without_extruder_match(self):
        multi, probes = self.make(['left', 'right'], 'extruder',
                                  selected='right')
        self.assertIs(multi._selected_probe(), probes[1])

    def test_first_probe_is_the_default(self):
        multi, probes = self.make(['left', 'right'], 'extruder')
        self.assertIs(multi._selected_probe(), probes[0])

    def test_unnamed_extruder_falls_through_to_selection(self):
        # Toolheads without a named extruder must not break the fallback.
        multi, probes = self.make(['left', 'right'], '', selected='right')
        self.assertIs(multi._selected_probe(), probes[1])


class StubHomingMove:
    def __init__(self, stepper_positions):
        self.stepper_positions = stepper_positions


class TestCheckNoMovement(unittest.TestCase):
    class FakeProbe:
        _check_no_movement = ProbeG38._check_no_movement
        extra_axis_stepper_names = frozenset()
        def __init__(self, start_args):
            self.printer = StubPrinter()
            self.printer.start_args = start_args

    class StepperPosition:
        def __init__(self, name, moved, endstop_name='probe'):
            self.stepper_name = name
            self.endstop_name = endstop_name
            self.start_pos = 0.
            self.trig_pos = 1. if moved else 0.

    def test_skipped_when_input_is_a_file(self):
        # The harness always runs klippy with -i, so this branch means the
        # "Probe triggered prior to movement" error can never be tested from a
        # .test file.
        probe = self.FakeProbe({'debuginput': '_test_.gcode'})
        hmove = StubHomingMove([self.StepperPosition('stepper_z', False)])
        self.assertIsNone(probe._check_no_movement(hmove, ['z']))

    def test_reports_stepper_that_never_moved(self):
        probe = self.FakeProbe({})
        hmove = StubHomingMove([self.StepperPosition('stepper_z', False)])
        self.assertEqual(probe._check_no_movement(hmove, ['z']), 'probe')

    def test_ignores_moved_steppers_and_other_axes(self):
        probe = self.FakeProbe({})
        hmove = StubHomingMove([self.StepperPosition('stepper_z', True),
                                self.StepperPosition('stepper_x', False)])
        self.assertIsNone(probe._check_no_movement(hmove, ['z']))


class StubGCmd:
    def __init__(self, params, commandline='G38.2'):
        self.params = params
        self.commandline = commandline
    def get_command_parameters(self):
        return self.params
    def get_commandline(self):
        return self.commandline
    def error(self, msg):
        return StubCommandError(msg)


class StubCommandError(Exception):
    pass


class StubGCodeMove:
    def __init__(self, extra_axes=()):
        self.axis_map = {'X': 0, 'Y': 1, 'Z': 2, 'E': 3}
        for i, axis in enumerate(extra_axes):
            self.axis_map[axis] = 4 + i
        self.base_position = [0.] * (4 + len(extra_axes))
        self.absolute_coord = True
        self.speed = 25.
        self.speed_factor = 1. / 60.
        self.resets = 0
    def reset_last_position(self):
        self.resets += 1


class StubMotionToolhead:
    def __init__(self, position):
        self.position = list(position)
        self.limits_enabled = True
        self.dwells = []
    def get_position(self):
        return list(self.position)
    def are_limits_enabled(self):
        return self.limits_enabled
    def dwell(self, delay):
        self.dwells.append(delay)


class TestExtraAxesOption(unittest.TestCase):
    def make(self, value):
        printer = StubPrinter()
        config = StubConfig(printer, 'probe_G38_multi touch')
        if value is not None:
            config.values['extra_axes'] = value
        return ProbeG38Multi(config)

    def test_default_is_empty(self):
        self.assertEqual(self.make(None).extra_axes, [])

    def test_parses_comma_separated_letters(self):
        self.assertEqual(self.make('a, B').extra_axes, ['A', 'B'])

    def test_rejects_kinematic_and_reserved_axes(self):
        for value in ('X', 'z', 'E', 'F', 'N', 'AB', '1'):
            with self.assertRaises(StubConfigError, msg=value):
                self.make(value)

    def test_rejects_duplicates(self):
        with self.assertRaises(StubConfigError):
            self.make('A, a')


class TestGetProbeMove(unittest.TestCase):
    def make(self, extra_axes, gcode_axes=('A', 'B')):
        probe = ProbeG38.__new__(ProbeG38)
        probe.extra_axes = list(extra_axes)
        probe.gcode_move = StubGCodeMove(gcode_axes)
        probe.toolhead = StubMotionToolhead(
            [10., 20., 30., 0.] + [1.] * len(gcode_axes))
        return probe

    def test_default_ignores_extra_axis_words(self):
        # Without extra_axes, the extra axis words are ignored exactly as
        # before this option existed.
        probe = self.make([])
        pos, speed, axes = probe._get_probe_move(
            StubGCmd({'X': '50', 'A': '5'}))
        self.assertEqual(axes, ['x'])
        self.assertEqual(pos, [50., 20., 30., 0., 1., 1.])

    def test_default_rejects_extra_axis_only(self):
        probe = self.make([])
        with self.assertRaises(StubCommandError) as cm:
            probe._get_probe_move(StubGCmd({'A': '5'}))
        self.assertEqual(str(cm.exception),
                         "G38 requires at least one of X, Y, or Z")

    def test_extra_axis_absolute_and_relative(self):
        probe = self.make(['A'])
        pos, speed, axes = probe._get_probe_move(
            StubGCmd({'A': '-5', 'F': '600'}))
        self.assertEqual(axes, ['a'])
        self.assertEqual(pos[4], -5.)
        self.assertAlmostEqual(speed, 10.)
        probe.gcode_move.absolute_coord = False
        pos, speed, axes = probe._get_probe_move(StubGCmd({'A': '-5'}))
        self.assertEqual(pos[4], -4.)

    def test_rejects_mixed_axes(self):
        probe = self.make(['A'])
        with self.assertRaises(StubCommandError):
            probe._get_probe_move(StubGCmd({'X': '5', 'A': '5'}))

    def test_rejects_two_extra_axes(self):
        probe = self.make(['A', 'B'])
        with self.assertRaises(StubCommandError):
            probe._get_probe_move(StubGCmd({'A': '5', 'B': '5'}))

    def test_axis_not_enabled_is_not_probed(self):
        probe = self.make(['A'])
        with self.assertRaises(StubCommandError) as cm:
            probe._get_probe_move(StubGCmd({'B': '5'}))
        self.assertIn('X, Y, Z or A', str(cm.exception))


class StubStepper:
    def __init__(self, name):
        self.name = name
    def get_name(self):
        return self.name


class StubManualStepper:
    def __init__(self, axis='A', can_home=True, homed=True,
                 pos_min=0., pos_max=50.):
        self.axis = axis
        self.can_home = can_home
        self.homed = homed
        self.pos_min = pos_min
        self.pos_max = pos_max
        self.accel = 100.
        self.homing_accel = 0.
        self.steppers = [StubStepper('manual_stepper stepper_a')]
        self.syncs = 0
    def get_axis_gcode_id(self):
        return self.axis
    def get_range(self):
        return self.pos_min, self.pos_max
    def get_steppers(self):
        return self.steppers
    def sync_print_time(self):
        self.syncs += 1


class TestExtraAxisNoMovement(unittest.TestCase):
    StepperPosition = TestCheckNoMovement.StepperPosition

    def make(self):
        probe = ProbeG38.__new__(ProbeG38)
        probe.printer = StubPrinter()
        probe.extra_axis_stepper_names = {'manual_stepper z_slave'}
        return probe

    def test_xyz_probe_ignores_standing_extra_axis_stepper(self):
        # The name contains 'z', so the substring test alone would report a
        # bogus "Probe triggered prior to movement" on a Z probe.
        probe = self.make()
        hmove = StubHomingMove([
            self.StepperPosition('stepper_z', True),
            self.StepperPosition('manual_stepper z_slave', False)])
        self.assertIsNone(probe._check_no_movement(hmove, ['z']))

    def test_extra_axis_matched_by_stepper_name(self):
        probe = self.make()
        mstepper = StubManualStepper()
        still = StubHomingMove([
            self.StepperPosition('stepper_x', False),
            self.StepperPosition('manual_stepper stepper_a', False)])
        self.assertEqual(
            probe._check_extra_axis_no_movement(still, mstepper), 'probe')
        moved = StubHomingMove([
            self.StepperPosition('stepper_x', False),
            self.StepperPosition('manual_stepper stepper_a', True)])
        self.assertIsNone(
            probe._check_extra_axis_no_movement(moved, mstepper))


class RecordingHomingMove:
    """Replaces HomingMove to record the probing move of an extra axis."""
    calls = []
    def __init__(self, printer, endstops, toolhead=None):
        self.endstops = endstops
        self.toolhead = toolhead
        self.stepper_positions = []
    def homing_move(self, movepos, speed, probe_pos=False, triggered=True,
                    check_triggered=True):
        RecordingHomingMove.calls.append(dict(
            toolhead=self.toolhead, movepos=movepos, speed=speed,
            probe_pos=probe_pos, triggered=triggered,
            check_triggered=check_triggered))
        if RecordingHomingMove.fail:
            raise StubCommandError("No trigger on probe after full movement")
        return [movepos[0] / 2., 0., 0.]


class StubResponder:
    def respond_info(self, msg):
        pass


class StubProbePrinter(StubPrinter):
    command_error = StubCommandError
    def is_shutdown(self):
        return False


class TestProbeExtraAxis(unittest.TestCase):
    def setUp(self):
        self.saved = probe_G38_module.HomingMove
        probe_G38_module.HomingMove = RecordingHomingMove
        RecordingHomingMove.calls = []
        RecordingHomingMove.fail = False

    def tearDown(self):
        probe_G38_module.HomingMove = self.saved

    def make(self, mstepper):
        probe = ProbeG38.__new__(ProbeG38)
        probe.printer = StubProbePrinter()
        probe.gcode = StubResponder()
        probe.gcode_move = StubGCodeMove(('A',))
        probe.toolhead = StubMotionToolhead([0., 0., 0., 0., 40.])
        probe.recovery_time = 0.
        probe.mcu_endstop = object()
        probe.endstop_name = 'probe_touch'
        probe.extra_axes = ['A']
        probe.extra_axis_steppers = {'A': mstepper}
        probe.extra_axis_stepper_names = {'manual_stepper stepper_a'}
        return probe

    def probe(self, probe, error_out, trigger_invert, target=10.):
        pos = [0., 0., 0., 0., target]
        return probe._probe_extra_axis(StubGCmd({'A': str(target)}), 'A',
                                       pos, 5., error_out, trigger_invert)

    def test_moves_the_manual_stepper_with_the_probe_endstop(self):
        mstepper = StubManualStepper()
        probe = self.make(mstepper)
        epos = self.probe(probe, True, True)
        call = RecordingHomingMove.calls[0]
        self.assertIs(call['toolhead'], mstepper)
        self.assertEqual(call['movepos'], [10., 0., 0., 0.])
        self.assertTrue(call['probe_pos'])
        self.assertEqual(epos[4], 5.)
        self.assertEqual(mstepper.homing_accel, mstepper.accel)

    def test_g38_variants_map_to_trigger_and_error_flags(self):
        for error_out, trigger_invert in ((True, True), (False, True),
                                          (True, False), (False, False)):
            RecordingHomingMove.calls = []
            self.probe(self.make(StubManualStepper()), error_out,
                       trigger_invert)
            call = RecordingHomingMove.calls[0]
            self.assertEqual(call['check_triggered'], error_out)
            self.assertEqual(call['triggered'], trigger_invert)

    def test_positions_are_resynchronized_even_on_error(self):
        mstepper = StubManualStepper()
        probe = self.make(mstepper)
        RecordingHomingMove.fail = True
        with self.assertRaises(StubCommandError):
            self.probe(probe, True, True)
        self.assertEqual(mstepper.syncs, 1)
        self.assertEqual(probe.gcode_move.resets, 1)

    def test_requires_homing_when_axis_has_an_endstop(self):
        probe = self.make(StubManualStepper(homed=False))
        with self.assertRaises(StubCommandError):
            self.probe(probe, True, True)
        self.assertEqual(RecordingHomingMove.calls, [])

    def test_axis_without_endstop_needs_no_homing(self):
        probe = self.make(StubManualStepper(can_home=False, homed=False))
        self.probe(probe, True, True)
        self.assertEqual(len(RecordingHomingMove.calls), 1)

    def test_rejects_target_out_of_range(self):
        probe = self.make(StubManualStepper())
        with self.assertRaises(StubCommandError):
            self.probe(probe, True, True, target=60.)
        probe.toolhead.limits_enabled = False
        self.probe(probe, True, True, target=60.)
        self.assertEqual(len(RecordingHomingMove.calls), 1)

    def test_rejects_unregistered_axis(self):
        probe = self.make(StubManualStepper(axis=None))
        with self.assertRaises(StubCommandError):
            self.probe(probe, True, True)


if __name__ == '__main__':
    unittest.main(verbosity=2)
