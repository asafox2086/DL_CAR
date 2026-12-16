"""Offline verification of console input logic and the 109 elbow trace.

The trace records register values, not the operator's keystrokes. The input
tests use memory-only events. The trace tests group actual goal transitions
separately and do not infer what caused the transition to position hold.
"""
import ast
from collections import deque
from hashlib import sha256
from itertools import groupby
import json
from pathlib import Path
from statistics import median
from types import SimpleNamespace
import unittest


HERE = Path(__file__).resolve().parent
TRACE = 'arm_trace_20261212T090700729827Z.json'
DIGEST = 'f9b1704b4e746ce30cc01e7f4d156a4dbcbbe3e45e8390b532d5c8d1bf742f4f'


def trace_file():
    local = HERE / 'arm_observations' / TRACE
    if local.is_file():
        return local
    for root in HERE.parents:
        p = root / '小车实验证据' / '109_20261212' / 'joint_check_01' / TRACE
        if p.is_file():
            return p
    raise FileNotFoundError(TRACE)


def load_logic(ns, file, constants=(), classes=()):
    """Extract only the production key maps and pure key-state classes."""
    tree = ast.parse(file.read_bytes(), str(file))
    tree.body = [n for n in tree.body if
                 (isinstance(n, ast.ClassDef) and n.name in classes)
                 or (isinstance(n, ast.Assign) and len(n.targets) == 1
                     and getattr(n.targets[0], 'id', None) in constants)]
    exec(compile(tree, str(file), 'exec'), ns)


class InputReplay(unittest.TestCase):
    def setUp(self):
        self.clock = 0.
        self.buffer = deque()
        self.held = set()
        self.window = 101
        ns = dict(__name__='offline_keys',
                  __builtins__={'__build_class__': __build_class__, 'range': range,
                                'str': str, 'any': any, 'set': set, 'tuple': tuple},
                  time=SimpleNamespace(monotonic=lambda: self.clock),
                  select=SimpleNamespace(select=lambda *args: (bool(self.buffer), [], [])),
                  sys=SimpleNamespace(stdin=SimpleNamespace(fileno=lambda: -1)),
                  os=SimpleNamespace(read=lambda *args: self.buffer.popleft()))
        load_logic(ns, HERE/'arm_wide_keys.py', ('DIGITS', 'HEARTBEAT'), ('KeyState',))
        load_logic(ns, HERE/'robot'/'arm_keyboard.py', ('KEYS',))
        load_logic(ns, HERE/'robot'/'arm_control.py', classes=('Keys',))
        self.input = ns['KeyState']()
        self.reader = ns['Keys'](True)
        self.period = ns['HEARTBEAT']
        self.assertEqual(ns['KEYS']['6'], (13, -1))

    def event(self, vk, down=True):
        self.input.update(SimpleNamespace(vk=vk, down=down, modifiers=0), self.window)

    def poll(self):
        self.clock += self.period
        self.buffer.append(self.input.current(self.window, self.held.__contains__))
        return self.reader.read()

    def press(self):
        self.held.add(0x36)
        self.event(0x36)
        self.assertEqual(self.poll(), '6')

    def release(self):
        self.held.clear()
        self.event(0x36, False)
        self.assertIsNone(self.poll())

    def test_physical_release(self):
        self.press()
        self.event(0x36, False)  # ConPTY can synthesize a release.
        self.assertEqual(self.poll(), '6')
        self.release()
        self.assertIsNone(self.reader.read())

    def test_focus_loss_requires_fresh_press(self):
        self.press()
        self.window = 202
        self.assertIsNone(self.poll())
        self.window = 101
        self.event(0x36)
        self.assertIsNone(self.poll())
        self.release()
        self.press()

    def test_space_stops_while_key_held(self):
        self.press()
        self.event(0x20)
        self.assertIsNone(self.poll())
        self.event(0x36)
        self.assertIsNone(self.poll())
        self.release()
        self.press()

    def test_interrupted_stream_ignores_buffered_repeats(self):
        self.press()
        self.clock += .25
        self.buffer.append(b'666')
        self.assertIsNone(self.reader.read())
        self.assertIsNone(self.poll())
        self.release()
        self.press()

    def test_eof_is_terminal(self):
        self.press()
        self.buffer.append(b'')
        self.assertIsNone(self.reader.read())
        self.assertTrue(self.reader.closed)


class TraceReplay(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        raw = trace_file().read_bytes()
        if sha256(raw).hexdigest() != DIGEST:
            raise ValueError('Different source trace: ' + TRACE)
        cls.doc = json.loads(raw)
        cls.rows = cls.doc['samples']
        groups = [(goal, list(run)) for goal,run in groupby(cls.rows, lambda r: r['goal'][2])]
        cls.initial = groups[0]
        cls.steps = groups[1:-1]
        cls.hold = groups[-1]

    def test_identity_and_continuity(self):
        self.assertEqual(self.doc['mac'], 'e4:5f:01:cf:19:d6')
        self.assertEqual(self.doc['serial'], 'usb-FTDI_FT232R_USB_UART_AL02B9AW-if00-port0')
        self.assertEqual(len(self.rows), 253)
        self.assertTrue(all(0 < b['t']-a['t'] <= .5 for a,b in zip(self.rows,self.rows[1:])))
        for r in self.rows:
            self.assertEqual(r['errors'], [0]*5)
            self.assertEqual(r['enabled'], [1]*5)
            self.assertEqual(r['goal'][:2]+r['goal'][3:],
                             self.rows[0]['goal'][:2]+self.rows[0]['goal'][3:])

    def test_eight_goal_changes(self):
        self.assertEqual([g for g,_ in self.steps],
                         [2245,2219,2196,2172,2148,2126,2104,2081])
        prev = self.initial[1][-1]['ticks'][2]
        errors = []
        for target, run in self.steps:
            self.assertEqual(target, prev - 36)
            self.assertLess(run[-1]['ticks'][2], prev)
            prev = run[-1]['ticks'][2]
            errors.append(prev-target)
        self.assertEqual(errors, [10,13,12,12,14,14,13,15])
        self.assertEqual(max(abs(r['current'][2]) for r in self.rows), 120)

    def test_hold_is_separate_from_step_target(self):
        last_goal, last = self.steps[-1]
        target, hold = self.hold
        self.assertEqual(last[-1]['ticks'][2] - last_goal, 15)
        self.assertEqual(target, last[-1]['ticks'][2])
        self.assertEqual(hold[0]['ticks'][2], target)
        self.assertGreater(hold[-1]['t']-hold[0]['t'], 16)
        self.assertEqual([r['ticks'][2] for r in hold[-10:]], [2100]*10)
        self.assertEqual(hold[-1]['ticks'][2] - target, 4)

    def test_measured_angle_after_settling(self):
        start = median(r['ticks'][2] for r in self.initial[1][:5])
        end = median(r['ticks'][2] for r in self.hold[1][-5:])
        peak = median(r['ticks'][2] for r in self.steps[-1][1][-5:])
        self.assertEqual((start,peak,end), (2281,2096,2100))
        self.assertAlmostEqual((start-peak)*360/4096, 16.259765625)
        self.assertAlmostEqual((start-end)*360/4096, 15.908203125)
        self.assertGreaterEqual((start-end)*360/4096, 15)


if __name__ == '__main__':
    unittest.main()
