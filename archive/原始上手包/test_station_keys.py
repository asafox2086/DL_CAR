import unittest
from types import SimpleNamespace
from station_keys import Stage

class StationKeysTest(unittest.TestCase):
    def setUp(self):
        self.s=Stage()
        self.down=set()
    def key(self,ch,ctrl=False):
        self.down.add(ord(ch))
        return self.s.handle(SimpleNamespace(vk=ord(ch),modifiers=8 if ctrl else 0,down=True),1,self.down.__contains__)
    def desired(self,focus=1):
        return self.s.desired(focus,self.down.__contains__)
    def ready(self,ch):
        self.s.notice('【本步】'+ch+' some text')
        self.s.notice('【就绪】controller')
    def test_phases(self):
        for digit in '890-78':
            self.ready(digit)
            self.assertIn(self.desired(),(None,b's'))
            if digit!='-':
                self.key(digit)
                self.assertEqual(self.desired(),digit.encode())
                self.down.clear()
                self.assertEqual(self.desired(),b's')
            else:
                self.key('7')
                self.assertIsNone(self.desired())
                self.down.clear()
            self.assertEqual(self.key('Q'),b'q')
            self.assertIsNone(self.desired())
            self.assertIsNone(self.key('Q'))
            self.assertEqual(self.s.notice('【等待本步确认】'),b'!')
            self.down.clear()
            self.desired()
    def test_wrong_axis_and_stop(self):
        self.ready('8')
        self.key('9')
        self.assertEqual(self.desired(),b's')
        self.key('8')
        self.assertEqual(self.desired(),b'8')
        self.key(' ')
        self.assertEqual(self.desired(),b's')
        self.assertEqual(self.key('C',True),b'x')
    def test_loss_of_focus(self):
        self.ready('7')
        self.key('7')
        self.assertEqual(self.desired(2),b's')
        self.assertEqual(self.desired(1),b's')
    def test_no_presend(self):
        self.assertIsNone(self.key('7'))
        self.assertIsNone(self.desired())
        with self.assertRaises(RuntimeError): self.s.notice('【等待本步确认】')
    def test_release_required(self):
        self.ready('8')
        self.key('8')
        self.assertIsNone(self.key('Q'))
        self.assertEqual(self.desired(),b's')
        self.assertFalse(self.s.pending)
    def test_hold_does_not_advance(self):
        self.ready('8')
        self.assertEqual(self.key('Q'),b'q')
        self.assertEqual(self.s.notice('【等待本步确认】'),b'!')
        self.ready('9')
        self.assertIsNone(self.key('Q'))
        self.assertFalse(self.s.pending)
