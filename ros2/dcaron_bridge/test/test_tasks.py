"""Replay DFLink traffic against the ROS-neutral task service."""
import json
import struct
import unittest

from dcaron_bridge.protocol import frame, velocity
from dcaron_bridge.tasks import Tasks


def rx(b, p, a=0x6f):
    return frame(a, b, bytes(p), 151, 1)


def queue(process, notice, task_id):
    return rx(0x85, struct.pack('<BBH', process, notice, task_id))


PASS = dict(op='pass', pose=[1, 0, 0, 0], span=3800, width=200, wall=0,
            localized=True, line=[1, 0, .2, .1, .7])
ROUTE = dict(op='queue', segments=[
    dict(command=102, radius=.3, yaw=3.14, speed=-.15),
    dict(command=100, x=-.6, speed=.15)])


class TaskTest(unittest.TestCase):
    def setUp(self):
        self.tx, self.events, self.samples = [], [], {}
        self.t = Tasks(self.tx.append, self.events.append, self.samples.__setitem__, True)

    def start(self, req):
        self.t.command(json.dumps(req), 0.)
        self.t.service(b'', 0.)

    def test_preload_and_continue(self):
        self.start(ROUTE)
        self.t.service(queue(16, 0x21, 8), .01)
        self.t.service(queue(16, 0x28, 65535), .02)
        self.assertEqual(self.tx[-1][4:6], b'\x66\x0f')
        self.t.service(queue(0, 0x10, 65535), .03)
        self.assertEqual(self.tx[-1][4:6], b'\x64\x0f')
        self.assertEqual(self.tx[-1][-5:-3], b'\x01\x00')
        self.t.service(queue(255, 0x27, 65535) + queue(255, 0, 1), .04)
        self.assertEqual(self.events[-1], dict(event='done', tasks=2, notice=0x27, warning=True))
        self.assertEqual(len(self.tx), 4)

    def test_fault_and_cancel(self):
        self.start(ROUTE)
        self.t.service(queue(16, 0x21, 7), .01)
        self.t.service(queue(16, 0x28, 2), .02)
        self.t.service(queue(255, 0x23, 2), .03)
        self.assertEqual(self.tx[-2:], [frame(2, 0x85, b'\x04'), velocity(0, 0, 0)])
        self.assertEqual(self.events[-1]['event'], 'failed')
        self.assertIsNone(self.t.active)

    def test_reject_disabled_invalid_and_occupied(self):
        self.t.enabled = False
        with self.assertRaises(ValueError):
            self.start(ROUTE)
        self.t.enabled = True
        for request in (dict(PASS, localized=False), dict(PASS, width=0),
                        dict(PASS, line=[1, 0, .1, .6, .3]),
                        dict(op='queue', segments=[dict(command=100, x=1, speed=2)])):
            with self.assertRaises(ValueError):
                self.start(request)
        self.assertEqual(self.tx, [])
        self.start(PASS)
        self.t.service(queue(15, 0x28, 43), .1)
        self.assertEqual(self.tx, [frame(2, 0x85, b'\x07')])

    def probe(self, features=6):
        self.start(PASS)
        self.t.service(queue(16, 0x28, 42), .01)
        self.assertEqual(self.tx[-1], frame(2, 0x84, bytes([1, 3, 1, 0, 0])))
        self.t.service(rx(0x84, [1, 0x85, 99, 0, 6]) +
                       rx(0x84, [1, 0x80, 1, 0, 7]+[0]*23), .02)
        self.assertEqual(len(self.tx), 2)
        self.t.service(rx(0x84, [1, 0x85, 1, 0, features]), .03)

    def arm(self):
        self.probe()
        self.assertEqual(self.tx[-1][4:6], b'\x81\x16')
        self.assertEqual(self.tx[-1][-9:-3], bytes.fromhex('0100d80ec800'))
        self.t.service(rx(0x81, [1, 0]), .04)
        self.assertEqual(self.tx[-1], frame(2, 0x85, struct.pack('<B5i', 8, 10000, 0, 2000, 1000, 7000)))

    def test_missing_capability(self):
        self.probe(2)
        self.assertEqual(len(self.tx), 2)
        self.assertIsNone(self.t.active)
        self.assertEqual(self.events[-1]['event'], 'failed')

    def test_wait_arm(self):
        self.probe()
        self.t.service(b'', 1.1)
        self.assertFalse(any(f[4:7] == bytes([0x85, 21, 8]) for f in self.tx))
        self.assertEqual(self.tx[-1], velocity(0, 0, 0))

    def test_pass_requires_both(self):
        self.arm()
        self.t.service(queue(255, 0x26, 42), .1)
        self.assertIsNotNone(self.t.active)
        self.t.service(rx(0x81, [255, 0]), .2)
        self.assertEqual(self.events[-1]['queue_notice'], 0x26)
        self.assertEqual(self.events[-1]['event'], 'done')

    def test_missing_queue_result(self):
        self.arm()
        self.t.service(rx(0x81, [255, 0])+queue(255, 0, 41), .1)
        self.t.service(b'', 60.1)
        self.assertEqual(self.events[-1]['event'], 'failed')
        self.assertEqual(self.tx[-1], velocity(0, 0, 0))
        self.assertEqual(sum(f[4:7] == bytes([0x85, 21, 8]) for f in self.tx), 1)

    def test_api1_and_diagnostics(self):
        self.start(dict(op='record'))
        p = struct.pack('<BB4i4H', 255, 0, 10000, -5000, 0, 300, 200, 0, 0, 3800)
        self.t.service(rx(0x80, p + bytes([177, 1, 15, 7, 8, 0, 0, 131, 1, 128, 0, 100])), .1)
        self.assertEqual(self.events[-1]['pose'], [1., -.5, 0., .03])
        self.assertEqual(self.events[-1]['span'], 3800)
        self.assertTrue(self.events[-1]['yaw_warning'])
        self.t.command(json.dumps(dict(op='localize', pose=[0]*4)), 1.)
        self.t.service(b'', 1.)
        self.assertEqual(self.tx[-1], frame(2, 0x80, bytes(16)+b'\x01\x01'))

    def test_api3_matches_id(self):
        self.start(dict(op='calibrate', id=257))
        self.assertEqual(self.tx[-1], frame(2, 0x84, b'\x01\x00\x01\x01\x00'))
        self.t.service(rx(0x84, [1, 1, 0, 3]+[0]*13), .1)
        self.assertIsNotNone(self.t.active)
        self.t.service(rx(0x84, [1, 1, 1, 3, 7, 100, 0, 0, 7, 8]+[0]*7), .2)
        self.assertTrue(self.events[-1]['yaw_warning'])
        self.assertIsNone(self.t.active)

    def test_odom_is_not_map(self):
        data = rx(0x80, bytes([4])+bytes(50), 0x6c)
        data += rx(0x95, struct.pack('<B7h3iII', 1, 1000, 500, 0, 0, 0, 0, 0, 2000, -500, 0, 1, 2), 0x6c)
        self.t.service(data[:35], .1)
        self.t.service(data[35:], .2)
        self.assertEqual(self.samples['odom'].position, (0, 0, 0))
        self.assertEqual(self.samples['map'].position, (2, -.5, 0))
        self.assertEqual(self.samples['map'].body_velocity, (.1, 0, 0))

    def test_watchdog(self):
        self.t.drive(.1, 0, 0, 0.)
        self.t.service(b'', .4)
        self.assertEqual(self.tx[-1], velocity(0, 0, 0))
