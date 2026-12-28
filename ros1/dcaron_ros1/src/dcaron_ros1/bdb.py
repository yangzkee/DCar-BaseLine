"""One outstanding BDB operation. No serial IO, Flash saves or motion retries."""
import math
import struct

from .motion import fixed
from .protocol import Telemetry, frame


def map_odom(packet):
    if (packet.a, packet.b, len(packet.payload), packet.payload[0:1]) != (0x6c, 0x95, 35, b'\x01'):
        raise ValueError('Expected MapOdom v1')
    values = struct.unpack('<B7h3iII', packet.payload)
    return Telemetry((0., 0., values[1]/10000), tuple(v/5000 for v in values[2:5]),
                     tuple(v/1000 for v in values[8:11]), None, None, values[11:])


def coordinates(value, count):
    if (not isinstance(value, (list, tuple)) or len(value) != count or
            any(type(v) not in (int, float) for v in value)):
        raise ValueError(f'Expected {count} SI numbers')
    return fixed(*value)


def marker_reply(p):
    prefix = 26 if len(p) in (26, 38) else 2
    if len(p) not in (prefix, prefix + 12):
        raise ValueError('Invalid BDB response length')
    result = dict(process=p[0], notice=p[1])
    if len(p) > prefix:
        tail = p[prefix:]
        if tail[:2] != b'\xb1\x01' or tail[11] > 100:
            raise ValueError('Invalid BDB diagnostic extension')
        result.update(valid=tail[2], used=tail[3], rejected=tail[4], missing=tail[5],
                      latched=tail[6], flags=tail[7], yaw_warning=bool(tail[9] & 128),
                      percent=tail[11])
    if prefix == 26:
        result.update(pose=[v/10000 for v in struct.unpack_from('<4i', p, 2)],
                      width=struct.unpack_from('<H', p, 18)[0],
                      span=struct.unpack_from('<H', p, 24)[0])
    return result


class Bdb:
    """API1 record/localize, isolated API2 pass and API3 RAM calibration."""
    def __init__(self, request, token, send, now):
        self.cmd = cmd = request['op']
        self.token, self.send = token, send
        self.done = self.started = self.marker_done = self.queue_done = False
        self.info = {}
        self.step = 'start'
        self.last_query = None
        self.deadline = now + (120 if cmd == 'calibrate' else 60)
        self.until = self.deadline
        self.flags = self.features = self.task_id = None
        allowed = {'record': set(), 'localize': {'pose'}, 'calibrate': {'id'},
                   'pass': {'pose', 'wall', 'span', 'width', 'line', 'localized'}}
        if cmd not in allowed or set(request) != allowed[cmd] | {'op'}:
            raise ValueError('Invalid BDB request keys')
        if cmd == 'record':
            self.payload = b'\x01'
        elif cmd == 'localize':
            self.payload = coordinates(request['pose'], 4) + b'\x01\x01'
        elif cmd == 'calibrate':
            self.token = request['id']
            if type(self.token) is not int or not 1 <= self.token <= 65535:
                raise ValueError('Use a fresh nonzero calibration ID')
        else:
            wall, span, width = (request[k] for k in ('wall', 'span', 'width'))
            if (request['localized'] is not True or any(type(v) is not int for v in (wall, span, width))
                    or wall not in (0, 1) or not 2500 <= span <= 8000 or not 100 <= width <= 700):
                raise ValueError('Confirm localization, wall and measured geometry first')
            self.arm = coordinates(request['pose'], 4) + struct.pack('<BBHH', 1, wall, span, width)
            self.line = coordinates(request['line'], 5)
            x, y, speed, entry, stop = struct.unpack('<5i', self.line)
            if not (0 < speed <= 5000 and entry >= 0 and 1500 <= stop-entry <= 18000
                    and stop <= math.hypot(x, y) <= 20000):
                raise ValueError('Invalid pass geometry or speed')

    def api3(self, op):
        return frame(2, 0x84, struct.pack('<BBHB', 1, op, self.token, 0))

    def tick(self, now):
        if self.done:
            return
        if now >= min(self.deadline, self.until):
            raise TimeoutError(f'BDB timed out at {self.step}')
        if self.step == 'start':
            if self.cmd == 'pass':
                self.step, self.until = 'empty', now + 1
                self.send(frame(2, 0x85, b'\x07'))
            else:
                self.step, self.started = 'active', True
                self.send(self.api3(0) if self.cmd == 'calibrate' else frame(2, 0x80, self.payload))
        elif self.step == 'probe':
            self.step, self.until = 'features', now + 1
            self.send(self.api3(3))
        elif self.step == 'arm':
            self.step, self.started, self.until = 'armed', True, now + 1
            self.send(frame(2, 0x81, self.arm))
        elif self.step == 'pass' and not self.queue_done and now-self.last_query >= 1:
            self.send(frame(2, 0x85, struct.pack('<BH', 5, self.task_id)))
            self.last_query = now
        elif self.step == 'drive':
            self.last_query = now
            self.step, self.until = 'pass', self.deadline
            self.send(frame(2, 0x85, b'\x08' + self.line))

    def receive(self, packet):
        if self.done or (packet.target, packet.source, packet.a) != (151, 1, 0x6f):
            return
        p, b = packet.payload, packet.b
        if self.step == 'empty' and b == 0x85 and len(p) == 4 and p[1] == 0x28:
            self.task_id = int.from_bytes(p[2:], 'little')
            if p[0] != 16 or not self.task_id:
                raise ValueError('BDB requires an empty queue')
            self.step = 'probe'
        elif self.step == 'features' and b == 0x84 and p[:1] == b'\x01':
            if int.from_bytes(p[2:4], 'little') != self.token:
                return
            if len(p) == 28 and p[1] == 0x80:
                self.flags = p[4]
            if len(p) == 5 and p[1] == 0x85:
                self.features = p[4]
            if self.flags is not None and self.features is not None:
                if self.flags & 12 != 4 or self.features & 6 != 6:
                    raise ValueError('Queued crossing unavailable, calibration missing or busy')
                self.step = 'arm'
        elif self.cmd == 'calibrate' and self.step == 'active' and b == 0x84:
            if len(p) == 2 and p[0] == 255:
                raise ValueError(f'Calibration rejected 0x{p[1]:02x}')
            if (len(p) not in (16, 17, 23, 30, 34, 38) or p[0] != 1 or
                    int.from_bytes(p[1:3], 'little') != self.token):
                return
            self.info.update(id=self.token, state=p[3], stage=p[4], percent=p[5],
                             error=p[6], yaw_warning=bool(p[9] & 8))
            if p[3] >= 4 or p[6]:
                raise ValueError(f'Calibration ended in state {p[3]}, error {p[6]}')
            self.done = p[3] == 3
        elif self.step == 'pass' and b == 0x85 and len(p) == 4:
            process, notice, task_id = struct.unpack('<BBH', p)
            if notice in (0x21, 0x28):
                return
            if task_id != self.task_id:
                if (not task_id and process == 255 and notice) or notice == 0x10:
                    raise ValueError('Crossing rejected or unexpected task ID')
                return
            if process == 255:
                if notice not in (0, 0x24, 0x26, 0x27):
                    raise ValueError(f'Crossing motion failed 0x{notice:02x}')
                self.queue_done = True
                self.info.update(task_id=task_id, queue_notice=notice)
            elif notice not in (0, 0x10, 0x25):
                raise ValueError(f'Unexpected crossing notice 0x{notice:02x}')
            self.done = self.queue_done and self.marker_done
        elif ((self.cmd in ('localize', 'record') and self.step == 'active' and b == 0x80)
              or (self.step in ('armed', 'drive', 'pass') and b == 0x81)):
            if self.marker_done:
                return
            update = marker_reply(p)
            if b == 0x81 and len(p) not in (2, 14):
                raise ValueError('Unexpected B81 response format')
            self.info.update(update)
            if p[1]:
                raise ValueError(f'BDB failed 0x{p[1]:02x}')
            if self.step == 'armed' and p[0] == 1:
                self.step = 'drive'
            if p[0] == 255:
                if self.step in ('armed', 'drive'):
                    raise ValueError('B81 ended before queued motion')
                if self.cmd == 'record' and 'pose' not in update:
                    raise ValueError('No recorded marker pose')
                self.marker_done = True
                self.done = b == 0x80 or self.queue_done
