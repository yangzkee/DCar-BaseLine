"""Transport-independent task service shared by ROS 1 and ROS 2."""
import json
import math

from .bdb import Bdb, map_odom
from .motion import MotionSpec
from .protocol import CommandWatchdog, Parser, decode, frame, subscribe, velocity
from .queue import QueueClient, validate


LIMITS = dict(max_motion_timeout=120., max_displacement=2., max_rotation=2*math.pi,
              max_linear_speed=.5, max_angular_speed=1.)


def segment(row):
    fields = {0x63: {'yaw', 'angular_speed'}, 0x64: {'x', 'y', 'speed', 'yaw', 'profile'},
              0x66: {'radius', 'yaw', 'speed', 'profile'}}
    if not isinstance(row, dict) or type(row.get('command')) is not int:
        raise ValueError('Use a numeric command')
    cmd = row['command']
    if (cmd not in fields or set(row) - fields[cmd] - {'command'} or
            any(type(v) not in (float, int) for v in row.values()) or
            type(row.get('profile', 18)) is not int):
        raise ValueError('Invalid command, field or numeric type')
    spec = MotionSpec(**dict({'profile': 18}, **row))
    validate(spec, LIMITS)
    return spec


class Tasks:
    """All methods called under one owner lock. No resume after link loss."""
    def __init__(self, send, report, publish, enabled=False):
        self.send, self.report, self.publish = send, report, publish
        self.enabled = enabled is True
        self.parser = Parser()
        self.watchdog = CommandWatchdog(.3)
        self.active = None
        self.token = 0

    def subscribe(self):
        self.send(subscribe('odom'))
        self.send(frame(4, 0x95, b'\x01\x01'))

    def command(self, text, now):
        if len(text) > 32768:
            raise ValueError('Task message too large')
        req = json.loads(text)
        if not isinstance(req, dict) or not isinstance(req.get('op'), str):
            raise ValueError('Expected JSON request with op')
        if req['op'] == 'cancel':
            self.cancel()
            self.report(dict(event='cancel_requested'))
            return
        if not self.enabled:
            raise ValueError('Motion disabled')
        if self.active or self.watchdog.last is not None:
            raise ValueError('Busy, command not queued')
        if req['op'] == 'queue':
            rows = req.get('segments')
            if (set(req) != {'op', 'segments'} or not isinstance(rows, list)
                    or not 1 <= len(rows) <= 128):
                raise ValueError('Use 1..128 segments')
            self.active = QueueClient([segment(row) for row in rows], self.send)
            self.deadline = now + 120
        else:
            self.token = self.token % 65535 + 1
            self.active = Bdb(req, self.token, self.send, now)
            self.deadline = self.active.deadline
        self.report(dict(event='submitted', op=req['op']))

    def drive(self, vx, vy, wz, now):
        if not self.enabled or self.active:
            return
        if not (all(math.isfinite(v) for v in (vx, vy, wz)) and
                math.hypot(vx, vy) <= .5 and abs(wz) <= 1):
            self.send(velocity(0, 0, 0))
            self.watchdog.reset()
            raise ValueError('Invalid velocity, requested stop')
        self.send(velocity(vx, vy, wz))
        if vx or vy or wz:
            self.watchdog.received(now)
        else:
            self.watchdog.reset()

    def cancel(self):
        task, self.active = self.active, None
        started = self.watchdog.last is not None
        self.watchdog.reset()
        if isinstance(task, Bdb):
            started = task.started
        elif task:
            started = task.motion_started
        if started:
            try:
                if isinstance(task, Bdb) and task.cmd == 'calibrate':
                    self.send(task.api3(2))
                if task:
                    self.send(frame(2, 0x85, b'\x04'))
            finally:
                self.send(velocity(0, 0, 0))

    def _receive(self, p):
        if (p.target, p.source) != (151, 1):
            return
        if p.a == 0x6c and p.b in (0x80, 0x95):
            try:
                sample = decode(p) if p.b == 0x80 else map_odom(p)
            except ValueError:
                return
            self.publish('odom' if p.b == 0x80 else 'map', sample)
            return
        task = self.active
        if not task or p.a != 0x6f:
            return
        if isinstance(task, QueueClient):
            old = task.feedback
            task.receive(p)
            if task.feedback != old:
                task_id, index, process, notice = task.feedback
                self.report(dict(event='queue', id=task_id, index=index, process=process,
                                 notice=notice, warning=process == 255 and task.is_warning(notice)))
            if task.done:
                self.report(dict(event='done', tasks=len(task.completed), notice=task.final_notice,
                                 warning=task.is_warning(task.final_notice)))
        else:
            old = task.info.copy()
            task.receive(p)
            if task.info != old or task.done:
                self.report(dict(task.info, op=task.cmd, event='done' if task.done else 'bdb'))
        if task.done:
            self.active = None

    def service(self, data, now):
        try:
            if self.watchdog.expired(now):
                self.send(velocity(0, 0, 0))
            if self.active and now >= self.deadline:
                raise TimeoutError('Task deadline expired')
            for p in self.parser.feed(data):
                self._receive(p)
            if self.active:
                self.active.tick(now)
        except (ValueError, TimeoutError) as exc:
            info = self.active.info if isinstance(self.active, Bdb) else {}
            self.cancel()
            self.report(dict(info, event='failed', reason=str(exc), code=getattr(exc, 'notice', None)))
