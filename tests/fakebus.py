# Copyright 2026 The Robot Servocheck Authors
# SPDX-License-Identifier: Apache-2.0
"""Simulated Feetech STS3215 motors, in process or behind a pseudo-terminal."""

import os
import struct
import threading
import time

from robot_servocheck.feetech import checksum, parse


def motor(sid, position=2048, volts=12.1, temp=31, baud_code=0, limits=(0, 4095), offset=0,
          status=0, model=777, max_v=140, min_v=45, max_temp=70, mode=0, torque=0, load=0,
          firmware=(3, 10)):
    t = bytearray(80)
    t[0], t[1] = firmware
    struct.pack_into('<H', t, 3, model)
    t[5], t[6] = sid, baud_code
    struct.pack_into('<HH', t, 9, *limits)
    t[13], t[14], t[15] = max_temp, max_v, min_v
    struct.pack_into('<H', t, 16, 1000)
    struct.pack_into('<H', t, 31, (abs(offset) | (1 << 11)) if offset < 0 else offset)
    t[33] = mode
    t[40] = torque
    struct.pack_into('<H', t, 56, position)
    struct.pack_into('<H', t, 60, load)
    t[62], t[63], t[65] = int(round(volts * 10)), temp, status
    return {'id': sid, 'table': t, 'baud': {0: 1_000_000, 4: 115_200}[baud_code],
            'flaky': 0, 'garble': False}


def respond(motors, request, baud):
    """Bytes the bus would carry back for one request."""
    pkts, _ = parse(request)
    if not pkts:
        return b''
    sid, instr, params = pkts[0]
    answers = []
    for m in motors:
        if m['id'] != sid or m['baud'] != baud:
            continue
        if m.get('flaky'):
            m['_n'] = m.get('_n', 0) + 1
            if m['_n'] % m['flaky'] == 0:
                continue
        if instr == 1:
            data = b''
        elif instr == 2:
            addr, n = params[0], params[1]
            data = bytes(m['table'][addr:addr + n])
        else:
            raise AssertionError('a write instruction reached the bus: 0x%02x' % instr)
        body = bytes([sid, len(data) + 2, m['table'][65]]) + data
        answers.append(b'\xff\xff' + body + bytes([checksum(body)]))
    if len(answers) > 1:      # two motors on one ID talk over each other
        a, b = answers[0], answers[1]
        return bytes(x | y for x, y in zip(a, b)) + a[len(b):]
    return b''.join(answers)


class FakePort:
    """In-process port for unit tests (records every request)."""

    def __init__(self, motors, echo=False):
        self.motors, self.echo = motors, echo
        self.baud = 1_000_000
        self.pending = b''
        self.requests = []

    def set_baud(self, baud):
        self.baud = baud

    def write(self, data):
        self.requests.append(bytes(data))
        self.pending = (bytes(data) if self.echo else b'') + respond(self.motors, data,
                                                                       self.baud)

    def read(self, n, timeout):
        out, self.pending = self.pending[:n], self.pending[n:]
        return out

    def close(self):
        pass


class PtyBus:
    """Motors behind a real pseudo-terminal: the tool opens self.path like a USB port."""

    def __init__(self, motors):
        import pty
        self.motors = motors
        self.master, slave = pty.openpty()
        self.path = os.ttyname(slave)
        os.close(slave)
        self.requests = []
        self._stop = False
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def _run(self):
        import select
        buf = b''
        while not self._stop:
            r, _, _ = select.select([self.master], [], [], 0.05)
            if not r:
                continue
            try:
                buf += os.read(self.master, 256)
            except OSError:          # Linux: EIO while no one has the other end open
                if self._stop:
                    return
                time.sleep(0.01)
                continue
            pkts, _ = parse(buf)
            if not pkts:
                continue
            req, buf = buf, b''
            self.requests.append(req)
            out = respond(self.motors, req, 1_000_000)
            if out:
                os.write(self.master, out)

    def close(self):
        self._stop = True
        self.thread.join(1)
        os.close(self.master)
