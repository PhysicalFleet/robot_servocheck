# Copyright 2026 The Robot Servocheck Authors
# SPDX-License-Identifier: Apache-2.0
"""
Feetech STS/SMS serial bus protocol, read-only.

Only PING and READ are ever sent. There is no code path that writes a register,
so running this tool can never move a motor, change an ID, or switch torque on.
"""

PING, READ = 0x01, 0x02
READ_ONLY_INSTRUCTIONS = (PING, READ)
BROADCAST = 0xFE

BAUD_CODES = {0: 1_000_000, 1: 500_000, 2: 250_000, 3: 128_000, 4: 115_200, 5: 57_600,
              6: 38_400, 7: 19_200}
SCAN_BAUDS = [1_000_000, 500_000, 250_000, 115_200, 57_600, 38_400, 19_200, 128_000]

MODELS = {777: 'STS3215', 2825: 'STS3250', 11272: 'SM8512BL', 1284: 'SCS0009',
          518: 'STS3032', 1029: 'SCS0025', 1798: 'STS3040'}

# status packet error bits (same layout as the Status register, address 65)
ERRORS = {0x01: 'voltage out of range', 0x02: 'position sensor error', 0x04: 'overheated',
          0x08: 'overcurrent', 0x20: 'overloaded'}

# EEPROM block (0-39) and the live block (40-70) of the STS/SMS control table
EEPROM = {
    'firmware_major': (0, 1), 'firmware_minor': (1, 1), 'model': (3, 2), 'id': (5, 1),
    'baud_code': (6, 1), 'return_delay': (7, 1), 'status_level': (8, 1),
    'min_position': (9, 2), 'max_position': (11, 2), 'max_temperature': (13, 1),
    'max_voltage': (14, 1), 'min_voltage': (15, 1), 'max_torque': (16, 2),
    'phase': (18, 1), 'unloading_condition': (19, 1), 'p_gain': (21, 1), 'd_gain': (22, 1),
    'i_gain': (23, 1), 'protection_current': (28, 2), 'homing_offset': (31, 2),
    'mode': (33, 1), 'protective_torque': (34, 1), 'overload_torque': (36, 1),
}
LIVE = {
    'torque_enable': (40, 1), 'acceleration': (41, 1), 'goal_position': (42, 2),
    'torque_limit': (48, 2), 'lock': (55, 1), 'position': (56, 2), 'velocity': (58, 2),
    'load': (60, 2), 'voltage': (62, 1), 'temperature': (63, 1), 'status': (65, 1),
    'moving': (66, 1), 'current': (69, 2),
}
SIGN_BITS = {'homing_offset': 11, 'position': 15, 'velocity': 15, 'goal_position': 15,
             'load': 10}
MODES = {0: 'position', 1: 'velocity', 2: 'PWM', 3: 'step'}
CURRENT_MA = 6.5            # Present_Current unit on STS servos


def checksum(body):
    return (~sum(body)) & 0xFF


def packet(servo_id, instruction, params=b''):
    if instruction not in READ_ONLY_INSTRUCTIONS:
        raise ValueError('refusing to send instruction 0x%02x: this tool is read-only'
                         % instruction)
    body = bytes([servo_id, len(params) + 2, instruction]) + bytes(params)
    return b'\xff\xff' + body + bytes([checksum(body)])


def parse(buf):
    """
    Find status packets in received bytes.

    Returns (packets, garbage) where packets is [(id, error, params)] with a valid
    checksum, and garbage counts bytes that did not form a valid packet.
    """
    out = []
    i = 0
    garbage = 0
    n = len(buf)
    while i < n:
        if i + 1 < n and buf[i] == 0xFF and buf[i + 1] == 0xFF:
            j = i + 2
            while j < n and buf[j] == 0xFF:      # tolerate extra 0xFF bytes
                j += 1
            if j + 2 >= n:
                garbage += n - i
                break
            sid, length = buf[j], buf[j + 1]
            end = j + 2 + length
            if length < 2 or end > n:
                garbage += n - i
                break
            body = buf[j:end - 1]
            if checksum(body) == buf[end - 1]:
                out.append((sid, buf[j + 2], bytes(buf[j + 3:end - 1])))
                i = end
                continue
            garbage += 1
            i += 1
        else:
            garbage += 1
            i += 1
    return out, garbage


def sign_magnitude(value, bit):
    return -(value & ((1 << bit) - 1)) if (value >> bit) & 1 else value & ((1 << bit) - 1)


def decode(table, start, data):
    """Registers from a block read at `start` -> {name: value} (sign-magnitude decoded)."""
    out = {}
    for name, (addr, size) in table.items():
        off = addr - start
        if off < 0 or off + size > len(data):
            continue
        v = data[off] if size == 1 else data[off] | (data[off + 1] << 8)
        if name in SIGN_BITS:
            v = sign_magnitude(v, SIGN_BITS[name])
        out[name] = v
    return out


def error_names(bits):
    return [name for bit, name in ERRORS.items() if bits & bit]


class Bus:
    """One serial port at one baud rate. All traffic counters are kept for diagnosis."""

    def __init__(self, port, baud, timeout=0.012):
        self.port = port
        self.baud = baud
        self.timeout = timeout
        self.sent = self.ok = self.timeouts = self.garbled = 0
        self.echo = False

    def set_baud(self, baud):
        self.port.set_baud(baud)
        self.baud = baud

    def detect_echo(self):
        """Some half-duplex adapters return every request on RX. Check once with a READ."""
        pkt = packet(0xFD, READ, bytes([0, 1]))
        self.port.write(pkt)
        got = self.port.read(len(pkt), self.timeout + 2 * len(pkt) * 10.0 / self.baud)
        self.echo = got == pkt
        self.port.read(64, 0.003)
        return self.echo

    def _exchange(self, servo_id, instruction, params, expect):
        pkt = packet(servo_id, instruction, params)
        self.port.write(pkt)
        self.sent += 1
        want = 6 + expect
        wait = self.timeout + (want + len(pkt)) * 10.0 / self.baud
        if self.echo:
            self.port.read(len(pkt), wait)
        buf = self.port.read(want, wait)
        if len(buf) == want:     # anything else on the wire (a second answer)?
            buf += self.port.read(64, 0.002)
        if not buf:
            self.timeouts += 1
            return 'timeout', None
        pkts, garbage = parse(buf)
        pkts = [p for p in pkts if p[0] == servo_id]
        if garbage or len(pkts) != 1 or len(pkts[0][2]) != expect:
            self.garbled += 1
            return 'garbled', bytes(buf)
        self.ok += 1
        return 'ok', pkts[0]

    def ping(self, servo_id):
        """('ok', (id, error, b'')) / ('timeout', None) / ('garbled', raw)."""
        return self._exchange(servo_id, PING, b'', 0)

    def read(self, servo_id, addr, length):
        return self._exchange(servo_id, READ, bytes([addr, length]), length)
