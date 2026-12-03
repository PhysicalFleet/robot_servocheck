# Copyright 2026 The Robot Servocheck Authors
# SPDX-License-Identifier: Apache-2.0
"""Find every servo on a port, at every baud rate, and read its state (read-only)."""

import time

from . import feetech
from .feetech import BAUD_CODES, Bus, CURRENT_MA, decode, EEPROM, LIVE, MODELS
from .serialport import holders, open_port, PortError

LIVE_START, LIVE_LEN = 40, 31          # 40..70
EEPROM_START, EEPROM_LEN = 0, 40       # 0..39
SAMPLES = 20


def parse_ids(text):
    out = set()
    for part in str(text).split(','):
        if '-' in part:
            a, b = part.split('-', 1)
            out.update(range(int(a), int(b) + 1))
        elif part.strip():
            out.add(int(part))
    return sorted(i for i in out if 0 <= i <= 253)


def scan_port(dev, bauds=None, ids=range(0, 254), all_bauds=False, progress=None,
              samples=SAMPLES, port=None, listen=0.3):
    """
    Returns {'device', 'error', 'error_kind', 'holders', 'servos', 'garbled', 'flaky',
             'bauds_tried', 'echo'}.
    """
    res = {'device': dev, 'error': None, 'error_kind': None, 'holders': [], 'servos': [],
           'garbled': [], 'flaky': [], 'bauds_tried': [], 'echo': False}
    others = holders(dev) if port is None else []
    if others:
        res['holders'] = others
        res['error'] = '%s is open in another program' % dev
        res['error_kind'] = 'busy'
        return res
    bauds = list(bauds or feetech.SCAN_BAUDS)
    try:
        port = port or open_port(dev, bauds[0])
    except PortError as e:
        res['error'], res['error_kind'] = str(e), e.kind
        return res
    res['ids'] = [min(ids), max(ids)] if ids else []
    try:
        # Another program polling the motors (a robot driver running as another user, whose
        # open file we cannot see) shows up as traffic on the wire: listen before talking.
        heard = port.read(256, listen) if listen else b''
        if heard:
            res['error'] = ('there is traffic on %s: another program is talking to the '
                            'motors' % dev)
            res['error_kind'] = 'busy'
            return res
        bus = Bus(port, bauds[0])
        found = {}
        for bi, baud in enumerate(bauds):
            if bi and found and not all_bauds:
                break
            try:
                bus.set_baud(baud)
            except (PortError, OSError) as e:
                res.setdefault('skipped_bauds', []).append({'baud': baud, 'error': str(e)})
                continue
            res['bauds_tried'].append(baud)
            if not res['echo'] and len(res['bauds_tried']) == 1:
                res['echo'] = bus.detect_echo()
            for k, sid in enumerate(ids):
                if progress:
                    progress(baud, k, len(ids), len(found))
                if (sid, baud) in found or (sid in {i for i, _b in found} and not all_bauds):
                    continue
                status, pkt = bus.ping(sid)
                if status == 'timeout':
                    continue
                tries = [status] + [bus.ping(sid)[0] for _ in range(3)]
                if tries.count('ok') == 0:
                    res['garbled'].append({'id': sid, 'baud': baud})
                    continue
                if tries.count('ok') < len(tries):
                    res['flaky'].append({'id': sid, 'baud': baud,
                                         'failed': len(tries) - tries.count('ok'),
                                         'of': len(tries)})
                found[(sid, baud)] = True
        for sid, baud in sorted(found):
            bus.set_baud(baud)
            s = read_servo(bus, sid, samples)
            if s['garbled_reads'] >= 3 and ('eeprom' not in s or s['reads']['ok'] == 0):
                res['garbled'].append({'id': sid, 'baud': baud})   # two motors on one ID
            else:
                res['servos'].append(s)
        res['traffic'] = {'sent': bus.sent, 'ok': bus.ok, 'timeouts': bus.timeouts,
                          'garbled': bus.garbled}
    finally:
        port.close()
    return res


def _read(bus, sid, start, length, tries=3, seen=None):
    for _ in range(tries):
        st, pkt = bus.read(sid, start, length)
        if seen is not None:
            seen.append(st)
        if st == 'ok':
            return pkt
    return None


def read_servo(bus, sid, samples=SAMPLES):
    s = {'id': sid, 'baud': bus.baud, 'errors': []}
    seen = []
    ee = _read(bus, sid, EEPROM_START, EEPROM_LEN, seen=seen)
    live = _read(bus, sid, LIVE_START, LIVE_LEN, seen=seen)
    s['garbled_reads'] = seen.count('garbled')
    if ee:
        s['eeprom'] = decode(EEPROM, EEPROM_START, ee[2])
        s['model'] = s['eeprom']['model']
        s['model_name'] = MODELS.get(s['model'], 'model %d' % s['model'])
        s['firmware'] = '%d.%d' % (s['eeprom']['firmware_major'], s['eeprom']['firmware_minor'])
        s['baud_register'] = BAUD_CODES.get(s['eeprom']['baud_code'])
    if live:
        s['live'] = decode(LIVE, LIVE_START, live[2])
        s['error_bits'] = live[1] | s['live'].get('status', 0)
        s['errors'] = feetech.error_names(s['error_bits'])
    # reliability and voltage under repeated reads of the live values
    ok = fail = 0
    volts, temps = [], []
    t0 = time.monotonic()
    for _ in range(samples):
        st, pkt = bus.read(sid, 56, 15)
        if st == 'ok':
            ok += 1
            v = decode(LIVE, 56, pkt[2])
            volts.append(v['voltage'] / 10.0)
            temps.append(v['temperature'])
        else:
            fail += 1
            s['garbled_reads'] += st == 'garbled'
    s['reads'] = {'ok': ok, 'failed': fail,
                  'ms': 1000.0 * (time.monotonic() - t0) / max(1, samples)}
    if volts:
        s['voltage_min'], s['voltage_max'] = min(volts), max(volts)
    return s


def summary(s):
    """Human units for one servo: {'volts', 'temp', 'load_pct', 'current_ma', ...}."""
    lv = s.get('live', {})
    ee = s.get('eeprom', {})
    out = {}
    if lv:
        out.update(volts=lv['voltage'] / 10.0, temp=lv['temperature'],
                   load_pct=lv['load'] / 10.0, current_ma=lv['current'] * CURRENT_MA,
                   position=lv['position'], torque=bool(lv['torque_enable']),
                   moving=bool(lv['moving']))
    if ee:
        out.update(min_volts=ee['min_voltage'] / 10.0, max_volts=ee['max_voltage'] / 10.0,
                   max_temp=ee['max_temperature'], limits=(ee['min_position'],
                                                          ee['max_position']),
                   offset=ee['homing_offset'], mode=feetech.MODES.get(ee['mode'], ee['mode']))
    return out


def watch_rows(bus, ids):
    rows = []
    for sid in ids:
        st, pkt = bus.read(sid, 56, 15)
        if st != 'ok':
            rows.append({'id': sid, 'ok': False})
            continue
        v = decode(LIVE, 56, pkt[2])
        rows.append({'id': sid, 'ok': True, 'position': v['position'], 'velocity': v['velocity'],
                     'load_pct': v['load'] / 10.0, 'volts': v['voltage'] / 10.0,
                     'temp': v['temperature'], 'current_ma': v['current'] * CURRENT_MA,
                     'errors': feetech.error_names(pkt[1] | v['status']),
                     'moving': bool(v['moving'])})
    return rows
