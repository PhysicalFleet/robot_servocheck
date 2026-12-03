# Copyright 2026 The Robot Servocheck Authors
# SPDX-License-Identifier: Apache-2.0
import json
import os
import subprocess
import sys

import pytest

from fakebus import FakePort, motor, PtyBus
from robot_servocheck import calib, diagnose, feetech, report
from robot_servocheck.scan import parse_ids, scan_port

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ARM_IDS = range(1, 7)


def arm(**over):
    ms = [motor(i, position=2048 + 10 * i) for i in ARM_IDS]
    for i, kw in over.items():
        ms[int(i[1:]) - 1] = motor(int(i[1:]), **kw)
    return ms


def check(motors, ids=range(0, 20), echo=False, expect=None, cal=None, **kw):
    port = FakePort(motors, echo=echo)
    r = scan_port('/dev/fake', ids=list(ids), port=port, samples=10, **kw)
    cmp = calib.compare(r['servos'], cal) if cal is not None else None
    f = diagnose.diagnose([{'device': '/dev/fake'}], [r], cmp, expect)
    return r, f, port


def titles(fs, level=None):
    return [f['title'] for f in fs if level is None or f['level'] == level]


def test_packets_and_checksum():
    assert feetech.packet(1, feetech.PING) == bytes([0xFF, 0xFF, 1, 2, 1, 0xFB])
    assert feetech.packet(3, feetech.READ, bytes([56, 2])) == bytes(
        [0xFF, 0xFF, 3, 4, 2, 56, 2, 0xBC])
    pkts, garbage = feetech.parse(b'\x00' + bytes([0xFF, 0xFF, 1, 4, 0, 0x00, 0x08, 0xF2]))
    assert pkts == [(1, 0, b'\x00\x08')] and garbage == 1
    assert feetech.sign_magnitude(0x0800 | 100, 11) == -100


def test_never_writes():
    with pytest.raises(ValueError):
        feetech.packet(1, 0x03, b'\x28\x01')          # WRITE torque enable
    for instr in (0x03, 0x04, 0x05, 0x06, 0x82, 0x83):
        with pytest.raises(ValueError):
            feetech.packet(0xFE, instr)


def test_healthy_arm():
    r, f, port = check(arm())
    assert [s['id'] for s in r['servos']] == [1, 2, 3, 4, 5, 6]
    s = r['servos'][0]
    assert s['model_name'] == 'STS3215' and s['firmware'] == '3.10'
    assert s['baud'] == 1_000_000 and s['reads'] == {'ok': 10, 'failed': 0, 'ms': s['reads']['ms']}
    assert titles(f, 'problem') == [] and titles(f, 'warning') == []
    assert all(req[4] in (feetech.PING, feetech.READ) for req in port.requests)
    assert r['bauds_tried'] == [1_000_000]


def test_adapter_echo_is_handled():
    r, f, _ = check(arm(), echo=True)
    assert r['echo'] and len(r['servos']) == 6 and titles(f, 'problem') == []


def test_no_power_or_nothing_connected():
    r, f, _ = check([], ids=range(0, 8))
    assert len(r['bauds_tried']) == len(feetech.SCAN_BAUDS)
    assert titles(f) == ['No servo answered on /dev/fake']
    assert 'power' in f[0]['detail']


def test_broken_cable_after_motor_3():
    r, f, _ = check(arm()[:3])
    (p,) = [x for x in f if x['level'] == 'problem']
    assert p['title'] == ('Motor 4 (wrist_flex), motor 5 (wrist_roll), motor 6 (gripper) '
                          'do not answer')
    assert 'between motor 3 (elbow_flex) and motor 4 (wrist_flex)' in p['detail']


def test_missing_middle_motor():
    ms = arm()
    del ms[3]
    _, f, _ = check(ms)
    assert 'Motor 4 (wrist_flex) does not answer' in titles(f, 'problem')


def test_duplicate_ids_new_motors():
    _, f, _ = check([motor(1), motor(1, position=100)])
    assert 'ID 1 answers with garbled data' in titles(f, 'problem')


def test_only_id_1():
    _, f, _ = check([motor(1)])
    assert 'Only motor 1 answers' in titles(f, 'warning')


def test_usb_power_only_and_overvoltage():
    _, f, _ = check([motor(i, volts=4.9, max_v=84, min_v=60) for i in ARM_IDS])
    assert 'The motors see only 4.9 V' in titles(f, 'problem')
    _, f, _ = check([motor(i, volts=12.2, max_v=84, min_v=40) for i in ARM_IDS])
    assert 'The motors get 12.2 V, above their 8.4 V maximum' in titles(f, 'problem')


def test_voltage_drop_along_chain():
    _, f, _ = check(arm(m6=dict(volts=11.4)))
    assert 'Voltage drops 0.7 V along the chain' in titles(f, 'warning')


def test_error_flags_and_heat():
    _, f, _ = check(arm(m2=dict(status=0x20), m5=dict(temp=68)))
    t = titles(f, 'problem')
    assert 'Motor 2 (shoulder_lift) reports: overloaded' in t
    assert 'Motor 5 (wrist_roll) is at 68 °C (limit 70 °C)' in t


def test_flaky_motor():
    ms = arm()
    ms[4]['flaky'] = 3
    _, f, _ = check(ms)
    assert any(x.startswith('Motor 5 (wrist_roll): ') and 'reads failed' in x
               for x in titles(f, 'warning')), titles(f)


def test_other_baud_rate():
    r, f, _ = check([motor(i, baud_code=4) for i in ARM_IDS])
    assert r['bauds_tried'][-1] == 115_200 and len(r['servos']) == 6
    assert 'The motors run at 115,200 baud' in titles(f, 'warning')


def test_mixed_baud_with_all_bauds():
    ms = arm()
    ms[5] = motor(6, baud_code=4)
    r, f, _ = check(ms, all_bauds=True)
    assert len(r['servos']) == 6
    assert 'Motors use different baud rates: 115,200, 1,000,000' in titles(f, 'warning')


def test_position_outside_limits():
    _, f, _ = check(arm(m4=dict(limits=(26, 2047), position=3000)))
    assert 'Motor 4 (wrist_flex) is at 3000, outside its limits 26-2047' in titles(f, 'warning')


def test_calibration_match_and_mismatch(tmp_path):
    cal = {'shoulder_pan': {'id': 1, 'drive_mode': 0, 'homing_offset': -361, 'range_min': 857,
                            'range_max': 3286}}
    for j, i in (('shoulder_lift', 2), ('elbow_flex', 3), ('wrist_flex', 4), ('wrist_roll', 5),
                 ('gripper', 6)):
        cal[j] = {'id': i, 'drive_mode': 0, 'homing_offset': 0, 'range_min': 0,
                  'range_max': 4095}
    d = tmp_path / 'calibration' / 'robots' / 'so101_follower'
    d.mkdir(parents=True)
    (d / 'arm.json').write_text(json.dumps(cal))
    files = calib.calibration_files(str(tmp_path / 'calibration'))
    good = arm(m1=dict(offset=-361, limits=(857, 3286), position=2000))
    _, f, _ = check(good, cal=files)
    assert any(t.startswith('Matches LeRobot calibration') for t in titles(f, 'ok'))
    bad = arm(m1=dict(offset=500, limits=(857, 3286), position=2000))
    _, f, _ = check(bad, cal=files)
    (w,) = [x for x in f if 'do not match LeRobot calibration' in x['title']]
    assert 'shoulder_pan: homing offset -361 in the file, 500 in the motor' in w['detail']


def test_parse_ids():
    assert parse_ids('1-3,7') == [1, 2, 3, 7]
    assert parse_ids('0-300')[-1] == 253


def test_report_renders():
    r, f, _ = check(arm(m2=dict(status=0x20)))
    ports = [{'device': '/dev/fake', 'chip': 'CH343 (Waveshare / Feetech bus servo board)'}]
    txt = report.text(ports, [r], f)
    assert 'SO-100/SO-101 arm: 6 motors found' in txt and 'shoulder_lift' in txt
    assert 'overloaded' in txt and 'Read-only' in txt
    assert '| ID |' in report.markdown(ports, [r], f)
    assert json.loads(report.as_json(ports, [r], f))['buses'][0]['servos'][0]['id'] == 1


@pytest.mark.skipif(not hasattr(os, 'openpty') or sys.platform == 'win32', reason='needs a pty')
def test_cli_against_a_pseudo_terminal():
    bus = PtyBus(arm())
    env = dict(os.environ, ROBOT_SERVOCHECK_BUILTIN_SERIAL='1')   # pyserial can't set 1 Mbaud
    try:                                                          # on a macOS pty
        out = subprocess.run([sys.executable, '-m', 'robot_servocheck', bus.path, '--ids',
                              '0-12', '--baud', '1000000', '--json'], cwd=ROOT,
                             capture_output=True, text=True, timeout=60, env=env)
        assert out.returncode == 0, out.stderr
        d = json.loads(out.stdout)
        assert [s['id'] for s in d['buses'][0]['servos']] == [1, 2, 3, 4, 5, 6]
        assert all(req[4] in (1, 2) for req in bus.requests)
        w = subprocess.run([sys.executable, '-m', 'robot_servocheck', 'watch', bus.path,
                            '--ids', '1-6', '--once'], cwd=ROOT, capture_output=True,
                           text=True, timeout=30, env=env)
        assert 'shoulder_pan' in w.stdout and '2058' in w.stdout, w.stdout + w.stderr
    finally:
        bus.close()


def test_traffic_from_another_program_stops_the_scan():
    port = FakePort(arm())
    port.pending = bytes([0xFF, 0xFF, 1, 4, 2, 56, 2, 0xBC])    # someone else's READ
    r = scan_port('/dev/fake', ids=list(range(0, 8)), port=port, samples=2)
    assert r['error_kind'] == 'busy' and r['servos'] == [] and port.requests == []
    f = diagnose.diagnose([{'device': '/dev/fake'}], [r])
    assert titles(f) == ['Another program is talking to the motors on /dev/fake']


def test_same_id_at_two_baud_rates():
    ms = arm()
    ms.append(motor(6, baud_code=4))
    r, f, _ = check(ms, all_bauds=True)
    assert sorted((s['id'], s['baud']) for s in r['servos'] if s['id'] == 6) == [
        (6, 115_200), (6, 1_000_000)]


def test_unsupported_baud_is_skipped_not_fatal():
    class Picky(FakePort):
        def set_baud(self, baud):
            if baud == 250_000:
                raise feetech_error('baud rate 250000 could not be set')
            super().set_baud(baud)
    from robot_servocheck.serialport import PortError as feetech_error
    r = scan_port('/dev/fake', ids=list(range(0, 4)), port=Picky([]), samples=2)
    assert 250_000 not in r['bauds_tried'] and r['skipped_bauds'][0]['baud'] == 250_000
    assert len(r['bauds_tried']) == len(feetech.SCAN_BAUDS) - 1


def test_no_answer_message_names_the_scanned_ids():
    _, f, _ = check([], ids=range(1, 7))
    assert 'IDs 1-6' in f[0]['detail']
