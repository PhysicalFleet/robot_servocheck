# Copyright 2026 The Robot Servocheck Authors
# SPDX-License-Identifier: Apache-2.0
"""Turn what was read from the bus into findings with fixes."""

import os
import sys

from .calib import ARM_JOINTS
from .scan import summary

PROBLEM, WARN, INFO, OK = 'problem', 'warning', 'info', 'ok'
RANK = {PROBLEM: 0, WARN: 1, INFO: 2, OK: 3}


def _f(level, title, detail='', fix=''):
    return {'level': level, 'title': title, 'detail': detail, 'fix': fix}


def is_arm(servos):
    """SO-100 / SO-101 (and similar 6-motor STS3215 arms) on IDs 1-6."""
    ids = {s['id'] for s in servos}
    return bool(ids) and ids <= set(ARM_JOINTS) | {7, 8, 9} and all(
        s.get('model_name', 'STS3215') == 'STS3215' for s in servos)


def name(sid, arm):
    return 'motor %d (%s)' % (sid, ARM_JOINTS[sid]) if arm and sid in ARM_JOINTS else \
        'motor %d' % sid


def _in_dialout():
    if not sys.platform.startswith('linux'):
        return True
    try:
        import grp
        groups = {grp.getgrgid(g).gr_name for g in os.getgroups()}
    except (KeyError, OSError):
        return True
    return bool(groups & {'dialout', 'uucp'}) or os.geteuid() == 0


def diagnose(ports, results, calibration=None, expected=None):
    out = []
    add = out.append
    if not ports and not results:
        add(_f(PROBLEM, 'No USB serial port found',
               'No servo controller board is connected, or its driver is missing.',
               'Plug in the board\'s USB cable (a data cable, not a charge-only one). On macOS '
               'with a CH343 board, install the WCH driver if no /dev/cu.usbmodem* appears.'))
        return out
    if ports and not results:
        add(_f(WARN, 'None of the serial ports looks like a servo controller',
               'Found %s.' % ', '.join(p['device'] + (' (%s)' % (p.get('chip') or p.get(
                   'product')) if p.get('chip') or p.get('product') else '') for p in ports),
               'Pass the port to check it anyway: robot-servocheck <port>'))
        return out
    for r in results:
        dev = r['device']
        if r['error_kind'] == 'busy' and not r['holders']:
            add(_f(PROBLEM, 'Another program is talking to the motors on %s' % dev,
                   'Servo traffic was heard on the bus before anything was sent, so a robot '
                   'driver or teleoperation script is running (possibly as another user or in '
                   'a container). Two programs on one bus corrupt each other\'s replies. '
                   'Nothing was sent.',
                   'Stop it first, then run this again.'))
            continue
        if r['error_kind'] == 'busy':
            who = ', '.join('%s (pid %d)' % (n, p) for p, n, _ in r['holders']) or \
                'another program'
            add(_f(PROBLEM, '%s is in use by %s' % (dev, who),
                   'Only one program may talk to a servo bus at a time; two at once corrupt '
                   'each other\'s replies and can make a driver read wrong positions. Nothing '
                   'was sent.',
                   'Stop it first (for example the teleoperation or robot driver), then run '
                   'this again.'))
            continue
        if r['error_kind'] == 'permission':
            add(_f(PROBLEM, 'No permission to open %s' % dev,
                   'Serial ports belong to the dialout group.' if not _in_dialout() else
                   'The device is not readable by your user.',
                   'sudo usermod -aG dialout $USER   (then log out and back in)'
                   if not _in_dialout() else 'sudo chmod 666 %s   (until the next reboot)' % dev))
            continue
        if r['error']:
            add(_f(PROBLEM, 'Could not open %s' % dev, r['error']))
            continue
        servos = r['servos']
        arm = is_arm(servos)
        if not servos and not r['garbled']:
            add(_f(PROBLEM, 'No servo answered on %s' % dev,
                   'Tried %s baud and IDs %s. The USB adapter works, but no motor replied. '
                   'Most often the motors have no power (USB does not power them: the board '
                   'needs its own 5-12 V supply), the bus cable is not in the board, or the '
                   'board is set to its other mode (on Waveshare boards both jumpers must be on '
                   'B for USB).' % ('/'.join('{:,}'.format(b) for b in r['bauds_tried']),
                                    '%d-%d' % tuple(r['ids']) if r.get('ids') else '0-253'),
                   'Check the supply LED on the board and that the 3-pin cable goes from the '
                   'board to the first motor.'))
            continue
        bauds = sorted({s['baud'] for s in servos})
        if len(bauds) > 1:
            add(_f(WARN, 'Motors use different baud rates: %s' % ', '.join(
                '{:,}'.format(b) for b in bauds),
                'Software talks to the bus at one rate and will not see the others: %s.' %
                '; '.join('{:,}: IDs %s'.format(b) % ', '.join(
                    str(s['id']) for s in servos if s['baud'] == b) for b in bauds),
                'Set every motor to the same rate (LeRobot uses 1,000,000).'))
        elif bauds and bauds[0] != 1_000_000 and arm:
            add(_f(WARN, 'The motors run at {:,} baud'.format(bauds[0]),
                   'LeRobot and most SO-100/SO-101 software expect 1,000,000.',
                   'Run lerobot-setup-motors to set the baud rate.'))
        garbled = r['garbled']
        for g in garbled:
            add(_f(PROBLEM, 'ID %d answers with garbled data' % g['id'],
                   'Replies from ID %d are corrupted. Usually two motors have the same ID and '
                   'answer at once (new Feetech motors all ship as ID 1); otherwise a damaged '
                   'cable or a noisy supply.' % g['id'],
                   'Connect the motors one at a time and give each its own ID '
                   '(lerobot-setup-motors does this for SO-100/SO-101).'))
        for fl in r['flaky']:
            add(_f(WARN, '%s did not answer %d of %d pings' % (name(fl['id'], arm), fl['failed'],
                                                              fl['of']),
                   'A loose connector, a long or damaged cable, or supply noise.', ''))
        if servos:
            _missing(add, servos, arm, expected)
        for s in servos:
            _servo(add, s, arm)
        _power(add, servos, arm)
        _calibration(add, servos, arm, calibration)
    return sorted(out, key=lambda f: RANK[f['level']])


def _missing(add, servos, arm, expected):
    ids = sorted(s['id'] for s in servos)
    want = sorted(expected) if expected else (sorted(ARM_JOINTS) if arm else [])
    if not want:
        return
    gone = [i for i in want if i not in ids]
    if not gone:
        return
    if ids == [1] and arm:
        add(_f(WARN, 'Only motor 1 answers',
               'New Feetech motors all ship with ID 1. If several are connected, they '
               'collide on that ID and none of the others can be found.',
               'Connect one motor at a time and set the IDs (lerobot-setup-motors).'))
        return
    tail = gone == list(range(gone[0], want[-1] + 1))
    if tail and gone[0] - 1 in ids:
        add(_f(PROBLEM, '%s do%s not answer' % (
            ', '.join(name(i, arm) for i in gone).capitalize(), 'es' if len(gone) == 1 else ''),
            'Everything after %s on the daisy chain is silent. The cable between %s and %s '
            '(or the connector on either motor) is the first suspect.' % (
                name(gone[0] - 1, arm), name(gone[0] - 1, arm), name(gone[0], arm)),
            'Reseat or swap that cable.'))
    else:
        add(_f(PROBLEM, '%s do%s not answer' % (
            ', '.join(name(i, arm) for i in gone).capitalize(), 'es' if len(gone) == 1 else ''),
            'Found IDs %s. A missing motor in the middle of the chain usually has a wrong ID '
            '(another motor may answer for it) or a bad connector.' % ', '.join(map(str, ids)),
            'Check the cables next to it; set its ID with lerobot-setup-motors if it was '
            'replaced.'))


def _servo(add, s, arm):
    n = name(s['id'], arm)
    if 'live' not in s or 'eeprom' not in s:
        add(_f(WARN, '%s answers pings but its registers could not be read' % n.capitalize(),
               'It may be a different servo family or the line is noisy.'))
        return
    u = summary(s)
    if s['errors']:
        add(_f(PROBLEM, '%s reports: %s' % (n.capitalize(), ', '.join(s['errors'])),
               {'overloaded': 'It hit its overload protection and drops its torque: something '
                              'blocks the joint, or it holds too much load for too long (a '
                              'gripper squeezing an object).',
                'overheated': 'Let it cool down; check for a joint pushing against a limit.',
                'voltage out of range': 'The supply voltage is outside the motor\'s rated '
                                        'range (see the voltage finding).',
                'position sensor error': 'The magnetic encoder reports a fault; the motor may '
                                         'need replacing.',
                'overcurrent': 'It drew more current than allowed.'}.get(
                   s['errors'][0], ''),
               'Remove the cause; power cycling the motors clears the flag.'))
    if u['temp'] >= u['max_temp'] - 5:
        add(_f(PROBLEM, '%s is at %d °C (limit %d °C)' % (n.capitalize(), u['temp'],
                                                         u['max_temp']),
               'It will cut its torque at the limit.', 'Let it cool; reduce load or duty.'))
    elif u['temp'] >= 55:
        add(_f(WARN, '%s is hot: %d °C' % (n.capitalize(), u['temp']),
               'Above 55 °C at rest usually means it holds a load continuously.'))
    if s['reads']['failed']:
        add(_f(WARN, '%s: %d of %d reads failed' % (n.capitalize(), s['reads']['failed'],
                                                   s['reads']['failed'] + s['reads']['ok']),
               'A loose or long cable, or supply noise.', 'Reseat the connectors on this motor.'))
    lo, hi = u['limits']
    if lo < hi and not (lo - 20 <= u['position'] <= hi + 20) and u['position'] >= 0:
        add(_f(WARN, '%s is at %d, outside its limits %d-%d' % (n.capitalize(), u['position'],
                                                                lo, hi),
               'With torque on it will not move toward commands outside the limits, and '
               'LeRobot may refuse or jump. Usually the arm was moved by hand past the '
               'calibrated range, or the calibration is from another arm.',
               'Move the joint back into range, or recalibrate.'))
    if u['mode'] != 'position' and arm:
        add(_f(WARN, '%s is in %s mode' % (n.capitalize(), u['mode']),
               'Arm joints run in position mode; software that expects it will misbehave.',
               'Run lerobot-setup-motors or set Operating_Mode to 0.'))
    if s['eeprom'].get('return_delay', 0) > 0 and arm:
        add(_f(INFO, '%s waits %d µs before every reply' % (
            n.capitalize(), 2 * s['eeprom']['return_delay']),
            'Return_Delay_Time is not 0, which slows every read.', ''))
    if s['eeprom'].get('max_torque', 1000) < 500 and arm:
        add(_f(INFO, '%s has a low torque limit (%d%%)' % (
            n.capitalize(), s['eeprom']['max_torque'] // 10), '', ''))


def _power(add, servos, arm):
    with_v = [s for s in servos if 'live' in s and 'eeprom' in s]
    if not with_v:
        return
    vs = {s['id']: summary(s)['volts'] for s in with_v}
    lo_v = min(vs.values())
    hi_v = max(vs.values())
    rated = {(summary(s)['min_volts'], summary(s)['max_volts']) for s in with_v}
    rmin = max(r[0] for r in rated)
    rmax = min(r[1] for r in rated)
    if lo_v < 5.5 and lo_v < rmin:
        add(_f(PROBLEM, 'The motors see only %.1f V' % lo_v,
               'That is USB-level voltage: the motor supply is off, too weak, or not '
               'connected, and the motors cannot hold torque (rated %.1f-%.1f V).' % (
                   rmin, rmax),
               'Connect the power supply that came with the motors (5 V or 7.4 V for '
               'STS3215 C001, 12 V for the 12 V versions).'))
    elif lo_v < rmin:
        add(_f(WARN, 'Supply voltage is low: %.1f V (rated %.1f-%.1f V)' % (lo_v, rmin, rmax),
               'Motors get weaker and may report voltage errors under load.',
               'Use a stronger supply or shorter, thicker power wires.'))
    if hi_v > rmax + 0.3:
        add(_f(PROBLEM, 'The motors get %.1f V, above their %.1f V maximum' % (hi_v, rmax),
               'A 12 V supply on 7.4 V motors (or a mix of motor versions) overheats and damages '
               'them.', 'Unplug the supply and check which voltage your motors are rated for.'))
    if len(vs) > 1 and hi_v - lo_v >= 0.5:
        worst = min(vs, key=vs.get)
        add(_f(WARN, 'Voltage drops %.1f V along the chain' % (hi_v - lo_v),
               '%s sees %.1f V, the best motor %.1f V. A thin or long cable, or a bad '
               'connector, between them.' % (name(worst, arm).capitalize(), lo_v, hi_v), ''))
    sag = [(s['id'], s['voltage_max'] - s['voltage_min']) for s in with_v if 'voltage_min' in s]
    big = [x for x in sag if x[1] >= 0.5]
    if big:
        add(_f(WARN, 'Supply voltage fluctuates by up to %.1f V' % max(x[1] for x in big),
               'Measured while the motors were read repeatedly. A weak or noisy supply.', ''))
    firm = {s.get('firmware') for s in with_v}
    if len(firm) > 1:
        add(_f(INFO, 'Motors run different firmware: %s' % ', '.join(sorted(firm)),
               'Usually harmless; mention it when reporting a problem.', ''))


def _calibration(add, servos, arm, cmp):
    if not arm or cmp is None:
        return
    if not cmp:
        return
    best = cmp[0]
    short = os.path.relpath(best['path'], os.path.expanduser('~'))
    short = '~/' + short if not short.startswith('..') else best['path']
    if not best['diffs']:
        add(_f(OK, 'Matches LeRobot calibration %s' % short,
               'Homing offsets and ranges stored in the motors are the ones in this file.'))
        return
    if len(cmp) > 1 and not cmp[1]['diffs']:
        return
    d = best['diffs']
    add(_f(WARN, 'The motors do not match LeRobot calibration %s' % short,
           '; '.join('%s: %s %s in the file, %s in the motor' % (j, f.replace('_', ' '), fv, mv)
                     for j, _i, f, fv, mv in d[:4]) + ('; and %d more' % (len(d) - 4)
                                                       if len(d) > 4 else '') +
           '. Motors were replaced or recalibrated with another robot id, so positions will '
           'be off.',
           'Recalibrate (lerobot-calibrate) or pass the --robot.id whose calibration matches.'))
