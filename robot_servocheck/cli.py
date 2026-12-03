# Copyright 2026 The Robot Servocheck Authors
# SPDX-License-Identifier: Apache-2.0
"""Command line: check (default), watch, ports."""

import argparse
import sys
import time

from . import __version__, calib, diagnose, report
from .feetech import Bus, SCAN_BAUDS
from .scan import parse_ids, scan_port, watch_rows
from .serialport import holders, list_ports, open_port, PortError

BRIDGES = ('CH343', 'CH340', 'CH9102', 'FTDI', 'Silicon Labs')


def _candidates(ports):
    """Ports that look like a servo controller (USB-serial bridge chips)."""
    out = [p for p in ports if p.get('chip') and p['chip'].startswith(BRIDGES)]
    if not out:
        out = [p for p in ports if not p.get('chip') and (
            'usbmodem' in p['device'] or 'usbserial' in p['device'] or
            'wchusbserial' in p['device'] or 'ttyUSB' in p['device'] or
            'ttyACM' in p['device'] or p['device'].upper().startswith('COM'))]
    return out


def _fix_streams():
    for stream in (sys.stdout, sys.stderr):     # e.g. a Windows console in cp1252
        try:
            '✔▲°µ'.encode(stream.encoding or 'ascii')
        except (UnicodeEncodeError, LookupError):
            try:
                stream.reconfigure(errors='replace')
            except AttributeError:
                pass


def cmd_check(args):
    ports = list_ports()
    if args.port:
        targets = [args.port]
        if args.port not in {p['device'] for p in ports}:
            ports.append({'device': args.port, 'chip': None})
    else:
        targets = [p['device'] for p in _candidates(ports)]
    bauds = [args.baud] if args.baud else SCAN_BAUDS
    ids = parse_ids(args.ids)
    live = sys.stderr.isatty() and not (args.json or args.markdown)
    results = []
    for dev in targets:
        def progress(baud, k, n, found, dev=dev):
            if live and k % 8 == 0:
                sys.stderr.write('\r\033[Kscanning %s at {:,} baud: ID %d/%d, %d found'.format(
                    baud) % (dev, k, n, found))
                sys.stderr.flush()
        results.append(scan_port(dev, bauds, ids, all_bauds=args.all_bauds, progress=progress))
        if live:
            sys.stderr.write('\r\033[K')
    servos = [s for r in results for s in r['servos']]
    cmp = calib.compare(servos, calib.calibration_files(args.calibration)) if servos else None
    findings = diagnose.diagnose(ports, results, cmp, parse_ids(args.expect) if args.expect
                                 else None)
    if args.json:
        print(report.as_json(ports, results, findings))
    elif args.markdown:
        print(report.markdown(ports, results, findings))
    else:
        sys.stdout.write(report.text(ports, results, findings, color=report.use_color()))
    if args.fail_on_problem and any(f['level'] == 'problem' for f in findings):
        return 1
    return 0


def cmd_ports(args):
    ports = list_ports()
    if not ports:
        print('No USB serial ports found.')
    for p in ports:
        bits = [p['device']]
        if p.get('chip') or p.get('product'):
            bits.append(p.get('chip') or p.get('product'))
        if p.get('vid'):
            bits.append('%s:%s' % (p['vid'], p.get('pid', '')))
        if p.get('serial'):
            bits.append('serial %s' % p['serial'])
        if p.get('stable'):
            bits.append(p['stable'])
        who = holders(p['device'])
        if who:
            bits.append('in use by ' + ', '.join('%s (pid %d)' % (n, pid) for pid, n, _ in who))
        print('  '.join(bits))
    return 0


def cmd_watch(args):
    dev = args.port
    if not dev:
        cands = _candidates(list_ports())
        if not cands:
            print('No servo controller port found; pass it, e.g. robot-servocheck watch '
                  '/dev/ttyACM0')
            return 2
        dev = cands[0]['device']
    who = holders(dev)
    if who:
        print('%s is in use by %s; stop it first.' % (dev, ', '.join(
            '%s (pid %d)' % (n, p) for p, n, _ in who)))
        return 1
    baud = args.baud or 1_000_000
    try:
        port = open_port(dev, baud)
    except PortError as e:
        print(e)
        return 1
    try:
        bus = Bus(port, baud)
        bus.detect_echo()
        ids = [i for i in parse_ids(args.ids) if bus.ping(i)[0] == 'ok']
        if not ids:
            print('No motor answers on %s at {:,} baud (IDs %s).'.format(baud) % (dev, args.ids))
            return 1
        arm = diagnose.is_arm([{'id': i} for i in ids])
        interactive = sys.stdout.isatty()
        while True:
            frame = report.watch_frame(watch_rows(bus, ids), arm, dev, baud)
            if interactive:
                sys.stdout.write('\033[H\033[2J' + frame + '\n')
            else:
                sys.stdout.write(frame + '\n\n')
            sys.stdout.flush()
            if args.once:
                return 0
            time.sleep(args.interval)
    except KeyboardInterrupt:
        return 0
    finally:
        port.close()


def main(argv=None):
    ap = argparse.ArgumentParser(
        prog='robot-servocheck',
        description='Check a Feetech serial bus servo chain (SO-100, SO-101, LeKiwi and other '
                    'STS3215 robots): find every motor, its ID, baud rate, voltage, temperature '
                    'and errors. Read-only: never moves a motor or changes a setting.')
    ap.add_argument('--version', action='version', version='robot-servocheck ' + __version__)
    sub = ap.add_subparsers(dest='cmd')
    pc = sub.add_parser('check', help='scan and diagnose (default)')
    pw = sub.add_parser('watch', help='live positions, load, voltage and temperature')
    sub.add_parser('ports', help='list serial ports and who is using them')
    for p in (pc,):
        p.add_argument('port', nargs='?', help='serial port (default: every servo controller '
                                               'found)')
        p.add_argument('--baud', type=int, help='only this baud rate (default: try all)')
        p.add_argument('--all-bauds', action='store_true',
                       help='keep scanning other baud rates after motors are found')
        p.add_argument('--ids', default='0-253', help='IDs to scan (default 0-253)')
        p.add_argument('--expect', help='IDs that must be present, e.g. 1-6 (default: 1-6 '
                                        'for SO-100/SO-101 arms)')
        p.add_argument('--calibration', metavar='PATH',
                       help='LeRobot calibration file or folder to compare with the motors')
        p.add_argument('--json', action='store_true', help='print JSON')
        p.add_argument('--markdown', action='store_true', help='print Markdown')
        p.add_argument('--fail-on-problem', action='store_true', help='exit 1 on a problem')
    pw.add_argument('port', nargs='?')
    pw.add_argument('--baud', type=int)
    pw.add_argument('--ids', default='1-10')
    pw.add_argument('--interval', type=float, default=0.1)
    pw.add_argument('--once', action='store_true', help=argparse.SUPPRESS)
    argv = list(sys.argv[1:] if argv is None else argv)
    if not argv or argv[0] not in ('check', 'watch', 'ports', '-h', '--help', '--version'):
        argv.insert(0, 'check')
    args = ap.parse_args(argv)
    _fix_streams()
    if args.cmd == 'watch':
        return cmd_watch(args)
    if args.cmd == 'ports':
        return cmd_ports(args)
    return cmd_check(args)
