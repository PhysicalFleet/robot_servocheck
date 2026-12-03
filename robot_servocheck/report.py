# Copyright 2026 The Robot Servocheck Authors
# SPDX-License-Identifier: Apache-2.0
"""Render results for the terminal, Markdown or JSON."""

import json
import os
import sys

from .calib import ARM_JOINTS
from .diagnose import INFO, is_arm, OK, PROBLEM, WARN
from .scan import summary

ICONS = {PROBLEM: '✖', WARN: '▲', INFO: '●', OK: '✔'}
COLORS = {PROBLEM: '31', WARN: '33', INFO: '36', OK: '32', 'dim': '2', 'bold': '1'}


def _color(enabled):
    def c(text, style):
        return '\033[%sm%s\033[0m' % (COLORS[style], text) if enabled else text
    return c


def use_color(stream=sys.stdout):
    return stream.isatty() and not os.environ.get('NO_COLOR') and os.environ.get('TERM') != 'dumb'


def port_label(p):
    bits = [p['device']]
    if p.get('chip'):
        bits.append(p['chip'])
    elif p.get('product'):
        bits.append(p['product'])
    return '  ·  '.join(bits)


def rows(servos):
    arm = is_arm(servos)
    out = []
    for s in servos:
        u = summary(s)
        r = {'id': s['id'], 'joint': ARM_JOINTS.get(s['id'], '') if arm else '',
             'model': s.get('model_name', '?'), 'fw': s.get('firmware', '?'),
             'baud': s['baud']}
        if u.get('volts') is not None:
            r.update(volts='%.1f V' % u['volts'], temp='%d °C' % u['temp'],
                     pos=str(u['position']), limits='%d-%d' % u['limits'] if 'limits' in u else '',
                     load='%.0f%%' % abs(u['load_pct']), torque='on' if u['torque'] else 'off',
                     reads='%d/%d' % (s['reads']['ok'], s['reads']['ok'] + s['reads']['failed']),
                     status=', '.join(s['errors']) or 'ok')
        out.append(r)
    return out


COLS = [('id', 'ID', '>'), ('joint', 'JOINT', '<'), ('model', 'MODEL', '<'), ('fw', 'FW', '<'),
        ('volts', 'VOLTS', '>'), ('temp', 'TEMP', '>'), ('pos', 'POSITION', '>'),
        ('limits', 'LIMITS', '<'), ('load', 'LOAD', '>'), ('torque', 'TORQUE', '<'),
        ('reads', 'READS', '>'), ('status', 'STATUS', '<')]


def _table(rs, c):
    cols = [col for col in COLS if any(r.get(col[0]) not in (None, '') for r in rs)]
    w = {k: max(len(h), *(len(str(r.get(k, ''))) for r in rs)) for k, h, _ in cols}
    lines = [c('  '.join(('%' + ('-' if a == '<' else '') + '*s') % (w[k], h)
                         for k, h, a in cols).rstrip(), 'dim')]
    for r in rs:
        cells = []
        for k, _h, a in cols:
            v = str(r.get(k, ''))
            cell = ('%' + ('-' if a == '<' else '') + '*s') % (w[k], v)
            if k == 'status' and v not in ('ok', ''):
                cell = c(cell, PROBLEM)
            cells.append(cell)
        lines.append('  '.join(cells).rstrip())
    return lines


def text(ports, results, findings, color=False):
    c = _color(color)
    lines = []
    info = {p['device']: p for p in ports}
    for r in results:
        p = info.get(r['device'], {'device': r['device']})
        head = c('Servo bus check', 'bold') + c('  ·  ' + port_label(p), 'dim')
        if r['servos']:
            bauds = sorted({s['baud'] for s in r['servos']})
            head += c('  ·  ' + ', '.join('{:,} baud'.format(b) for b in bauds), 'dim')
        lines.append(head)
        servos = r['servos']
        if servos:
            arm = is_arm(servos)
            lines.append('%s%d motor%s found' % (
                'SO-100/SO-101 arm: ' if arm else '', len(servos), '' if len(servos) == 1
                else 's'))
            lines.append('')
            lines += _table(rows(servos), c)
        lines.append('')
    other = [p for p in ports if p['device'] not in {r['device'] for r in results}]
    if other:
        lines.append(c('Other serial ports: ' + ', '.join(port_label(p) for p in other), 'dim'))
        lines.append('')
    if findings:
        lines.append(c('FINDINGS', 'bold'))
        for f in findings:
            lines.append(c(ICONS[f['level']], f['level']) + ' ' + f['title'])
            if f['detail']:
                lines.append('    ' + f['detail'])
            if f['fix']:
                lines.append('    ' + c('fix: ', 'dim') + f['fix'])
    if not any(f['level'] in (PROBLEM, WARN) for f in findings) and any(
            r['servos'] for r in results):
        lines.append(c('✔ Every motor answers reliably, power and temperatures are in range, '
                       'no error flags.', OK))
    lines.append(c('Read-only: this check only sends PING and READ; nothing was written to the '
                   'motors.', 'dim'))
    return '\n'.join(lines) + '\n'


def markdown(ports, results, findings):
    out = []
    info = {p['device']: p for p in ports}
    for r in results:
        out.append('**Servo bus** `%s`' % port_label(info.get(r['device'],
                                                              {'device': r['device']})))
        rs = rows(r['servos'])
        if rs:
            cols = [col for col in COLS if any(x.get(col[0]) not in (None, '') for x in rs)]
            out.append('')
            out.append('| ' + ' | '.join(h for _k, h, _a in cols) + ' |')
            out.append('|' + '|'.join('---:' if a == '>' else '---' for _k, _h, a in cols) + '|')
            for x in rs:
                out.append('| ' + ' | '.join(str(x.get(k, '')) for k, _h, _a in cols) + ' |')
        out.append('')
    for f in findings:
        out.append('- %s **%s**%s%s' % (ICONS[f['level']], f['title'],
                                        ('<br>' + f['detail']) if f['detail'] else '',
                                        ('<br>fix: `%s`' % f['fix']) if f['fix'] else ''))
    out.append('')
    out.append('<sub>Checked with [robot-servocheck](https://github.com/PhysicalFleet/'
               'robot_servocheck)</sub>')
    return '\n'.join(out)


def as_json(ports, results, findings):
    return json.dumps({'ports': ports, 'buses': results, 'findings': findings}, indent=2,
                      default=str)


def watch_frame(rows_, arm, device, baud):
    lines = ['Watching %s at {:,} baud  ·  Ctrl-C to stop  ·  move the joints by hand'.format(baud)
             % device, '']
    lines.append('%3s  %-14s %8s %8s %7s %7s %7s %9s  %s' % (
        'ID', 'JOINT', 'POSITION', 'SPEED', 'LOAD', 'VOLTS', 'TEMP', 'CURRENT', 'STATUS'))
    for r in rows_:
        j = ARM_JOINTS.get(r['id'], '') if arm else ''
        if not r['ok']:
            lines.append('%3d  %-14s %s' % (r['id'], j, 'no answer'))
            continue
        lines.append('%3d  %-14s %8d %8d %6.1f%% %6.1fV %5d°C %7.0fmA  %s' % (
            r['id'], j, r['position'], r['velocity'], r['load_pct'], r['volts'], r['temp'],
            r['current_ma'], ', '.join(r['errors']) or ('moving' if r['moving'] else 'ok')))
    return '\n'.join(lines)
