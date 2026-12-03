# Copyright 2026 The Robot Servocheck Authors
# SPDX-License-Identifier: Apache-2.0
"""Compare LeRobot calibration files with what is stored in the motors."""

import glob
import json
import os

# SO-100 / SO-101 arms: motor id -> joint
ARM_JOINTS = {1: 'shoulder_pan', 2: 'shoulder_lift', 3: 'elbow_flex', 4: 'wrist_flex',
              5: 'wrist_roll', 6: 'gripper'}


def calibration_files(extra=None):
    paths = []
    if extra:
        paths += [extra] if os.path.isfile(extra) else glob.glob(os.path.join(extra, '**',
                                                                              '*.json'),
                                                                 recursive=True)
    roots = [os.environ.get('HF_LEROBOT_CALIBRATION'),
             os.path.join(os.environ.get('HF_LEROBOT_HOME') or '', 'calibration')
             if os.environ.get('HF_LEROBOT_HOME') else None,
             os.path.join(os.environ.get('HF_HOME') or os.path.expanduser(
                 '~/.cache/huggingface'), 'lerobot', 'calibration')]
    for r in roots:
        if r and os.path.isdir(r):
            paths += glob.glob(os.path.join(r, '**', '*.json'), recursive=True)
    out, seen = [], set()
    for p in paths:
        rp = os.path.realpath(p)
        if rp in seen:
            continue
        seen.add(rp)
        try:
            with open(p) as f:
                data = json.load(f)
        except (OSError, ValueError):
            continue
        if isinstance(data, dict) and data and all(
                isinstance(v, dict) and 'id' in v and 'homing_offset' in v
                for v in data.values()):
            out.append({'path': p, 'motors': data})
    return out


def compare(servos, files):
    """
    For each calibration file that covers the motors found, list the differences.

    Returns [{'path', 'matched', 'diffs': [(joint, id, field, file_value, motor_value)],
              'missing': [joint]}], best match first.
    """
    by_id = {s['id']: s for s in servos if 'eeprom' in s}
    out = []
    for f in files:
        diffs, missing, matched = [], [], 0
        for joint, m in f['motors'].items():
            s = by_id.get(m.get('id'))
            if s is None:
                missing.append(joint)
                continue
            ee = s['eeprom']
            for field, reg in (('homing_offset', 'homing_offset'), ('range_min', 'min_position'),
                               ('range_max', 'max_position')):
                if field in m and m[field] != ee[reg]:
                    diffs.append((joint, m['id'], field, m[field], ee[reg]))
            matched += 1
        if matched:
            out.append({'path': f['path'], 'matched': matched, 'diffs': diffs,
                        'missing': missing})
    out.sort(key=lambda c: (len(c['diffs']), len(c['missing']), -c['matched']))
    return out
