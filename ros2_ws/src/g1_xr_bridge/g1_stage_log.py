#!/usr/bin/env python3
"""G1_STAGE_LOG_V1: one JSON line per FollowJointTrajectory goal.

Telemetry only. The writer never raises, so a full disk or a bad path can
never change motion, success or abort behaviour of the action server.
Joint vectors are 14 measured arm positions in xr_arm_trajectory order.
"""
import json
import os
import time

DEFAULT_PATH = '/workspace/karis_goal_logs/action_stages.jsonl'
SCHEMA = 'G1_STAGE_LOG_V1'


def stage_log_path():
    path = os.environ.get('G1_STAGE_LOG', DEFAULT_PATH).strip()
    return None if path.lower() in ('', 'off', 'none', '0') else path


def _vector(q):
    try:
        values = [round(float(v), 6) for v in q]
    except (TypeError, ValueError):
        return None
    return values if len(values) == 14 else None


class StageRecord:
    def __init__(self, joint_names, flags):
        names = list(joint_names)
        self.data = {
            'schema': SCHEMA,
            't_start_wall': time.time(),
            'joint_names_in_goal': names,
            'arms': sorted({n.split('_', 1)[0] for n in names if n.startswith(('left_', 'right_'))}),
            'stages': {},
            'outcome': 'unknown',
            'flags': dict(flags),
        }

    def stage(self, name, q):
        vector = _vector(q)
        if vector is not None:
            self.data['stages'][name] = {'t_wall': time.time(), 'q': vector}

    def set(self, **fields):
        for key, value in fields.items():
            if key in ('final_q',):
                value = _vector(value)
            self.data[key] = value


def append_record(record, path=None, logger=None):
    """Append one JSON line. Returns True on success; never raises."""
    try:
        path = path if path is not None else stage_log_path()
        if path is None:
            return False
        data = dict(record.data if isinstance(record, StageRecord) else record)
        data['t_end_wall'] = time.time()
        directory = os.path.dirname(path)
        if directory:
            os.makedirs(directory, exist_ok=True)
        line = json.dumps(data, sort_keys=True, default=str)
        with open(path, 'a', encoding='utf-8') as stream:
            stream.write(line + '\n')
        return True
    except Exception as exc:  # noqa: BLE001 - telemetry must never raise
        try:
            if logger is not None:
                logger.warn(f'G1_STAGE_LOG write failed (motion unaffected): {exc}')
        except Exception:  # noqa: BLE001
            pass
        return False
