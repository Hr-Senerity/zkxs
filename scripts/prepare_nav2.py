"""Create/upgrade the editable Nav2 file during Core builds, never during --check."""
import json
import math
import os
from pathlib import Path
import sys
from tempfile import NamedTemporaryFile

import yaml

if __package__:
    from .vehicle_config import StrictLoader
else:
    from vehicle_config import StrictLoader


def fields(node):
    if node is None:
        raise ValueError('empty Nav2 configuration')
    if not isinstance(node, yaml.MappingNode):
        raise ValueError(f'expected a YAML mapping at {node.start_mark}')
    return {key.value: value for key, value in node.value}


def additions(default, current, edits):
    """Insert missing block keys without reformatting tuned values, lists or comments."""
    actual = fields(current)
    missing = {}
    for key, value in default.items():
        if key not in actual:
            missing[key] = value
        elif isinstance(value, dict):
            additions(value, actual[key], edits)
    if not missing:
        return
    if current.flow_style:
        at = current.end_mark.index - 1
        fragment = yaml.safe_dump(missing, default_flow_style=True, sort_keys=False, width=100000)
        edits.append((at, at, (', ' if actual else '') + fragment.strip()[1:-1]))
        return
    first = current.value[0][0].start_mark
    fragment = yaml.safe_dump(missing, default_flow_style=False, sort_keys=False, width=100000)
    at = first.index - first.column
    edits.append((at, at, ''.join(' ' * first.column + line for line in fragment.splitlines(True))))


def legacy_edits(root, saved, edits):
    params = fields(fields(fields(root)['controller_server'])['ros__parameters'])
    critics = {name: key + '.scale' for name, key in (
        ('path_align', 'PathAlign'), ('goal_align', 'GoalAlign'), ('path_dist', 'PathDist'),
        ('goal_dist', 'GoalDist'), ('base_obstacle', 'BaseObstacle'),
        ('obstacle_footprint', 'ObstacleFootprint'))}
    checkers = ('xy_goal_tolerance', 'yaw_goal_tolerance', 'required_movement_radius',
                'required_movement_angle', 'movement_time_allowance')
    for group in ('nav2_goal_progress', 'nav2_critics'):
        for key, value in saved.get(group, {}).get('values', {}).items():
            if group == 'nav2_critics' and key in critics:
                node = fields(params['FollowPath'])[critics[key]]
                low, high = (0.02 if 'obstacle' in key else 0.0), 100.0
            elif group == 'nav2_goal_progress' and key in checkers:
                node = fields(params['goal_checker' if key in checkers[:2] else 'progress_checker'])[key]
                low, high = (1., 60.) if key == checkers[-1] else (
                    0.01, math.pi if key in (checkers[1], checkers[3]) else 1.)
            else:
                raise ValueError(f'unknown legacy parameter {key}')
            if type(value) not in (int, float) or not low <= value <= high:
                raise ValueError(f'invalid legacy parameter {key}')
            edits.append((node.start_mark.index, node.end_mark.index, str(float(value))))


def prepare(directory, identity=None):
    factory = directory / 'nav2.default.yaml'
    target = directory / 'nav2.yaml'
    if target.is_symlink() or factory.is_symlink():
        raise ValueError('expected regular Nav2 source files')
    default_text = factory.read_text(encoding='utf-8')
    default = yaml.load(default_text, Loader=StrictLoader)
    original = target.read_bytes() if target.exists() else None
    source = default_text if original is None else original.decode('utf-8')
    yaml.load(source, Loader=StrictLoader)
    root = yaml.compose(source, Loader=yaml.SafeLoader)
    edits = []
    if original is None:
        legacy = Path(identity) / 'p1-parameters.json' if identity else None
        if legacy and legacy.is_file():
            legacy_edits(root, json.loads(legacy.read_text(encoding='utf-8')), edits)
    else:
        additions(default, root, edits)
        if not edits:
            return
    for start, end, text in sorted(edits, reverse=True):
        source = source[:start] + text + source[end:]
    merged = yaml.load(source, Loader=StrictLoader)
    if not isinstance(merged, dict) or not merged:
        raise ValueError(f'{target}: invalid Nav2 configuration')
    with NamedTemporaryFile(dir=directory, prefix='.nav2.yaml.', delete=False) as tmp:
        temp = Path(tmp.name)
        tmp.write(source.encode('utf-8'))
        tmp.flush()
        os.fsync(tmp.fileno())
    try:
        if original is None:
            temp.chmod(factory.stat().st_mode & 0o666)
            os.link(temp, target)  # do not replace a concurrent edit or build
        else:
            if target.is_symlink() or target.read_bytes() != original:
                raise RuntimeError(f'{target} changed during upgrade')
            temp.chmod(target.stat().st_mode & 0o777)
            os.replace(temp, target)
    finally:
        temp.unlink(missing_ok=True)


if __name__ == '__main__':
    prepare(Path(sys.argv[1]), os.environ.get('ZKXS_GATEWAY_IDENTITY'))
