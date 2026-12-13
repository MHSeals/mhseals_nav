"""Task and mission parameters, free of py_trees and ROS: the run budget and the profile.

The mission host builds its trees from these; a harness that only needs the run budget
(``load_params('mission', path)['timeout']``) or a task's settings imports this alone.
"""

from pathlib import Path

from mhseals_nav import layers
from mhseals_nav.layers import load_strict


def config_path(name):
    """Return config/tasks/<name>'s path (layers.config_path: the source tree, else the share)."""
    return str(layers.config_path('tasks', name))


def resolve(path):
    """Return a --params path as given when it exists, else the package's file it names.

    ``config/tasks/mission_2026.yaml`` is read from the package wherever run_task starts (the
    help's examples are written that way), and a bare ``mission_2026.yaml`` from config/tasks/.
    """
    given = Path(path).expanduser()
    if given.is_absolute() or given.exists():
        return str(given)
    for candidate in (layers.package_path(path), Path(config_path(path))):
        if candidate.exists():
            return str(candidate)
    raise FileNotFoundError(f'{path}: not here, in the package ({layers.package_path()}) '
                            'or in its config/tasks/')


def load_params(task, path=None, profile=None):
    """Load a task's YAML; for the mission, each task's own YAML under its name.

    A task given a mission's YAML (one with ``tasks``) runs as that mission runs it
    (``from_mission``): ``--task docking --params config/tasks/mission_2026.yaml``.

    A mission then takes its ``profile`` (the argument, else the YAML's own key): the
    overlay config/tasks/profiles/<profile>.yaml, merged key by key, may only change
    keys the mission already has. One task alone takes the profile's block under its
    name the same way (``--task nav_channel --profile field``). A profile's
    ``substitute`` {label seen: label used} renames tracks as they arrive (host.py). A ``timeslot`` {slot_s, setup_reserve_s} sets the
    run's ``timeout`` (the run budget): what the slot leaves once set-up is kept back.
    """
    params = read(resolve(path) if path else config_path(f'{task}.yaml'))
    if task != 'mission' and 'tasks' in params:
        return from_mission(task, load_params('mission', path, profile))
    if task == 'mission':
        for name in params['tasks']:
            params[name] = {**load_params(name), **params.get(name, {})}
        profile = profile or params.get('profile')
        if profile:
            source = config_path(f'profiles/{profile}.yaml')
            top = read(source)
            stand_ins = top.pop(SUBSTITUTE, None)
            params = overlay(params, top, source)
            for name in params['tasks']:  # a profile's task list may name a new one
                params.setdefault(name, load_params(name))
            params['profile'] = profile
            if stand_ins is not None:
                params[SUBSTITUTE] = labels_table(stand_ins, source)
        params = timeslot(params)
    elif profile:  # one task alone: the profile's block for it, and its stand-ins
        source = config_path(f'profiles/{profile}.yaml')
        top = read(source)
        params = overlay(params, top.get(task) or {}, source, f'{task}.')
        params['profile'] = profile
        if top.get(SUBSTITUTE) is not None:
            params[SUBSTITUTE] = labels_table(top[SUBSTITUTE], source)
    return params


SUBSTITUTE = 'substitute'  # a profile's {label seen: label the tasks use}


def labels_table(table, source):
    """Check a profile's ``substitute`` table: class names (config/classes.yaml) to class names."""
    from mhseals_nav import classes
    known = set(classes.names())
    if not isinstance(table, dict):
        raise ValueError(f'{source}: {SUBSTITUTE} is a table, seen label: label used')
    for seen, used in table.items():
        for label in (seen, used):
            if label not in known:
                raise ValueError(f'{source}: {SUBSTITUTE}: {label!r} is not a class '
                                 f'(config/classes.yaml: {", ".join(sorted(known))})')
    return dict(table)


def role_map(task, params):
    """Return the labels this run looks for, by task and role, and the stand-ins.

    A role is a setting whose value is a class name or a list of them (``red``, ``mark``).
    """
    from mhseals_nav import classes
    known = set(classes.names())

    def roles(block):
        out = {}
        for key, value in block.items():
            values = [value] if isinstance(value, str) else value
            if isinstance(values, list) and values and all(
                    isinstance(v, str) and v in known for v in values):
                out[key] = value
        return out

    tasks = params.get('tasks', []) if task == 'mission' else [task]
    blocks = {name: roles(params.get(name) or {}) if task == 'mission' else roles(params)
              for name in tasks}
    return {'profile': params.get('profile'), 'substitute': params.get(SUBSTITUTE) or {},
            'tasks': {name: block for name, block in blocks.items() if block}}


def role_text(roles):
    """One line per task (and the stand-ins), as the run prints its role map."""
    def labels(value):
        return value if isinstance(value, str) else '|'.join(value)
    lines = [f"roles (profile {roles['profile'] or 'none'}):"]
    for name, block in roles['tasks'].items():
        lines.append(f'  {name}: ' + ', '.join(f'{k}={labels(v)}' for k, v in block.items()))
    if roles['substitute']:
        lines.append('  substitute: ' + ', '.join(
            f'{seen}->{used}' for seen, used in roles['substitute'].items()))
    return '\n'.join(lines)


def setting(params, assignment):
    """Return ``params`` with one ``KEY=VALUE`` (``run_task --set``) applied: a key it already has.

    KEY may be dotted into a block (``docking.berth=1.4``); VALUE is read as YAML, so
    ``false``, ``3`` and ``[1, 2]`` are what they look like. A key the task does not
    have is refused: a typo must not run with the default.
    """
    import yaml
    key, sep, text = assignment.partition('=')
    if not sep or not key:
        raise ValueError(f'--set {assignment!r}: KEY=VALUE')
    *path, last = key.split('.')
    params = dict(params)
    block = params
    for part in path:
        if not isinstance(block.get(part), dict):
            raise KeyError(f'--set {key}: no block {part!r}')
        block[part] = dict(block[part])
        block = block[part]
    if last not in block:
        raise KeyError(f'--set {key}: not a setting of this task ({", ".join(sorted(block))})')
    block[last] = yaml.safe_load(text)
    return params


def from_mission(task, mission):
    """Return one task's params from a loaded mission: as the mission runs it, alone.

    Its block (its own YAML under the mission's), with the mission's search settings
    and capabilities, as trees/mission.py hands them; its ``time_limit`` bounds the run.
    """
    if task not in mission:
        raise KeyError(f"{task} is not one of this mission's tasks {mission['tasks']}")
    params = dict(mission[task])
    if 'time_limit' in params:  # the mission's limit for it, not the task YAML's own
        params['timeout'] = params['time_limit']
    params['search'] = {**(mission.get('search') or {}), 'task': task,
                        **(params.get('search') or {})}
    params['capabilities'] = mission.get('capabilities') or {}
    for key in ('runner', 'conditions', 'map_frame', 'profile', SUBSTITUTE):
        if key in mission:
            params.setdefault(key, mission[key])
    return params


def read(path):
    """Parse one YAML with the package's strict loader (an empty file is {})."""
    return load_strict(Path(path).read_text(encoding='utf-8'), path) or {}


def overlay(base, top, source, at=''):
    """Return ``base`` with ``top`` merged in key by key; a key ``base`` lacks is an error."""
    merged = dict(base)
    for key, value in top.items():
        if key not in base:
            raise KeyError(f'{source}: {at}{key} is not a mission key')
        merged[key] = (overlay(base[key], value, source, f'{at}{key}.')
                       if isinstance(value, dict) and isinstance(base[key], dict) else value)
    return merged


def timeslot(params):
    """Set the mission's ``timeout`` from its ``timeslot``: slot_s less setup_reserve_s.

    The slot is the competition's (900 s); set-up, launch and recovery come off it first.
    The exit reserve, each task's admission and its own limit all count from this budget.
    A mission with neither takes mission.yaml's timeslot, the one the competition sets.
    """
    if 'timeslot' in params and 'timeout' in params:
        raise KeyError('a mission has a timeslot or a timeout, not both')
    if 'timeout' in params:
        return params
    slot = params.get('timeslot') or read(config_path('mission.yaml'))['timeslot']
    budget = float(slot['slot_s']) - float(slot['setup_reserve_s'])
    if budget <= float(params.get('exit_reserve', 0.0)):
        raise ValueError(f'timeslot leaves {budget:.0f} s: no more than the exit reserve')
    return {**params, 'timeout': budget}
