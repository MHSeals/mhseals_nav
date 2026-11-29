"""Merge measured limits with the current navigation parameters at launch."""
from copy import deepcopy
import logging
import math
from math import isfinite
import os
from pathlib import Path
import sys

import yaml

from .layers import deep_merge, StrictOverlayLoader

log = logging.getLogger(__name__)


def load_overlay(path, *, strict=False):
    """Read an optional overlay; strict mode rejects invalid existing documents."""
    try:
        text = Path(path).expanduser().read_text()
        data = yaml.load(text, Loader=StrictOverlayLoader if strict else yaml.SafeLoader)
        if data is None and (not strict or yaml.compose(text) is None):
            data = {}
    except FileNotFoundError:
        return {}
    except (OSError, ValueError, yaml.YAMLError) as error:
        if strict:
            raise ValueError(f'Invalid overlay {path}: {error}') from error
        log.error('Ignoring overlay %s: %s', path, error)
        return {}
    if not isinstance(data, dict):
        if strict:
            raise ValueError(f'Invalid overlay {path}: root must be a mapping')
        log.error('Ignoring overlay %s: root is %s, not a mapping', path, type(data).__name__)
        return {}
    return data


def valid_numbers(controller, follow):
    """Raise ValueError unless the values derived() computes from are numbers and the frequency is positive."""
    values = {'controller_frequency': controller.get('controller_frequency', 1)}
    for key in ('vx_max', 'time_steps', 'model_dt', 'vx_std', 'vy_std', 'wz_std', 'vy_max', 'wz_max'):
        if key in follow:
            values[key] = follow[key]
    for key, value in values.items():
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'{key} = {value!r}: not a number, the derived limits follow it')
    if values['controller_frequency'] <= 0:
        raise ValueError('controller_frequency must be positive, the derived limits follow it')


def mppi_controller(controller, *, legacy=False):
    """Select the supported MPPI contract by plugin identity, not instance name."""
    selected = controller.get('controller_plugins', list(controller))
    matches = []
    for name in selected:
        config = controller.get(name)
        if not isinstance(config, dict):
            continue
        plugin = config.get('plugin')
        if (plugin == 'nav2_mppi_controller::MPPIController'
                or (plugin == 'nav2_rotation_shim_controller::RotationShimController'
                    and config.get('primary_controller') ==
                    'nav2_mppi_controller::MPPIController')):
            matches.append(name)
    if len(matches) > 1:
        raise ValueError('multiple MPPI controllers require an explicit smoother binding')
    if matches:
        return matches[0]
    # Keep the historical pure helper's plugin-free fixtures supported. An
    # explicit non-MPPI plugin never receives these MPPI parameter derivations.
    follow = controller.get('FollowPath')
    if legacy and isinstance(follow, dict) and 'plugin' not in follow:
        return 'FollowPath'
    return None


RPP = 'nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController'


def limits_controller(controller):
    """The controller the limits (vx_max .. az_max) bind: the MPPI one, else a Regulated Pure Pursuit one
    that states them (vx_max).

    RPP ignores the limit keys themselves; the launch derives its rotate-to-heading rate, its angular
    accel and its speed from them, as for the rotation shim. An RPP block without them is left alone."""
    name = mppi_controller(controller, legacy=True)
    if name is not None:
        return name
    matches = [name for name in controller.get('controller_plugins', [])
               if isinstance(controller.get(name), dict) and controller[name].get('plugin') == RPP
               and 'vx_max' in controller[name]]
    return matches[0] if len(matches) == 1 else None


def derived(config, original=None):
    """Return config with the values that follow from others recomputed.

    The smoother passes what MPPI may command, the rotation shim and the behavior server turn no faster than it, MPPI
    advances one model_dt per control cycle, and the plan must reach the whole horizon. original is the
    current tuning whose prune_distance is a floor. Raises ValueError when a FollowPath limit those sections take is
    missing or a value they follow is not a number.
    """
    result = deepcopy(config)
    controller = result.get('controller_server', {}).get('ros__parameters', {})
    name = limits_controller(controller)
    if name is None:
        return result
    follow = controller[name]
    original = (original or config)['controller_server']['ros__parameters'].get(name, {})
    valid_numbers(controller, follow)
    if follow.get('plugin') == RPP:
        follow['desired_linear_vel'] = min(follow.get('desired_linear_vel', follow['vx_max']), follow['vx_max'])
    elif 'controller_frequency' in controller:
        follow['model_dt'] = round(1 / controller['controller_frequency'], 6)
    # Sampling noise above an axis limit would clip most samples.
    for axis in ('vx', 'vy', 'wz'):
        if f'{axis}_std' in follow and f'{axis}_max' in follow:
            follow[f'{axis}_std'] = min(follow[f'{axis}_std'], follow[f'{axis}_max'])
    if all(key in follow for key in ('vx_max', 'time_steps', 'model_dt')):
        follow['prune_distance'] = max(original.get('prune_distance', 0.), round(
            1.2 * follow['vx_max'] * follow['time_steps'] * follow['model_dt'], 2))
    # FollowPath is the one velocity source: the shim, the smoother and the behavior server
    # are held to the rates MPPI is held to, and the base YAML carries no copy of them.
    targets = []
    if follow.get('plugin') in ('nav2_rotation_shim_controller::RotationShimController', RPP):
        targets += [(follow, 'rotate_to_heading_angular_vel', 'wz_max'),
                    (follow, 'max_angular_accel', 'az_max')]
    smoother = result.get('velocity_smoother', {}).get('ros__parameters')
    if smoother is not None:
        targets += [(smoother, 'max_velocity', ('vx_max', 'vy_max', 'wz_max')),
                    (smoother, 'min_velocity', ('vx_min', '-vy_max', '-wz_max')),
                    (smoother, 'max_accel', ('ax_max', 'ay_max', 'az_max')),
                    (smoother, 'max_decel', ('ax_min', '-ay_max', '-az_max'))]
    behavior = result.get('behavior_server', {}).get('ros__parameters')
    if behavior is not None:
        targets += [(behavior, 'max_rotational_vel', 'wz_max'),
                    (behavior, 'rotational_acc_lim', 'az_max')]

    def limit(name):
        sign, name = (-1, name[1:]) if name[0] == '-' else (1, name)
        value = follow.get(name)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f'FollowPath.{name}: required number, the derived limits follow it')
        return sign * value
    for section, key, source in targets:
        section[key] = [limit(name) for name in source] if isinstance(source, tuple) else limit(source)
    # A recovery's own reverse (recovery_vx_min, FollowPath's key) widens only the smoother's floor:
    # MPPI stays held to vx_min, and a value above vx_min never narrows it.
    recovery = follow.get('recovery_vx_min')
    if smoother is not None and isinstance(recovery, (int, float)) and not isinstance(recovery, bool):
        smoother['min_velocity'][0] = min(smoother['min_velocity'][0], recovery)
    return result


def warn_overridden(limits, result, path=()):
    """Log each overlay value that the merge or derivation replaced with another."""
    for key, value in limits.items():
        if isinstance(value, dict):
            warn_overridden(value, result.get(key, {}), path + (key,))
        elif result.get(key) != value:
            log.warning('Overlay %s = %r is overridden to %r (derived from other limits or capped by the base)',
                        '.'.join(path + (key,)), value, result.get(key))


def wrong_sign(default, value):
    """True when value is on the other side of zero than default; zero only fits a default that is <= 0 (a minimum)."""
    return value * default < 0 or (default > 0 and value == 0)


def typed_like(base, limits, path=(), keep_sign=True):
    """Copy of limits with ints widened to float where base holds a float.

    Non-numbers, non-finite values and values whose sign differs from the base
    (or is zero where the base is positive) are dropped, so the base value stays.

    keep_sign=False skips the sign check for parameters that may be negative.

    Where base holds an int, an integral float becomes an int and any other
    non-integer is dropped.

    Nav2 rejects a params file whose parameter changes type, so a hand-edited
    `vx_max: 1` must not reach it as an integer.
    """
    result = {}
    for key, value in limits.items():
        default = base.get(key) if isinstance(base, dict) else None
        if isinstance(value, dict):
            result[key] = typed_like(default, value, path + (key,), keep_sign)
        elif isinstance(default, float) and not isinstance(default, bool):
            if isinstance(value, bool) or not isinstance(value, (int, float)):
                log.error('Ignoring overlay %s = %r: not a number', '.'.join(path + (key,)), value)
                continue
            if not isfinite(value) or (keep_sign and wrong_sign(default, value)):
                log.error('Ignoring overlay %s = %r: not finite or out of range', '.'.join(path + (key,)), value)
                continue
            result[key] = float(value)
        elif isinstance(default, int) and not isinstance(default, bool):
            if isinstance(value, float) and isfinite(value) and value == int(value):
                value = int(value)
            if isinstance(value, bool) or not isinstance(value, int):
                log.error('Ignoring overlay %s = %r: not an integer', '.'.join(path + (key,)), value)
                continue
            result[key] = value
        else:
            result[key] = value
    return result


def validate_ceilings(ceilings):
    """Ceilings must map names to positive finite numbers: a NaN, zero or text bound fails."""
    if not isinstance(ceilings, dict):
        raise ValueError('ceilings: expected mapping')
    for key, value in ceilings.items():
        if (isinstance(value, bool) or not isinstance(value, (int, float))
                or not isfinite(value) or value <= 0):
            raise ValueError(f'ceilings.{key}: required positive finite number, got {value!r}')
    return ceilings


def load_ceilings(path):
    """
    Strictly load and validate config/nav2_ceilings.yaml.

    A missing file would lift every bound.
    """
    if not Path(path).is_file():
        raise FileNotFoundError(f'Navigation ceilings file not found: {path}')
    return validate_ceilings(load_overlay(path, strict=True))


def within_ceilings(ceilings, limits, path=(), strict=False):
    """
    Copy of limits without the values whose magnitude is above their `ceilings` entry.

    A value is bounded by the `ceilings` entry of the same key name.

    ceilings maps a limit name (vx_max, az_max, and the magnitude of vx_min, ax_min, ...) to the
    most the boat may be told, so a typo like 5.0, -5.0 or 1e6 cannot reach the controller:
    strict raises, otherwise the value is dropped and the base kept.
    """
    result = {}
    for key, value in limits.items():
        if isinstance(value, dict):
            result[key] = within_ceilings(ceilings, value, path + (key,), strict)
        elif (key in ceilings and isinstance(value, (int, float)) and not isinstance(value, bool)
              and abs(value) > ceilings[key]):
            location = '.'.join(path + (key,))
            if strict:
                raise ValueError(
                    f'{location} = {value!r}: magnitude above the ceiling {ceilings[key]!r}')
            log.error('Ignoring overlay %s = %r: magnitude above the ceiling %r',
                      location, value, ceilings[key])
        else:
            result[key] = value
    return result


def merge_limits(base, limits, ceilings):
    """
    Overlay limits onto base, recompute derived keys and warn about overlay values that did not stick.

    ceilings (config/nav2_ceilings.yaml) bounds the overlay's maxima; {} bounds nothing.
    """
    limits = within_ceilings(ceilings, typed_like(base, limits))
    result = deep_merge(deepcopy(base), limits)
    controller = result.get('controller_server', {}).get('ros__parameters', {})
    name = limits_controller(controller)
    follow = controller.get(name)
    original = base.get('controller_server', {}).get('ros__parameters', {}).get(name)
    if isinstance(original, dict) and isinstance(follow, dict) and 'vx_min' in original and 'vx_min' in follow:
        follow['vx_min'] = max(original['vx_min'], follow['vx_min'])
    result = derived(result, base)
    warn_overridden(limits, result)
    return result


def validate_navigation_overlay(base, overlay, path=()):
    """
    Reject malformed requested values before deriving or constructing Nav2 nodes.

    The selected base is the supported parameter structure. This does not claim
    upstream dynamic-parameter support or infer undocumented enum options.
    """
    if not isinstance(overlay, dict):
        raise ValueError(f"{'.'.join(path)}: expected mapping")
    for key, value in overlay.items():
        location = '.'.join((*path, str(key)))
        if key not in base:
            raise ValueError(f'{location}: unknown parameter in selected base')
        default = base[key]
        if isinstance(default, dict):
            validate_navigation_overlay(default, value, (*path, str(key)))
        elif isinstance(default, bool):
            if not isinstance(value, bool):
                raise ValueError(f'{location}: expected boolean')
        elif isinstance(default, (int, float)):
            if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value):
                raise ValueError(f'{location}: expected finite number')
            if isinstance(default, int) and value != int(value):
                raise ValueError(f'{location}: expected integer')
            if wrong_sign(default, value):
                raise ValueError(f'{location}: out of range')
            if key == 'waypoint_pause_duration' and value < 0:
                raise ValueError(f'{location}: must be nonnegative')
            if key == 'mode' and path and path[-1] == 'PathAngleCritic' and value not in (0, 1, 2):
                raise ValueError(f'{location}: expected mode 0, 1 or 2')
            if len(path) >= 2 and path[-2] == 'deadband_velocity' and value < 0:
                raise ValueError(f'{location}: deadband must be nonnegative')
        elif isinstance(default, list):
            if not isinstance(value, list):
                raise ValueError(f'{location}: expected list')
            # Motion vectors have a fixed axis count; plugin lists remain variable.
            if key in ('max_velocity', 'min_velocity', 'max_accel', 'max_decel', 'deadband_velocity'):
                if len(value) != 3:
                    raise ValueError(f'{location}: expected three axes')
            if default:
                for index, item in enumerate(value):
                    template = default[min(index, len(default) - 1)]
                    validate_navigation_overlay(
                        {'item': template}, {'item': item}, (*path, str(key), str(index)))
        elif isinstance(default, str):
            if not isinstance(value, str):
                raise ValueError(f'{location}: expected string')
            # Nav2 velocity smoother's documented closed/open feedback contract.
            if key == 'feedback' and value not in ('OPEN_LOOP', 'CLOSED_LOOP'):
                raise ValueError(f'{location}: expected OPEN_LOOP or CLOSED_LOOP')


def validate_navigation_base(base):
    """Validate required controller structure before compiling a new scope."""
    controller = base.get('controller_server')
    if not isinstance(controller, dict):
        raise ValueError('controller_server: required mapping')
    controller = controller.get('ros__parameters')
    if not isinstance(controller, dict):
        raise ValueError('controller_server.ros__parameters: required mapping')
    frequency = controller.get('controller_frequency')
    if (isinstance(frequency, bool) or not isinstance(frequency, (int, float))
            or not isfinite(frequency) or frequency <= 0):
        raise ValueError('controller_frequency: required positive finite number')
    validate_navigation_overlay(base, base)
    name = mppi_controller(controller)
    follow = controller.get(name)
    if follow is not None:
        if not isinstance(follow, dict):
            raise ValueError('FollowPath: expected mapping')
        for key in ('vx_max', 'vy_max', 'wz_max', 'vx_std', 'vy_std', 'wz_std',
                    'time_steps', 'model_dt'):
            value = follow.get(key)
            if (isinstance(value, bool) or not isinstance(value, (int, float))
                    or not isfinite(value) or value < 0):
                raise ValueError(f'FollowPath.{key}: required nonnegative finite number')
        if follow['time_steps'] <= 0 or int(follow['time_steps']) != follow['time_steps']:
            raise ValueError('FollowPath.time_steps: required positive integer')


def validated_merge_limits(base, limits, ceilings):
    """Validate, refuse values beyond the ceilings, then lower."""
    validate_navigation_overlay(base, limits)

    def normalized(template, value):
        if isinstance(value, dict):
            return {key: normalized(template[key], item) for key, item in value.items()}
        if isinstance(value, list) and template:
            return [normalized(template[min(index, len(template) - 1)], item)
                    for index, item in enumerate(value)]
        if isinstance(template, float):
            return float(value)
        if isinstance(template, int) and not isinstance(template, bool):
            return int(value)
        return value
    ceilings = validate_ceilings(ceilings)
    return lower_navigation(base, within_ceilings(ceilings, normalized(base, limits), strict=True))


def lower_navigation(base, explicit):
    """
    Pure canonical lowering; explicit derived assignments must agree.

    Optional smoother sections and plugin maps retain the selected base shape.
    Only the supported FollowPath closure is bound; unrelated plugin maps are
    independent inputs. The smoother, shim and behavior-server rotational
    limits are absent from the base, so the overlay validation refuses them.
    """
    result = merge_limits(base, explicit, {})     # explicit is already within the ceilings
    controller = explicit.get('controller_server', {}).get('ros__parameters', {})
    output_controller = result.get('controller_server', {}).get('ros__parameters', {})
    name = limits_controller(output_controller)
    follow = controller.get(name, {})
    lowered = output_controller.get(name, {})
    bound = ('model_dt', 'vx_std', 'vy_std', 'wz_std', 'prune_distance')
    for key in bound:
        if key in follow and follow[key] != lowered.get(key):
            raise ValueError(f'FollowPath.{key}: conflicts with canonical lowering')
    return result


def hardware_state_path():
    """The hardware state file astro apply writes: $MHSEALS_HARDWARE_CONFIG, else ~/.config/mhseals/hardware.yaml."""
    return Path(os.environ.get('MHSEALS_HARDWARE_CONFIG') or '~/.config/mhseals/hardware.yaml').expanduser()


def clip_to_ceilings(limits, ceilings, where='nav2_limits', source='nav2_ceilings.yaml'):
    """limits (a state_limits overlay) with each value above its ceiling clipped to it, by magnitude.

    One warning line names every clipped value: the boat keeps moving, at the ceiling.
    """
    clipped, out = [], deepcopy(limits)
    for section in out.get('controller_server', {}).get('ros__parameters', {}).values():
        for key, value in section.items():
            if key in ceilings and abs(value) > ceilings[key]:
                section[key] = math.copysign(float(ceilings[key]), value)
                clipped.append(f'{key} {value:g}->{section[key]:g}')
    if clipped:
        print(f'WARNING {where} above {source}, clipped: ' + ', '.join(clipped), file=sys.stderr, flush=True)
    return out


def state_limits(base, path=None):
    """Nav2 limits from the state file's ``characterization.nav2_limits`` as an overlay of ``base``.

    nav2_limits is ``{velocity: [vx, vy, wz], acceleration: [ax, ay, az]}`` (positive magnitudes);
    acceleration also bounds braking (ax_min, ay_min). A missing file or key gives {}: the base's
    own limits (nav2_params.yaml) stay. A malformed value raises ValueError naming the file.
    """
    path = Path(path).expanduser() if path else hardware_state_path()
    limits = ((load_overlay(path, strict=True).get('characterization') or {}).get('nav2_limits')
              if path.is_file() else None)
    if not limits:
        return {}
    follow = {}
    for key, names in (('velocity', ('vx_max', 'vy_max', 'wz_max')), ('acceleration', ('ax_max', 'ay_max', 'az_max'))):
        values = limits.get(key) if isinstance(limits, dict) else None
        if (not isinstance(values, list) or len(values) != 3 or any(
                isinstance(v, bool) or not isinstance(v, (int, float)) or not isfinite(v) or v <= 0 for v in values)):
            raise ValueError(f'{path}: characterization.nav2_limits.{key} must be three positive numbers')
        follow.update(zip(names, (float(v) for v in values)))
    follow.update(ax_min=-follow['ax_max'], ay_min=-follow['ay_max'])
    controller = base['controller_server']['ros__parameters']
    name = limits_controller(controller)
    if name is None:
        raise ValueError('nav2_limits: the base has no MPPI or Regulated Pure Pursuit controller to limit')
    follow = {key: value for key, value in follow.items() if key in controller[name]}
    return {'controller_server': {'ros__parameters': {name: follow}}}
