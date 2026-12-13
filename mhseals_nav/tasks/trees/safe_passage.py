"""RoboBoat 2027 Task 1, Safe Passage (primer p. 15): ENTRY circle, the buoy field, EXIT circle.

Circle the ENTRY buoy clockwise, transit the field passing green to port and red to
starboard (``red_side: starboard``), then circle the EXIT buoy counter-clockwise. Built
from the nav_channel gate run and circle_test's lap. The entry and exit may be the same
class: the exit is the nearest one not circled already. Core tier only: a beacon that
changes colour mid-run (Advanced, Disruptive) is not followed yet.
"""

from mhseals_nav.tasks.behaviours import GateRun, Navigate, Remember, Report
from mhseals_nav.tasks.plans import PlanCircle
from mhseals_nav.tasks.tracks import flat
from py_trees.composites import Sequence


def lap(params, name, labels, clockwise):
    """Plan, reach and drive one full circle of the nearest ``labels`` buoy not yet circled."""
    key = f'{name}_circle'
    return Sequence(f'circle the {name}', memory=True, children=[
        PlanCircle(f'plan the {name} circle', key, flat([labels]), params['circle_radius'],
                   clockwise, points=params['circle_points'], done='circled'),
        Navigate(f'to the {name}', f'{key}_entry', why=f'to the {name} buoy'),
        Navigate(f'{name} first half', key, retries=1, why=f'round the {name} buoy'),
        Navigate(f'{name} second half', f'{key}_rest', retries=1, why=f'round the {name} buoy'),
        Remember(f'{name} circled', 'circled', f'{key}_at'),
        Report(f'report {name}', f'{name}_circled', include=(f'{key}_at',)),
    ])


def build(params):
    from mhseals_nav.tasks.trees import gate_options, look_for
    red, green = params['red'], params['green']
    return Sequence('safe passage', memory=True, children=[
        look_for('find the entry', (params['entry'],), params),
        lap(params, 'entry', params['entry'], True),
        look_for('find the passage', (red, green), params),
        GateRun('through the passage', 'passage', red, green, search=params['search_distance'],
                max_width=params['max_gate_width'], red_side=params['red_side'],
                exclude_radius=params['circle_radius'], **gate_options(params)),
        look_for('find the exit', (params['exit'],), params),
        lap(params, 'exit', params['exit'], False),
    ])
