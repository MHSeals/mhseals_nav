"""Commissioning: find a buoy of the ``mark`` class, circle it, and return to the start.

Only a track the tracker trusts (``trust``: class score and detections) is circled: a
weak ghost of the class never is. The way home ends on the start heading, reached by a
lead-in (interface.Navigator), never by a turn in place.
"""

from mhseals_nav.tasks.behaviours import Navigate, Report, Search
from mhseals_nav.tasks.plans import PlanCircle, PlanHome
from py_trees.composites import Sequence


def build(params):
    """Stage on the near side and navigate two open arcs to complete a lap."""
    if params['circle_radius'] <= 0 or params['circle_points'] < 4:
        raise ValueError('circle_radius must be > 0 and circle_points >= 4')
    return Sequence('circle test', memory=True, children=[
        Search(f"find a {params['mark']}", (params['mark'],),
               params['search_distance'], trust=params.get('trust')),
        PlanCircle('plan the circle', 'yellow_circle', (params['mark'],),
                   params['circle_radius'], params['circle_clockwise'],
                   points=params['circle_points'], trust=params.get('trust')),
        Navigate('approach the near side', 'yellow_circle_entry'),
        Navigate('first half of the circle', 'yellow_circle'),
        Navigate('second half of the circle', 'yellow_circle_rest'),
        Report('report lap', 'buoy_circled'),
        PlanHome('plan original pose', 'circle_home'),
        Navigate('back to the original pose', 'circle_home'),
        Report('report home', 'returned_home'),
    ])
