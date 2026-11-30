# mhseals_nav

### Overview

The boat's autonomy: localization (MAVROS and two EKFs), perception (camera and lidar objects), Nav2 and the RoboBoat
task trees. It runs the same on the boat and in the [CRANE](https://github.com/1unarzDev/crane_sim) simulator. The
thrusters are [mhseals_hardware](https://github.com/MHSeals/mhseals_hardware).

### Usage

```bash
astro up                      # localization, perception and drive, each on its host
astro up nav                  # Nav2 on the boat computer
astro task --task nav_channel # run one task tree
astro trial line --scale 0.5  # drive a 10 m out-and-back through Nav2 and print its metrics
astro rtk status              # RTK fix, satellites and correction source
```

Without astro, `ros2 launch mhseals_nav device.launch.py device:=PROFILE [only:=a,b]` starts one computer's parts.
Profiles live in `config/devices/` (`odroid`, `jetson`, `operator`, `sim`); `ros2 run mhseals_nav device_parts`
lists what each part does.

### Tasks

The RoboBoat tasks are [py_trees](https://py-trees.readthedocs.io) behaviour trees in `mhseals_nav/tasks/`, on top of
Nav2. Nav2 decides how to drive; the task trees decide what to do.

| Task | What it does |
| --- | --- |
| `nav_channel` | Through two red/green pole gates |
| `follow_path` | Through the chain of small red/green buoys, counting the yellow ones |
| `docking` | Finds the banner of the day, picks an empty bay under it and backs out after holding |
| `speed_challenge` | Through the gate, around the blue mark and back |
| `return_home` | Back through the black-buoy gate by the start |
| `mission` | All of them in order, each under a time limit |

```bash
ros2 run mhseals_nav run_task --list
astro task --task speed_challenge --params config/tasks/mission_2026.yaml
```

When a task's objects aren't in sight it searches instead of waiting, and a boat Nav2 can't move gets backed off or
nudged clear.

### Development

Develop inside the [astro_dock](https://github.com/1unarzDev/astro_dock) container. From the workspace root:

```bash
colcon build --symlink-install --packages-select mhseals_nav mhseals_hardware
source install/setup.bash
python3 -m pytest -q src/mhseals_nav/test   # ROS-only tests skip on a host
```

Tuning is in `config/`, frames in `description/` and Nav2 behaviour trees in `mhseals_nav/behavior_trees/`.
