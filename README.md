# mhseals_nav

**New here?** [STUDENTS.md](STUDENTS.md) gets you from nothing to the boat running its tasks in the simulator.

### Overview

The boat's autonomy: localization (MAVROS and two EKFs), perception (camera and lidar objects), Nav2 and the RoboBoat
task trees. It runs the same on the boat and in the [CRANE](https://github.com/1unarzDev/crane_sim) simulator. The
thrusters are [mhseals_hardware](https://github.com/MHSeals/mhseals_hardware).

### Starting the robot

The software comes up in layers, each started with the layers it needs ([`config/layers.yaml`](config/layers.yaml)):

| Layer | Runs on | What it starts | Needs |
| --- | --- | --- | --- |
| `sensors` | boat and camera computers | MAVROS, the ZED, the Velodyne; the sim's bridge | |
| `localization` | boat computer | robot TF and the EKFs | sensors |
| `perception` | camera computer | object tracker and `/perception/costmap` | sensors, localization |
| `drive` | boat computer | [mhseals_hardware](https://github.com/MHSeals/mhseals_hardware)'s thrusters | localization |
| `navigation` | boat computer | Nav2 | localization, perception, drive |
| `mapping` | boat computer | RTAB-Map's `/map`, which nothing navigates by | localization |

```bash
astro up                          # sensors, localization, perception and drive, each on its computer
astro up navigation --with pool   # Nav2 too, and whatever it needs that is down
ros2 launch mhseals_nav bringup.launch.py layers:=drive   # by hand: drive and what it needs on this computer
```

By hand, `deps:=false` starts only the named layers. In the sim (`astro use sim`) the same commands run against
crane_ml's simulator, which runs this package's layers from [`config/crane/mhseals.yaml`](config/crane/mhseals.yaml)
once crane is pointed at it (`stacks: [~/astro_dock/src/mhseals_nav/config/crane]` in `~/.config/crane/crane.yaml`). The remote control always takes over from software through drive's command mux.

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
