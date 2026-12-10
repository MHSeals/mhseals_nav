# Getting started: the boat in the simulator

This guide takes you from nothing to a simulated Blastoise running our autonomy, in four steps. You then change its
behaviour trees and Nav2 settings and watch the result. The commands are the ones you'll use on the real boat, so
everything here carries over.

Needs: Linux (Ubuntu 22.04+ or similar) with Docker. A GPU helps, and integrated graphics work at low quality.
Windows: the simulator installs (below), but the team stack needs Linux or WSL2.

## 1. Install

**The simulator (crane)** is the prebuilt player plus the `crane` command. You don't need Unity or a clone:

```bash
curl -fsSL https://github.com/1unarzDev/crane_sim/releases/download/v0.3.0/install.sh | bash -s -- --release --version 0.3.0
```

On Windows (PowerShell): `$env:CRANE_VERSION='0.3.0'; irm https://github.com/1unarzDev/crane_sim/releases/download/v0.3.0/install.ps1 | iex`

**The team's software (astro)** is the workspace container, the `astro` command, and our repos (this one,
mhseals_hardware, tether):

```bash
git clone --recurse-submodules https://github.com/1unarzDev/astro_dock.git ~/astro_dock && cd ~/astro_dock \
  && ./hw.sh profile sync https://github.com/MHSeals/mhseals_profile.git \
  && ./setup.linux.sh --robot sim --components docker,gpu,devtools,compose,repos \
  && tools/bin/astro start
```

`setup.linux.sh` asks before each stage (`--dry-run` shows them first). `astro start` opens a shell in the
container, where you build once with `colcon build --symlink-install`. Open a new terminal afterwards so
`~/.local/bin` is on your PATH, then check with `crane doctor`.

## 2. Start the sim with our stack

```bash
astro use sim                      # a terminal that talks to the simulator instead of a boat
astro sim up --display window      # the 3-D world plus our layers: sensors, localization, perception, drive, Nav2
```

The sim runs on a private ROS domain on this machine only, so it can never reach a real boat.

## 3. Run a task

```bash
astro task --task nav_channel --params config/tasks/mission_2026.yaml
astro task --task mission --params config/tasks/mission_2026.yaml      # the whole run, about 12 min
crane sim reset            # put the boat back at the start between runs (stop the task first)
```

Use `mission_2026.yaml`: the sim builds the **2026** course. `mission_crane.yaml` is for the old 2025 course. On
the 2026 course its fixed positions are wrong and the boat circles looking for buoys.

## 4. Change things and see what happens

| You change | File | Takes effect |
| --- | --- | --- |
| How Nav2 drives to a goal: recoveries, replanning | `behavior_trees/nav_to_pose.xml` (BehaviorTree.CPP XML) | The next goal: just run the task again |
| Nav2 tuning: speeds, inflation, controller | `config/nav2_params.yaml` | After `crane sim restart nav` |
| What a task does: its steps, searches, gates | `mhseals_nav/tasks/trees/*.py` (py_trees) and `config/tasks/<task>.yaml` | The next `astro task` |
| One setting for one run | `astro task --task nav_channel --set KEY=VALUE` | That run |

Try these:
1. In `nav_to_pose.xml`, cut the number of recoveries and run `nav_channel`. Does it still get through when it
   clips a buoy?
2. In `nav2_params.yaml`, halve the controller's max speed, then `crane sim restart nav`, then run `nav_channel`
   again and compare the time.
3. In `config/tasks/nav_channel.yaml`, change how far it searches before giving up.

`astro help` lists every command, with a form to fill in its options.

## tether: the boat's named pins

[tether](https://github.com/1unarzDev/tether) names every output wire on the boat (`thruster_fl`,
`thruster_power`, ...) and knows the safe value of each. In the sim the same names live on a virtual board, so what
you do here is what you'd do on the boat.

```bash
astro tether show                      # the pin map: names, board pins, kinds
astro tether check                     # can every pin be driven here, and who holds each
astro tether free                      # stop the drive layer, which holds the thrusters
astro tether test thruster_fl 1700 5   # one thruster at 1700 us for 5 s: the sim boat turns
crane sim restart ros                  # bring the drive layer back
```

Only one program holds a pin at a time. "held by thruster_pwm_node" means the drive layer is running. That's the
safety rule on the real boat too. Pin edits made in the sim (`astro tether set`) go to the sim's own layer,
never to the boat's map. That's on purpose. What's left to do: `src/tether/docs/critique-2026-12.md`.

## hydroid: characterizing the boat

[hydroid](https://github.com/1unarzDev/hydroid) drives short manoeuvres, fits a model of the boat, and reports its
corrections: drift at rest, thruster imbalance, speed limits. Stop the speed controller first: it and hydroid
both command `/cmd_vel_effort`.

```bash
astro on sim 'pkill -INT -f "[c]alibrated_velocity_controller"'
astro on sim 'cd ~/roboboat_ws/src/hydroid && hydroid check --vehicle descriptions/omni_boat'
astro on sim 'cd ~/roboboat_ws/src/hydroid && hydroid run quick --vehicle descriptions/omni_boat'   # about 10 min
crane sim restart ros      # the controller back
```

It writes a card (what it found, in plain words) and an astro result. Today `astro apply` of that result writes the
decoupling and the speed limits. The drift trim it reports (the boat creeping at rest) is reported but not applied
yet.

## When something is off

- `crane sim status` shows what's running and where the logs are. `crane sim logs` shows the errors.
- The boat is far off the course, or the odometry looks wrong: stop the task, then `crane sim reset`. If that
  doesn't fix it, run `astro sim down` then `astro sim up`.
- `astro task` refuses ("a human had control"): the mux is on manual or hold. Release the keys, or check
  `astro status`.
