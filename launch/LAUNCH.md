# Launching the my_bot simulation

Quick reference for every way to start the simulation. All commands below run **inside
the Docker container** unless stated otherwise.

> Keep this file up to date whenever a launch argument, service or world is added or changed.

## 1. Setup (every new terminal)

From the host, in the `my_bot` folder:

```bash
./docker/run.sh                 # enter the container (creates/starts it if needed)
SOFTWARE_GL=1 ./docker/run.sh   # CPU rendering (only applies when the container is created)
```

Inside the container:

```bash
cd /ws
colcon build --symlink-install --packages-select my_bot    # after changing C++/CMake or adding files
source /opt/ros/jazzy/setup.bash && source /ws/install/setup.bash
```

With `--symlink-install`, edits to existing Python, launch, YAML and world files take
effect without rebuilding. New files need a rebuild.

## 2. Launch arguments (`gazebo.launch.py`)

```bash
ros2 launch my_bot gazebo.launch.py [arg:=value ...]
```

| Argument | Default | Values | What it does |
|---|---|---|---|
| `world` | `box_world.sdf` | a file in `worlds/` | World to load (see section 4) |
| `headless` | `false` | `true` / `false` | `true` runs Gazebo without its GUI window (saves a lot of CPU) |
| `rviz` | `true` | `true` / `false` | `false` skips RViz |
| `use_ekf` | `true` | `true` / `false` | `true` fuses wheel odometry and IMU with robot_localization; `false` uses Gazebo's wheel odometry directly |
| `slam_enable` | `false` | `true` / `false` | Start slam_toolbox (mapping) |
| `nav_enable` | `false` | `true` / `false` | Start Nav2 and the frontier explorer. Also starts SLAM, even if `slam_enable` is `false` |
| `map_mode` | `auto` | `auto` / `new` / `load` | How SLAM treats this world's saved map (see section 5). Only matters when SLAM runs |
| `map_path` | `/ws/src/my_bot/maps/<world name>` | path without extension, or `''` | This world's one saved map: loaded at start-up and updated by saves. `''` disables loading and saving |

Other launch files:

| Launch file | Arguments | Use |
|---|---|---|
| `rsp.launch.py` | `use_sim_time` (default `false`) | Robot state publisher only (robot model, no simulation) |
| `navigation.launch.py` | `params_file` (default `config/nav2_params.yaml`) | Nav2 on its own; normally started by `gazebo.launch.py nav_enable:=true` |

## 3. Common recipes

```bash
# Just the robot in a world, drive it by keyboard
ros2 launch my_bot gazebo.launch.py world:=office_rooms.sdf
ros2 run teleop_twist_keyboard teleop_twist_keyboard      # second terminal

# Manual mapping by keyboard (save with /explore/save_map needs nav_enable, otherwise see section 6)
ros2 launch my_bot gazebo.launch.py world:=office_rooms.sdf slam_enable:=true

# Autonomous exploration (continues this world's saved map if there is one)
ros2 launch my_bot gazebo.launch.py world:=office_rooms.sdf nav_enable:=true
ros2 service call /explore/start std_srvs/srv/Trigger    # second terminal

# Exploration from scratch, ignoring the saved map
ros2 launch my_bot gazebo.launch.py world:=office_rooms.sdf nav_enable:=true map_mode:=new

# Navigate on the finished map without changing it (no explorer); send goals from RViz
ros2 launch my_bot gazebo.launch.py world:=office_rooms.sdf nav_enable:=true map_mode:=load

# Fast benchmark run: no Gazebo window, no RViz
ros2 launch my_bot gazebo.launch.py world:=office_rooms.sdf nav_enable:=true map_mode:=new \
    headless:=true rviz:=false
```

Do not drive by keyboard while Nav2 is driving: both publish velocity commands and fight
each other.

## 4. Worlds (`worlds/`)

| World | Description |
|---|---|
| `box_world.sdf` | Default. A few boxes inside a surrounding wall |
| `maze_test.sdf` | Maze for navigation and exploration tests |
| `office_rooms.sdf` | 15 m x 10 m office: corridor and five furnished rooms. Robot spawns in the corridor at (0, 0). Main exploration benchmark world |
| `empty.world` | Empty world |

## 5. Maps and `map_mode`

Each world has **one saved map**, at `map_path` (default `maps/<world name>.*` in the
package, which is the `catkin_ws` folder on the host, so it survives container restarts):

| File | Contains | Used by |
|---|---|---|
| `<name>.pgm` + `<name>.yaml` | Occupancy grid image | Nav2 map_server / AMCL, viewing |
| `<name>.posegraph` + `<name>.data` | slam_toolbox pose graph and scans | `map_mode` `auto` and `load` |

| `map_mode` | SLAM | Explorer | Saved map |
|---|---|---|---|
| `auto` (default) | Continues the saved map if `<name>.posegraph` exists, otherwise starts empty | Runs; only explores what is still unknown | Updated by every save |
| `new` | Starts with an empty map | Runs | Overwritten by the first save |
| `load` | Localization only on the saved map | Not started | Never changed. Launch fails with an error if there is no saved map |

- In `auto` and `new`, the existing map is copied to `maps/backup/` at start-up, so the
  map from before the session can be restored. Only one backup is kept.
- A loaded map puts the robot at the map's first pose, which is the spawn point.
  The robot must spawn where the map was started.
- After editing a world's `.sdf` (moving furniture), use `map_mode:=new`: the old scans
  would still show the old layout.

## 6. Services

| Service | What it does |
|---|---|
| `/explore/start` | Start autonomous exploration (needs `nav_enable:=true`) |
| `/explore/stop` | Stop exploration and save the map |
| `/explore/save_map` | Save the map now (`.pgm`/`.yaml` and pose graph); the reply says what was saved |

```bash
ros2 service call /explore/start    std_srvs/srv/Trigger
ros2 service call /explore/stop     std_srvs/srv/Trigger
ros2 service call /explore/save_map std_srvs/srv/Trigger
```

The map is saved automatically:

1. when exploration completes,
2. on `/explore/stop`,
3. every `autosave_period` (60 s) while exploring,
4. on Ctrl+C while exploration is running (`.pgm`/`.yaml` only, because slam_toolbox
   stops at the same time),
5. on `/explore/save_map`.

Without the explorer (`slam_enable:=true` only), save directly through slam_toolbox
(the target folder must exist):

```bash
ros2 service call /slam_toolbox/save_map slam_toolbox/srv/SaveMap \
    "{name: {data: '/ws/src/my_bot/maps/my_map'}}"
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
    "{filename: '/ws/src/my_bot/maps/my_map'}"
```

## 7. Configuration files (`config/`)

| File | Contents |
|---|---|
| `explore.yaml` | Explorer: `strategy` (`nbv` or `nearest`), scoring weights, timeouts, autosave |
| `nav2_params.yaml` | Nav2: speeds, controller, planner, costmaps, collision monitor |
| `mapper_params_online_async.yaml` | slam_toolbox: resolution, map update rate, loop closure |
| `ekf.yaml` | robot_localization EKF |
| `view.rviz` | RViz layout |

Bridge topics between Gazebo and ROS are in `parameters/bridge_parameters.yaml`.

## 8. Stopping

- **Ctrl+C** in the launch terminal stops everything (saves the map if exploration is running).
- Leftover Gazebo processes after a crash: `pkill -f "gz sim"` inside the container.
- Stop the container from the host: `docker stop my_bot`.
