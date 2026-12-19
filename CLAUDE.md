# CLAUDE.md

## What this is

Code for the IROS 2023 paper "Hybrid Map-Based Path Planning for Robot Navigation in
Unstructured Environments" (Liu, Chen, Xiao, Lin, Zheng, Lu; arXiv 2303.05304).
A ROS 1 (catkin) workspace with three packages under `src/`:

- `path_planner` (catkin package name `Thybrid_astar`): T-Hybrid A*, a Hybrid A*
  (after Karl Kurzer's implementation) whose node expansion reads a terrain file and
  rejects nodes in 2D (impassable) voxels or whose projected pitch / roll / roughness
  exceed thresholds; the remaining cost is scaled by `(1 - traversability) * traverPenality`.
- `terrain_analysis`: offline terrain assessment of a point-cloud map that writes the
  hybrid map (`src/data/terrainData.txt`: `ID static_traversability roughness nx ny nz`
  per 0.3 m voxel, ID = x + y * 90) and coloured clouds; plus point-cloud helpers.
- `read_pcd`: publishes the coloured clouds and converts a PCD to an occupancy grid.

Bundled data: `src/data/terrainData.txt` (4054 voxels, 2396 of them 2D/impassable),
`src/path_planner/maps/map.pgm` (83 x 53 cells at 0.3 m, entirely free), the clouds
under `src/*/cloud/`. The paper's Mars-like dataset map is not bundled.

## Build

catkin workspace, ROS Noetic (or Melodic), PCL, OMPL, map_server:

    catkin_make -j3

On Noetic, PCL 1.10 needs C++14 while `path_planner/CMakeLists.txt` forces `-std=c++11`,
and `find_location*.cpp` miss boost thread includes; the Dockerfile works around both
without editing sources.

## Run

All sources hard-code `/home/nubot/T-Hybrid-planner/...` (terrain file, clouds).
Upstream: `roslaunch Thybrid_astar path_plan_nubot.launch` (planner, tf broadcaster,
map_server, RViz), then set start (`/initialpose`) and goal (`/move_base_simple/goal`)
in RViz. Outputs: `/path` (raw) and `/sPath` (smoothed) `nav_msgs/Path`, plus
"TIME in ms" on stdout. Parameters live in `src/path_planner/include/constants.h`.

## Architecture

`main.cpp` -> `Planner` (`planner.cpp`): subscribes map/start/goal, calls
`Algorithm::hybridAStar` (`algorithm.cpp`, terrain check inside the expansion loop,
up to 80000 iterations, goal test = within 1 cell, Dubins shot not used), then
`Smoother` (Voronoi-based, uses only the occupancy map) and `Path` publishers.
`mypcl.h::Car_Angle` projects the robot heading onto the voxel normal to get pitch/roll.

## Docker (replication)

- `Dockerfile`: `ros:noetic-perception-focal`, fixes the retired snapshots.ros.org apt
  source, builds the workspace at `/home/nubot/T-Hybrid-planner` as user `nubot`.
- `docker/demo/run_demo.bash` (default CMD): headless `docker/demo/demo.launch`
  (no RViz) + `docker/demo/plan_eval.py`, which samples start/goal pairs on the bundled
  hybrid map, plans with T-Hybrid A* and with a 2D-obstacle-only baseline, and scores
  reach, length, time and failure points (the planner's own safety test, ported).
- `docker/cxx14-wrapper.sh`: g++ wrapper rewriting `-std=c++11` to `-std=c++14`.

      docker build --progress=plain -t osrr/nubot-nudt__t-hybrid-planner:demo .
      docker run --rm --cpus=3 -e ROS_DOMAIN_ID=17 osrr/nubot-nudt__t-hybrid-planner:demo
