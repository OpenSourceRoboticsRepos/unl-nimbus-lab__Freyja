# CLAUDE.md

## What this is

Freyja (Shankar, Elbaum, Detweiler, ICRA 2021) is a ROS 1 high-level flight stack for multirotors:
a state manager (motion capture / GPS / RTK / camera to one state vector), an LQR position controller
with a Kalman bias estimator (the "LQG" part: estimates and cancels constant acceleration
disturbances such as wind), a waypoint manager that turns discrete waypoints into smooth references,
and autopilot handlers (ArduPilot/PX4 via mavros, AscTec). The output is a `[roll, pitch, yaw-rate,
thrust]` command for an onboard attitude controller.

## Packages

- `state_manager/` - `state_manager_node`; `~state_source` = vicon | apm | asctec | onboard_camera.
  Vicon input is `geometry_msgs/TransformStamped` (ENU), mapped to NED (n,e,d) = (y,x,-z), yaw -> -yaw.
  Median/Gauss/LWMA filters on position and finite-difference velocity. Publishes `/current_state`.
- `lqg_controller/` (catkin package `lqg_control`) - `lqg_control_node` (`lqr_control_bias.cpp` +
  `bias_estimator.cpp`): 7-state LQR (pos, vel, yaw) with gains hard-coded from Matlab, publishes
  `/rpyt_command` (`freyja_msgs/CtrlCommand`, thrust in N) and `/controller_debug`.
  `bias_compensation` = on | off | auto (auto: enabled by the `/set_bias_compensation` service).
  Also `lqr_vel_ctrl_node` (velocity-only). Note the launch file refers to pkg `lqr_control` for it,
  which does not exist (package is `lqg_control`), so `use_velctrl_only:=true` would fail.
- `waypoint_manager/` - `/discrete_waypoint_target` (WaypointTarget, TIME or SPEED mode) ->
  `/reference_state` at 50 Hz.
- `autopilot_handler/apm_handler/` - `/rpyt_command` -> mavros attitude target; needs mavros
  (`-DNO_PIXHAWK=ON` skips it).
- `freyja_examples/` - `temporal_provider_node` (hover, circle1/2/3 references), `waypoint_provider.py`.
- `freyja_msgs/`, `freyja_configfiles/` (mavros config/launch for the Nimbus vehicles).
- `freyja_controller.launch` (repo root) - launches everything; args `autopilot`, `vicon_topic`,
  `total_mass`, `use_waypoint_handler`, `bias_compensation`, `use_examples`, `example_number`, ...

## Build

Catkin workspace, ROS Noetic works (originally Kinetic/Melodic): clone into `<ws>/src/`, install
Eigen, `cmake_modules`, `tf`, `mavros`, then `catkin_make`.

## Docker (added for replication)

- `Dockerfile` - `ros:noetic-ros-base-focal`, mavros from apt, `catkin_make -j3`, non-root user.
- `docker/` is a small catkin package `freyja_demo`:
  - `freyja_sim.py` - point-mass multirotor with first-order attitude lag, drag and optional constant
    wind force; consumes `/rpyt_command`, publishes a Vicon-like pose at 100 Hz; logs ground-truth
    vs `/reference_state`, writes `trace_<scenario>.csv` and prints `[sim] METRICS ...`.
  - `demo.launch` - includes the upstream `freyja_controller.launch` (`autopilot:=sim`, so no
    hardware handler) plus the simulator and, for the waypoint scenario, the upstream waypoint provider.
  - `run_demo.sh` - runs hover, circle (circle1), waypoint (10 m climb, TIME mode), wind_off and
    wind_on (1 m/s^2 wind, bias compensation off/on), checks thresholds, prints `[demo] RESULT: PASS|FAIL`.

```bash
docker build --progress=plain -t freyja:demo .
docker run --rm --cpus=3 freyja:demo                        # all scenarios, ~3 min
docker run --rm freyja:demo /freyja/docker/run_demo.sh wind_on
docker run --rm -e DEMO_OUT=/out -v "$PWD/out":/out freyja:demo   # keep CSV traces
```

ROS 1: each container runs its own roscore, so parallel containers do not interfere.
