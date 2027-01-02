# Bringup adapter launch files

This directory contains per-bringup-kind launch files. They are implementation
details of `arena_robots.bringup.*` classes, not public entry points.

The public entry point is [`launch/standalone.launch.py`](../standalone.launch.py).
Users invoke that file; it selects and includes the appropriate file here based
on the `bringup` argument.

## Files

### `nav2.launch.py`

Internals of `arena_robots.bringup.nav2.Nav2Bringup`. Instantiates a full nav2
stack (map server, AMCL, planner, controller, bt_navigator, lifecycle manager)
in the given namespace. Accepts launch arguments for planner selection
(`planner`, `controller`, `inter_planner`), sim time, costmap frame,
and an optional `arena_env_node` name for map topic remapping (empty
string = no remap, which is the standalone default). The companion
`env_namespace` arg (the env-root namespace, e.g. `/arena/env_0`) is
plumbed through identically and is used for env-intrinsic topics that do
not live under `arena_env_node`, such as `door_mask` for
`nav2_mask_overlay_layer`. Planner selection is
typically driven from
[cap-scoped overrides](../../../../arena_bringup/BRINGUP.md#cap-scoped-overrides)
at launch (`robot.mobile.controller:=teb`, etc.) which the task-generator
forwards to this launch file. `params_overlay` names a YAML file (a bare name
resolves to `config/nav2/overlays/<name>.yaml`) merged over `nav2.yaml`. Its
top-level `substitutions:` mapping is instead merged over the planner configs,
where `${...}` values such as `controller_plugins_dict` come from.

The `follow_point` interplanner uses `GoalUpdater` and replans at 5 Hz over
the full path. The `follow_dynamic` overlay sets the local voxel decay to 1 s;
`follow_dynamic_rpp` also enables velocity-scaled RPP lookahead.

`mapping` picks the global costmap's map (`robot.mobile.mapping:=slam`).
`static` (default) reads the env's map server under `arena_env_node`. `slam` starts
`slam_toolbox` with [`config/nav2/slam.yaml`](../../config/nav2/slam.yaml) on the
robot's first laserscan sensor and reads its `<namespace>/map`, so the map grows
while the robot drives. It only maps: poses come from the simulator's `map -> base`
(so the map stays in the env's frame on every level of a stacked world), it matches
no scans and publishes no TF, and the simulator keeps `map -> odom`. Nav2's lifecycle
manager brings `slam_toolbox` up before the costmaps, and its absolute `/map` and
`/map_metadata` are remapped into the robot's namespace.

The lifecycle manager runs on wall time (`use_sim_time: false`) in both layouts, the servers on sim time.

`composition` picks the processes of the nav2 servers. `true` (default) loads them and the lifecycle manager as
components of one `nav2_container` per robot ([`src/nav2_container.cpp`](../../src/nav2_container.cpp)), each with
its own executor thread. `false` (`robot.mobile.nav2.composition:=false`) runs each in its own process, under the
same node names, topics, remaps, parameters and log levels. The container never unloads a plugin library, since
nav2 servers destroy plugin objects after their library would be gone. On SIGINT or SIGTERM it joins the executor
threads before the servers clean up, so no callback runs on a server that is being taken down. `slam_toolbox` stays a
separate process.
One container saves 9 processes per robot, which counts most with many envs in one runtime. It costs fault
isolation: one dying nav2 node stops all nav2 nodes of that robot, and nothing restarts them. The lone
`planner_server` of `global_planner:=nav2/<kind>` always runs in its own process.
There `goal_to_plan_bridge` publishes `<ns>/plan`, stamped with the sim time of its request, and the server's
own copy is on `<ns>/nav2_plan`. With a navigator `planner_server` publishes `<ns>/plan` itself.

Velocity commands run through a chain of stamped topics inside nav2
(`enable_stamped_cmd_vel` in [`nav2.yaml`](../../config/nav2/nav2.yaml)):
`controller_server` and `behavior_server` -> `cmd_vel_nav` -> `velocity_smoother` ->
`cmd_vel_smoothed` -> `collision_monitor` -> `cmd_vel_monitored` -> `twist_unstamper` -> `cmd_vel`.
`cmd_vel` stays the robot's public `Twist` topic. In `train_mode` the
`collision_monitor` output goes to `cmd_vel_sink` and no `twist_unstamper`
runs, so the RL agent's `cmd_vel` is the only command.
A robot without a lidar or other ranging sensor has nothing for the collision
monitor to read: `collision_monitor` and `collision_detector` do not start, the
`velocity_smoother` publishes straight to `cmd_vel_monitored` (`cmd_vel_sink` in
`train_mode`), and the launch warns that Nav2 will not see or stop for obstacles,
only what is on the map.
A lidar that sees parts of its own robot (`own_arcs` in [`urdf_facts.py`](../../arena_robots/urdf_facts.py), today
`rbsummit`) is read from 0.1 m past the farthest of them: by the global costmap, and by the collision monitor from its
point cloud alone, since a scan source has no minimum range there.

`twist_unstamper` and `clearance_speed_relay` run in the robot's
[helper process](#the-helper-process), not in this file.

Every robot slows near obstacles to the speed `v` that stops it within 0.25 m, `v*t + v^2/(2a) = 0.25`,
with `a` the linear `acceleration_limits` of its mobile cap (else its base `limits.acceleration`) and `t` one scan period of its first lidar
(`update_rate` of the URDF sensor) plus one `controller_frequency` period. `clearance_zone` in
[`nav2.py`](../../arena_robots/nav2.py) grows the footprint by 0.25 m plus the braking distance from top
speed down to `v`. While the scan or cloud puts points in that zone, `collision_monitor` caps the base at
`v` and `clearance_speed_relay` sends the same limit to the controller on `speed_limit`, so every nav2
controller plans at the speed it gets. The limit lifts after 10 clear readings of `collision_detector`.
A robot without a finite linear acceleration limit, or with a top speed below `v`, gets no zone. The
hearing overlay points the controller at `hearing/speed_limit`, so with it only the `collision_monitor`
cap applies.

`collision_monitor` counts cloud points from 0.1 m to 2.0 m over the base frame. On a robot whose base frame
stands more than `BASE_ABOVE_FLOOR` (0.2 m) above the floor (`z_offset`), a cloud its bringup publishes
without the robot's own body (a humanoid's `<mount>_points_filtered`) counts from 0.1 m over the floor to
0.1 m over the highest point of the body (`body.extent`), so a ceiling over a humanoid's head does not stop
it. A cloud that still holds the robot's body keeps the band over the base frame.

`base_frame` is the robot's effective `body.base_frame`, passed by `Nav2Bringup` and `DrlBringup`.

`mobile_caps` and `sensors_json` are required. `mobile_caps` is the effective `mobile` cap of the
instance, written by `Nav2Bringup` and `DrlBringup` (`Bringup.planner_launch_arguments`) to the
content-addressed temp YAML `arena_robots/mobile_caps_<sha256>.yaml` in the temp dir, with the laser block
and, for a base frame above floor level, its `base_height` (`z_offset`) and the `body_top` of the rendered URDF. `sensors_json` is the instance's effective sensors with their URDF geometry, the only
source of the costmap observation sources. [`global_planner/nav2.launch.py`](../global_planner/nav2.launch.py)
forwards both arguments to this file.

### `arm/moveit.launch.py`

Internals of `arena_robots.bringup.arm.moveit.MoveItArmBringup`. Starts one
`move_group` for the arm instance named by `instance` (empty = the only arm).
`request_json` carries the instance request (`parts` with their xacro arguments,
`frames`, cap overrides, `InstanceRequest.dumps()`), from which `build_moveit_params`
resolves the effective arm caps and, for an instance that overrides `arm.<mount>.joint_limits`,
writes the effective joint limits in place of the component's file.

### `mobile/drl_perception.launch.py`

Included by `DrlBringup.perception_action` for `robot.mobile.peds:=perceived`: the people detector of
`robot.mobile.detector` and `arena_planners`' `perception_node`, both in the robot's namespace. See
[arena_planners](https://github.com/arena-planners/arena_planners#people-perception).

### `none.launch.py`

Internals of `arena_robots.bringup.none.NoneBringup`. Spins up no navigation
stack. The `task_server` will publish goals directly to a goal-pose topic.
Use this for robots driven by an external planner that subscribes to a goal
topic.

## The helper process

The small Python nodes of a robot share one process, `robot_helper`, started by
[`helpers.py`](../../arena_robots/helpers.py) in the robot's namespace. A `Helper` names a
node class, its parameters and its remaps. `Bringup.telemetry_helpers()` gives the
`power_publisher` and `acoustics_publisher` of the robot, `Bringup.helpers()` what one part
needs: `nav2` the `clearance_speed_relay` and `twist_unstamper`, `meshnav` its
`meshnav_unstamper`. `RobotManager` and `launch/standalone.launch.py` collect them.
The nodes keep names, topics and parameters of their own. One that fails to start is logged
and the others run, and an exception in a callback is logged and the node goes on. If the
process exits, the launch logs an error that names the nodes which are gone. Nothing restarts it.

## Adding a new bringup kind

Create `<kind>.launch.py` here, then add a `Bringup` subclass in
`arena_robots/arena_robots/arena_robots/bringup/<cap>/<kind>.py` whose
`_launch_actions()` includes this file. Implement handlers under
`arena_robots/arena_robots/arena_robots/task_server_handlers/<task_kind>/`
and declare them on the `Bringup` subclass via a `task_handlers: ClassVar`
mapping `TaskKind` to a zero-arg loader function. The `task_server` reads
that mapping directly, no central registry to update. Small Python nodes the part needs go
into `helpers()`.
