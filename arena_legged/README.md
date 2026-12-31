# arena_legged

Robot-agnostic runtime for robots that walk under a learned policy: `policy_runner`
turns `cmd_vel`, joint states and an IMU into joint position targets every control
tick, and `scan_projector` turns a 3D lidar cloud into a gravity-leveled planar
`LaserScan`. A robot starts both from its `launch/bringup.launch.py`
([robots/README.md](../arena_robots/robots/README.md#optional-files)).
The policy itself is a contract YAML plus a weight file named in `weights.yaml`, usually ONNX.

## `policy_runner`

Loads the contract at `contract_path`, checks that its `control_dt_s` is a whole
multiple of `sim_tick_s` and, with `urdf_path` set, that every contract joint is a
`<joint>` of that URDF, resolves the weights and builds the contract's backend. Any of
these failing stops the node before it subscribes. `use_sim_time` comes from the launch,
whose bringup passes true.

| Parameter | Default | Meaning |
| --- | --- | --- |
| `contract_path` | `""` | Contract YAML, required |
| `sim_tick_s` | `0.0` | Simulator exchange step in s, required, `control_dt_s` must be a whole multiple of it |
| `urdf_path` | `""` | Served URDF whose joints must cover the contract's `joint_names`, unchecked when empty |
| `weights_path` | `""` | Weight file used as is, empty resolves the contract's `weights` through `weights.yaml` |
| `imu_topic` | `imu/data` | IMU input |
| `joint_states_topic` | `joint_states` | Joint state input |
| `joint_commands_topic` | `policy_controller/commands` | Position command output |
| `reset_start_topic` | `""` | Episode reset start, empty is `<env>/reset_start` |
| `reset_end_topic` | `""` | Episode reset end, empty is `<env>/reset_end` |
| `cmd_vel_timeout_s` | `0.5` | Sim seconds after the last `cmd_vel` at which the command drops to zero |
| `cmd_vel_limits` | `[]` | Range the command is clipped to: linear, lateral and angular min and max (6 values), unclipped when empty |
| `cmd_vel_accelerations` | `[]` | Linear, lateral and angular acceleration the applied command moves at towards the wanted one (3 values), unlimited when empty |
| `fall_tilt` | `[]` | Roll and pitch in rad past which the base has fallen (2 values), never when empty |

Topics are relative to the robot namespace. `<env>` is the namespace above the
robot's, without a trailing `/arena_env_node`.

| Topic | Type | Direction |
| --- | --- | --- |
| `joint_states_topic` | `sensor_msgs/JointState` | in |
| `imu_topic` | `sensor_msgs/Imu` | in |
| `cmd_vel` | `geometry_msgs/Twist` | in, `linear.x`, `linear.y` and `angular.z` are the command |
| `reset_start_topic`, `reset_end_topic` | `std_msgs/Empty` | in |
| `teleport` | `std_msgs/Header` | in, the sim time of a jump of the robot |
| `joint_commands_topic` | `std_msgs/Float64MultiArray` | out, targets in the order of the contract's `joint_names` |
| `legged/action` | `sensor_msgs/JointState` | out, the same targets by name, stamped with the IMU sample they answer |
| `legged/missed_deadlines` | `std_msgs/UInt64` | out, on change and every wall second |

The runner steps on a joint state and an IMU sample of the same stamp, at most once per
`control_dt_s` of sim time. An IMU sample with no joint state of its stamp after 0.1 s of
wall time steps with the newest joint state at most one control period older. A step drops
every sample up to its stamp. The IMU
`frame_id` (its last path segment) must be one of the contract's `imu_frames`.
`legged/missed_deadlines` counts the control periods skipped between steps plus the steps
whose inference took longer than `control_dt_s` of wall time.

Once a matching joint state and IMU pair has arrived, the runner registers `legged/action`
as a hard lockstep channel named `legged_action` at period `control_dt_s` with the
arena_runtime lockstep register service. Until then it warns every 10 s naming both input
topics. The bringup fills `cmd_vel_limits` and `cmd_vel_accelerations` from the
caps' `mobile.limits` and `fall_tilt` from `mobile.fall`, and the applied command moves
towards the wanted one at most at those accelerations on every step, a zero included.
`reset_start` drops every sample stamped before the reset and commands zero until
`reset_end`, while the policy keeps balancing. During the reset, samples from a `teleport`
stamp on and samples of a base past `fall_tilt` hold the `default_angles` until
`reset_end`. Outside a reset a `teleport` resets the backend and the applied command.
`reset_end` resets the backend and the applied command, then steps on the newest pair
stamped after the reset began, else holds the `default_angles`. A backward jump of the sim
clock resets the backend. A
backend failure, a wrong target set or a non-finite target is fatal, and after one the
node deregisters its lockstep channel as it shuts down.

## `scan_projector`

| Parameter | Default | Meaning |
| --- | --- | --- |
| `base_frame` | `pelvis` | Frame the cloud is moved into and the scan is stamped in |
| `odom_frame` | `odom` | The `odom_frame` to `base_frame` TF height is the base height above the floor |
| `default_base_height` | `0.784` | Base height in m while that TF is unavailable |
| `imu_topic` | `imu/data` | IMU input (`sensor_msgs/Imu`) |
| `cloud_topic` | `mid360/points` | Cloud input (`sensor_msgs/PointCloud2`) |
| `scan_topic` | `scan` | Scan output (`sensor_msgs/LaserScan`) |
| `filtered_cloud_topic` | `mid360/points_filtered` | Cloud output without the returns above the self footprint (`sensor_msgs/PointCloud2`) |
| `self_footprint` | `[]` | Polygon `x0, y0, x1, y1, ...` in `base_frame`, the bringup passes the robot's padded footprint, empty drops nothing |
| `self_extent` | `[]` | Lowest and highest z of the body in `base_frame`, the bringup passes the body cap's extent, empty drops nothing |

Each cloud is moved into `base_frame` by TF and leveled by the roll and pitch of the IMU
sample closest to its stamp. A cloud without an IMU sample within 0.1 s is dropped. Returns
whose `base_frame` x and y lie inside `self_footprint` and whose z lies within `self_extent`
hit the robot's own body (a head lidar sees the legs and arms) and are dropped from the scan
and from the filtered cloud, which keeps the input's fields in one unorganized row. Returns
over the footprint but above or below the body (a ceiling, an overhang) stay. Points
0.10 to 1.40 m above the floor and 0.1 to 40 m horizontally from the base frame origin are
binned into 1080 beams over a full turn (`angle_min` 0), each beam the nearest point or
40 m without one.
The scan carries the cloud's stamp.

## Contract YAML

The contract is a robot's `config/policies/<variant>.yaml`
([robots/README.md](../arena_robots/robots/README.md)). Unknown top-level keys raise.

```yaml
backend: unitree_rl_gym       # registered backend: unitree_rl_gym or unitree_rl_lab
weights: model/<robot>/policy.onnx  # the dest of a weights.yaml entry
control_dt_s: 0.02            # s, the policy period, above 0
joint_scope: legs_only        # legs_only or whole_body
joint_names: [...]            # the joints the policy commands, in its action order, unique
default_angles: [...]         # rad, one per joint: the standing pose and the action offset
action_scale: 0.25            # target = default_angles + action_scale * action
imu_frames: [imu_link, pelvis]  # accepted IMU frame_ids
backend_params: {...}         # backend-specific, see below
assembly: {...}               # optional mapping, read by arena_robots
```

| Backend | Weights | `backend_params` |
| --- | --- | --- |
| `unitree_rl_gym` | ONNX, inputs `obs` `[1, 9 + 3 n + 2]` for `n` joints with a sine and cosine gait phase, `hidden_state` and `cell_state`, outputs the actions `[1, n]` and both next states | `gait_period_s`, `ang_vel_scale`, `dof_pos_scale`, `dof_vel_scale`, `cmd_scale` (3 values) |
| `unitree_rl_lab` | ONNX, one input `[1, history_length * (9 + 3 n)]` and one output `[1, n]` | `history_length`, `ang_vel_scale`, `dof_pos_scale`, `dof_vel_scale`, `cmd_scale` (3 values) |

Both observe the scaled base angular velocity, the projected gravity, the scaled
`cmd_vel`, the joint positions relative to `default_angles`, the joint velocities and the
previous action, and run on one CPU thread.

## Weights

`weights.yaml` uses the `arena_planners` weights manifest: a `files` list of entries with
`url` (`https://`, `http://` or `gs://`), `dest` and `sha256`. Unless `weights_path` is
set, `policy_runner` fetches only the entry whose `dest` is the contract's `weights` at
start, verifies its SHA-256 and loads the blob from the cache root, leaving the
arena_legged package directory untouched. A blob that fails the check raises, and a
`dest` that resolves outside the cache root raises. The cache root is `$ARENA_WEIGHTS_CACHE`, else
`arena-planners-weights` next to the Hugging Face hub cache
(`$HOME/.cache/huggingface/arena-planners-weights` by default).
