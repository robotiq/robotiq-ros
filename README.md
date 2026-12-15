ROS packages for Robotiq grippers and sensors.

## Packages

<!-- Humble EOL: simplify — drop Humble from the ROS Version cells in the table below. -->

| Package | Description | ROS Version |
|---|---|---|
| [robotiq_tsf](robotiq_tsf/) | TSF-85 tactile sensor driver | ROS 2 Humble / Jazzy / Lyrical ([main](https://github.com/robotiq/robotiq-ros/tree/main)) / ROS 1 Noetic ([noetic](https://github.com/robotiq/robotiq-ros/tree/noetic)) |
| [grippers](grippers/) | ROS 2 `ros2_control` driver for Robotiq adaptive grippers (2F-85, 2F-140, Hand-E, Hand-E C10), on the [Robotiq C++ grippers SDK](https://github.com/robotiq/robotiq-sdk/tree/main/grippers) | ROS 2 Humble / Jazzy / Lyrical |
| [mcp](mcp/) | MCP server exposing the Robotiq grippers to LLM agents, on the `grippers/` driver (plain Python project, not an ament package) | Python 3.12 + a sourced ROS 2 install |

## Supported ROS 2 distros

<!-- Humble EOL: simplify this whole section — the Humble table row goes, and with it both differences it explains: the action type and what a missing gripper does at bringup. Dropping the Humble action type is consumer-visible, not a cleanup, so it needs its own note in the release. -->

`main` supports the three live LTS distros from one branch — build it on whichever
one your robot already runs.

| Distro | Ubuntu | Gripper action | `gripper_cmd` action type |
|---|---|---|---|
| Humble | 22.04 Jammy | `robotiq_controllers/GripperCommandController` | `control_msgs/action/GripperCommand` |
| Jazzy | 24.04 Noble | `robotiq_controllers/GripperActionController` | `control_msgs/action/ParallelGripperCommand` |
| Lyrical | 26.04 Resolute | `robotiq_controllers/GripperActionController` | `control_msgs/action/ParallelGripperCommand` |

Rolling builds and passes the full suite as well, and CI watches it, but it is not
a supported target: it is a moving development branch, so a break there is a
heads-up rather than a release blocker. Its job does not gate merges. Kilted and
other non-LTS releases are not built.

The action type differs because `parallel_gripper_controller` does not exist on
Humble — ROS itself only gained it in Jazzy, and Humble's controller extends its
predecessor, `gripper_controllers`, instead. `robotiq_control.launch.py` picks the
matching controller config automatically from `$ROS_DISTRO`, and everything else
(package names, launch files, controller names, the object status parameters, topics, the
`/robotiq_gripper_controller/gripper_cmd` namespace, the xacro macro arguments)
is identical across all three. On Humble that makes this repo a drop-in
replacement for PickNik's `humble` branch — see
[Migrating from PickNik's ros2_robotiq_gripper](#migrating-from-pickniks-ros2_robotiq_gripper).

The other difference is a gripper that is missing at bringup. On Jazzy and Lyrical
`ros2_control_node` stays up with the hardware component `unconfigured`, the
spawners give up after 15 s at most, and the launch prints the two commands that
recover without a relaunch once the gripper is plugged in. Humble's
`controller_manager` cannot keep the node alive in that state, so there the launch
ends and a relaunch is the way back. `shutdown_on_failure:=false` keeps the launch
running in either case, for launch files that include this one next to nodes that
should outlive the gripper.

## Installation

Binary packages are on the ROS apt repositories for every supported distro:

```bash
sudo apt install ros-$ROS_DISTRO-robotiq-description   # grippers: description, controllers, driver
sudo apt install ros-$ROS_DISTRO-robotiq-tsf           # TSF-85
```

To build from source instead, see [Migrating from PickNik's ros2_robotiq_gripper](#migrating-from-pickniks-ros2_robotiq_gripper) or [Docker](#docker).

## Versioning

The repository is versioned as a whole: every package carries the same version
and each release is one tag, `v<version>`, covering both the gripper and TSF
stacks. A release touching only one stack still moves the other's version.

[`VERSION`](VERSION) at the repo root is the only place the version is set.
To bump it, run one command and commit what it changes:

```bash
dev/version.py --set 1.4.0  # write VERSION and every copy
dev/version.py              # show the version, report any drift
dev/version.py --check-pins # every SDK pin must be an existing robotiq-sdk release tag
```

A release pins robotiq-sdk release tags: between releases a PR may pin a
robotiq-sdk `main` commit (see [The SDKs](CONTRIBUTING.md#the-sdks)), so move
every `sdk_version` to a tag in the bump. The *Release* workflow runs the same
check on the bump's PR and on the pushed tag.

Never edit the copies by hand. Each `package.xml` must hold the version as
literal text, because ament, rosdep and bloom read it directly and cannot follow
a reference to `VERSION`. So the command writes it into every `package.xml`, and
a bump's diff touching all of them is the expected output of that command, not
duplicated work. A pre-commit hook and CI fail if any copy differs from
`VERSION`. `mcp/pyproject.toml` holds no copy: it reads `VERSION` when the
package is built.

`VERSION` also lists every file holding a copy, as a reminder of what a bump
touches. `--set` generates that list and the hook checks it, so adding or
removing a package fails until `--set` is run again.

Tags predating this scheme were per-stack: `V1.0.0` released the TSF packages,
and `0.0.1` is PickNik's original gripper release.

## Contributing

Bug reports, fixes and features are welcome. Robotiq maintains these packages;
contributions come in as pull requests from a fork. See
[CONTRIBUTING.md](CONTRIBUTING.md) for the development setup, the formatting and
test requirements, and the distro and PickNik compatibility constraints that
shape review.

## Legacy

| Repository | Description | ROS Version |
|---|---|---|
| [robotiq](https://github.com/ros-industrial-attic/robotiq) | Original ROS 1 Industrial Robotiq packages (archived, 3D CAD models are outdated) | ROS 1 Indigo / Kinetic / Melodic |

## Community & Third-Party

Also check out these community-maintained ROS drivers for Robotiq products.

| Repository | Description | ROS Version |
|---|---|---|
| [ros2_epick_gripper](https://github.com/PickNikRobotics/ros2_epick_gripper) | ROS 2 driver for the EPick vacuum gripper | ROS 2 Humble |
| [rq_fts_ros2_driver](https://github.com/panagelak/rq_fts_ros2_driver) | ROS 2 driver for the Robotiq force-torque sensor | ROS 2 Humble |
| [ros2_RobotiqGripper_UR](https://github.com/IFRA-Cranfield/ros2_RobotiqGripper_UR) | ROS 2 driver for Robotiq grippers on UR robots | ROS 2 Humble |

## TSF-85

Launch the sensor node (SDK-backed: the [TSF-85 SDK](https://github.com/robotiq/robotiq-sdk/tree/main/tsf) parses the sensor's packets):

```bash
ros2 run robotiq_tsf poll_data_sdk_node
```

The device is autodetected (udev symlink, then USB descriptor); override with
`--ros-args -p device:=/dev/ttyACM0`.

The node publishes on the following topics:

| Topic | Message Type | Description |
|---|---|---|
| `TactileSensor/StaticData` | `robotiq_tsf/StaticData` | Taxel pressure data — two fingers, each with 28 `uint16` values |
| `TactileSensor/Dynamic` | `robotiq_tsf/Dynamic` | Dynamic force data — two fingers, each with one `int16` value |
| `TactileSensor/Accelerometer` | `robotiq_tsf/Accelerometer` | Raw accelerometer — two readings of `[x, y, z]` `int16` |
| `TactileSensor/Gyroscope` | `robotiq_tsf/Gyroscope` | Raw gyroscope — two readings of `[x, y, z]` `int16` |
| `TactileSensor/EulerAngle` | `robotiq_tsf/EulerAngle` | Fused orientation — two readings of `[roll, pitch, yaw]` `float32` |
| `TactileSensor/Quaternion` | `robotiq_tsf/Quaternion` | Fused orientation — two readings of `[w, x, y, z]` `float64` |
| `TactileSensor/Timestamp` | `robotiq_tsf/Timestamp` | Per-finger firmware timestamp in microseconds — two `uint64` values |

> Note: `EulerAngle` and `Quaternion` are only published after the IMU bias calibration period completes at startup.

Orientation is fused per finger from its gyroscope and accelerometer by x-io Technologies' [Fusion](https://github.com/xioTechnologies/Fusion) AHRS (MIT, vendored in `robotiq_tsf/third_party/fusion`). There is no magnetometer, so yaw is relative to the start-up pose and drifts slowly with residual gyro bias. The `madgwick.*` parameters tune it: a tilt error closes at 2 × `madgwick.beta` rad/s (default `0.041`; twice that past 90°), and accelerometer readings whose magnitude falls outside [`madgwick.accel_gate_lo`, `madgwick.accel_gate_hi`] g (default 0.85–1.15) are not trusted as gravity.

### Tactile visualization (RViz)

`tactile_viz_node` renders `TactileSensor/StaticData` as per-taxel 3D markers and per-finger 2D heatmap images, with the pad TFs to place them. Two launches:

```bash
ros2 launch robotiq_tsf tactile_viz.launch.py                 # driver + viz + RViz, standalone
ros2 launch robotiq_tsf gripper_tactile_viz.launch.py \
    com_port:=/dev/ttyUSB0                                    # single window: 2F-85 gripper + pads on its fingertips
```

Common args (see `--show-args` for the full list):

| Arg | Default | Description |
|---|---|---|
| `poller` | `poll_data_sdk_node` | Driver executable publishing `StaticData` — override to use an alternative poller |
| `rviz` / `rviz_config` | `true` / packaged config | Toggle RViz / point it at your own config (`tactile_viz.launch.py`) |
| `use_fake_hardware` | `false` | Gripper `ros2_control` mock (`gripper_tactile_viz.launch.py`) |
| `tactile_delay` | `8.0` | Seconds to delay the viz start so the baseline is captured after gripper activation (`gripper_tactile_viz.launch.py`) |

The node publishes `visualization_msgs/MarkerArray` on `/tactile/markers` and `sensor_msgs/Image` heatmaps on `/tactile_viz/finger0_heatmap` / `/tactile_viz/finger1_heatmap`. On startup it averages the first `baseline_frames` messages into a per-taxel baseline and subtracts it (re-zero anytime: `ros2 topic pub --once /tactile_viz/zero std_msgs/msg/Empty`); readings below `noise_floor` render quiet. Pad geometry, frames, color scale, and heatmap options are parameters of `tactile_viz_node`.

In the combined launch the pad frames are TF-mounted on the gripper fingertip links, so the heatmaps follow the fingers as the gripper opens and closes.

## Grippers

ROS 2 `ros2_control` driver for Robotiq 2F adaptive grippers, under [`grippers/`](grippers/).

Descriptions ship for the **2F-85**, the **2F-140**, the **Hand-E** and the **Hand-E C10**; `robotiq_control.launch.py` defaults to the 2F-85, so pass `gripper_model:=2f_140`, `gripper_model:=hand_e` or `gripper_model:=hand_e_c10` for the others. That argument selects the gripper macro in the xacro and the joint the controller drives (`robotiq_85_left_knuckle_joint`, `finger_joint`, `hande_left_finger_joint` or `hande_c10_finger_1_joint`); a custom description keeps `model:=<path>` and still sets `gripper_model` to the gripper it carries, as the controller's `goal_tolerance` and topic-based `stall_velocity_threshold` follow it, plus `gripper_joint` if its joint is named differently. The controller configs in `config/` write that joint as `$(var gripper_joint)`, which only the launch resolves — loaded directly into your own `ros2_control_node` they are not valid as they stand. Hardware validation to date is on a 2F-85, a 2F-140, a Hand-E, a Hand-E 100 and a Hand-E C10.

The Hand-E's `hande_left_finger_joint` is prismatic: that finger's travel in metres, `0.0` open → `0.025` closed, the same direction as the 2F knuckle. The right finger mimics it.

The **Hand-E C10** (three concentric fingers, 120° apart, sliding radially toward the axis) is selected with `gripper_model:=hand_e_c10` (or `xacro robotiq_hand_e_c10_gripper.urdf.xacro`). `hande_c10_finger_1_joint` is the driven one (that finger's travel in metres, `0.0` open → `0.0192` closed, the same direction as the Hand-E's) and the other two fingers mimic it; only that joint carries a command interface, so the action, the controllers and the topic-based simulation see one joint, as on the Hand-E. It uses the SDK's `hand_e_c10` profile, whose register endpoints are the Hand-E's (gPO 3 ↔ 250); its 14–107 mm/s speed range is the rate at which the diameter between the fingertips changes.

The Hand-E description covers the 50 mm and the 100 mm stroke versions. `gripper_model:=hand_e` is the 50 mm one; add `hand_e_stroke:=0.100` (a launch argument of `robotiq_control.launch.py`, a xacro argument of `robotiq_hand_e_gripper.urdf.xacro`) for the 100 mm one, whose finger joint then runs `0.0` open → `0.050` closed, and whose base, fingers and `gripper_closed_position` follow. Only `0.050` and `0.100` are accepted. Force and speed are the 50 mm version's (the product sheet gives both versions 20–150 mm/s and 20–185 N per finger); the driver takes the SDK's `hand_e_100` profile, which the description sets at `hand_e_stroke:=0.100`; the 100 mm base mass is the 50 mm base's scaled by the datasheet weights (1.1 kg / 1.0 kg), with the inertia from the CAD volumes at an assumed density of 2800 kg/m³ scaled to that mass, and its meshes (`meshes/*/hand_e_100`) from the CAD with the standard fingertips.

The driver runs on the [Robotiq C++ grippers SDK](https://github.com/robotiq/robotiq-sdk/tree/main/grippers), which the `robotiq_grippers_sdk_vendor` package fetches and builds at a pinned version. The SDK owns the serial link and the Modbus exchange (one FC 0x17 transaction per cycle, on its own thread); `robotiq_driver` is the `ros2_control` layer above it, and its `read()` / `write()` copy the SDK's process image rather than touching the bus.

**Robotiq maintains this driver.** It started from PickNik Robotics'
[`ros2_robotiq_gripper`](https://github.com/PickNikRobotics/ros2_robotiq_gripper) (BSD-3-Clause),
imported with `git subtree` at upstream commit `3b6cf8f` so its history came along, and has been
developed here since: the in-tree Modbus implementation and the `vcs import`ed `serial` package it
depended on were replaced by the SDK, three distros build from one branch, and bugs still open
upstream ([#114](https://github.com/PickNikRobotics/ros2_robotiq_gripper/issues/114),
[#88](https://github.com/PickNikRobotics/ros2_robotiq_gripper/issues/88)) are fixed here. Upstream
copyright and `<author>` tags are retained; issues and support go to
[robotiq/robotiq-ros/issues](https://github.com/robotiq/robotiq-ros/issues), not to PickNik.

### Migrating from PickNik's ros2_robotiq_gripper

This repository is the maintained continuation of the PickNik package. Package names (`robotiq_driver`, `robotiq_controllers`, `robotiq_description`, `robotiq_hardware_tests`), launch files, controller names, and the `/robotiq_gripper_controller/gripper_cmd` action are all unchanged, so at the workspace level it is a drop-in replacement.

**Binary packages:** `sudo apt install ros-$ROS_DISTRO-robotiq-description`. On a system with PickNik's packages installed, `sudo apt upgrade` replaces them, as both release the same package names.

**Docker:**

```bash
git clone https://github.com/robotiq/robotiq-ros.git
cd robotiq-ros && ./docker/run.sh gripper
```

<!-- Humble EOL: simplify the distro list below. -->
**Existing ROS 2 workspace** (Humble, Jazzy or Lyrical — same steps on all three):

```bash
cd ~/ws/src
rm -rf ros2_robotiq_gripper        # remove the PickNik clone to prevent duplicate package name failures
rm -rf serial                      # no longer used: the gripper SDK talks to the port itself
git clone https://github.com/robotiq/robotiq-ros.git
cd ~/ws
rosdep install --from-paths src --ignore-src -y
rm -rf build install               # clear artifacts built from the PickNik sources
colcon build
```

There is no `vcs import` step any more: the driver's transport comes from the grippers SDK instead of the external `serial` package, and `colcon build` fetches the SDK itself, so it needs network access. `rosdep` resolves the right gripper action controller for your distro on its own.

This repository also contains the TSF-85 sensor stack. To build only the gripper packages and their dependencies, replace the last step with:

```bash
colcon build --packages-up-to robotiq_description robotiq_controllers robotiq_hardware_tests
```

#### Coming from the `humble` branch

<!-- Humble EOL: simplify — "staying on Humble" and its table go, and moving to Jazzy or Lyrical becomes the only path out of PickNik's branch. -->

**Staying on Humble: nothing to change.** This repository builds on Humble and
keeps PickNik's Humble action surface, so your existing action clients, launch
overrides and xacro arguments work untouched:

| | PickNik `humble` | This repository on Humble |
|---|---|---|
| ROS distro | Humble | Humble |
| Serial transport | `serial` package, `vcs import`ed | the grippers SDK, built by `robotiq_grippers_sdk_vendor` (its own POSIX and Win32 serial transport) |
| `robotiq_gripper_controller` type | `position_controllers/GripperActionController` | `robotiq_controllers/GripperCommandController`, the same controller plus `use_object_status` |
| `gripper_cmd` action type | `control_msgs/action/GripperCommand` | `control_msgs/action/GripperCommand` |

The one behavioural change is where the result's `stalled` and `reached_goal`
come from: the gripper's own object detection rather than the joint velocity,
see [Commanding the gripper](#commanding-the-gripper).

As on PickNik's `humble`, the Humble controller cannot claim the hardware's
`set_gripper_max_effort` / `set_gripper_max_velocity` interfaces — Humble's
`gripper_controllers` has no parameters for them (PickNik's
`use_effort_interface` / `use_speed_interface` entries were silently ignored
there). Per-goal speed and force therefore come from the xacro's
`gripper_speed_multiplier` / `gripper_force_multiplier`, exactly as before.

**Moving to Jazzy or Lyrical at the same time** is the one breaking step, and the
break is upstream ROS's, not this repository's — `gripper_controllers` is gone in
Kilted+, and `parallel_gripper_controller` is its replacement from Jazzy on
(upstream [PickNik PR #103](https://github.com/PickNikRobotics/ros2_robotiq_gripper/pull/103)).
Action clients then switch to the `ParallelGripperCommand` goal — a
`sensor_msgs/JointState` naming the knuckle joint:

```bash
# Humble (PickNik humble, and this repo on Humble)
ros2 action send_goal /robotiq_gripper_controller/gripper_cmd \
  control_msgs/action/GripperCommand \
  "{command: {position: 0.4, max_effort: 50.0}}"

# Jazzy / Lyrical
ros2 action send_goal /robotiq_gripper_controller/gripper_cmd \
  control_msgs/action/ParallelGripperCommand \
  "{command: {name: ['robotiq_85_left_knuckle_joint'], position: [0.4], effort: [40.0]}}"
```

`position` is still the knuckle angle in radians (≈ `0.0` open → ~`0.8` closed on a 2F-85), now as an array on the named joint; `max_effort` becomes the optional `effort` / `velocity` arrays. See [Commanding the gripper](#commanding-the-gripper) for details.

#### What you gain

- `use_fake_hardware`, `baudrate` and `slave_address` launch args on `robotiq_control.launch.py` (hardware-free bringup, previously hardcoded off; a custom baudrate or slave address, previously an edit to the xacro)
- Actionable error messages when the gripper does not respond (24 V power, RS-485 wiring, `slave_address` / `baudrate` hints)
- A unified Docker image with device mapping ([Docker](#docker))
- Active maintenance — PickNik's in-tree README and CI were removed; docs live in this README, and issues go to [robotiq/robotiq-ros/issues](https://github.com/robotiq/robotiq-ros/issues)

| Package | Description |
|---|---|
| `robotiq_driver` | `ros2_control` hardware interface, over the grippers SDK (Modbus RTU on serial) |
| `robotiq_grippers_sdk_vendor` | Builds the grippers SDK at the release the driver is pinned to |
| `robotiq_msgs` | Messages the driver and controllers publish |
| `robotiq_test_support` | Shared gtest `main()` for the suites that create nodes |
| `robotiq_controllers` | Gripper action controller, activation controller, and the status broadcaster |
| `robotiq_description` | URDF/xacro, meshes, RViz + bringup launch |
| `robotiq_hardware_tests` | Hardware integration tests |

Bring up a gripper:

```bash
ros2 launch robotiq_description robotiq_control.launch.py                    # real hw, com_port:=/dev/ttyUSB0
ros2 launch robotiq_description robotiq_control.launch.py use_fake_hardware:=true   # ros2_control mock
ros2 launch robotiq_description robotiq_control.launch.py launch_rviz:=true         # + RViz visualization
ros2 launch robotiq_description robotiq_control.launch.py baudrate:=<rate>
ros2 launch robotiq_description robotiq_control.launch.py slave_address:=<addr>
ros2 launch robotiq_description robotiq_control.launch.py sim_topic_based:=true \
  sim_joint_commands_topic:=/sim/joint_commands sim_joint_states_topic:=/sim/joint_states  # topic_based_ros2_control
```

This activates `joint_state_broadcaster`, `robotiq_gripper_controller`, `robotiq_activation_controller` and `robotiq_gripper_status_broadcaster`.

`sim_topic_based` swaps the hardware plugin for `topic_based_ros2_control/TopicBasedSystem`: any
simulator that exchanges `sensor_msgs/JointState` on two topics (Isaac Sim, or a bridge of your
own), named by `sim_joint_commands_topic` / `sim_joint_states_topic`. That plugin exports only the standard joint interfaces, so the launch loads
`config/robotiq_controllers.topic_based.yaml` for it (per-goal `effort`/`velocity` are accepted and ignored;
a stall aborts the goal rather than succeeding, since a simulator that publishes no joint velocities
would otherwise report every failed grasp as success) and skips `robotiq_activation_controller`,
whose `reactivate_gripper` GPIO only the driver and the mock declare. `robotiq_gripper_status_broadcaster`
is still spawned, and publishes nothing, because the plugin reports none of the gripper's own status. Renamed in 1.2.0: PickNik's
`sim_isaac`, `isaac_joint_commands` and `isaac_joint_states` (launch arguments and macro parameters,
shipped in 1.1.0) still work and log a deprecation warning, `sim_isaac:=true` keeping its old
`/isaac_joint_commands` / `/isaac_joint_states` topic defaults; they are removed in the next major
release. To stay on those topic names without the deprecated arguments:

```bash
ros2 launch robotiq_description robotiq_control.launch.py sim_topic_based:=true \
  sim_joint_commands_topic:=/isaac_joint_commands sim_joint_states_topic:=/isaac_joint_states
```

`TopicBasedSystem` matches
joints to the simulator's `JointState` **by name**, so the simulator must publish this description's
joint names for the model you launch, each with your `prefix`, or nothing moves:

| `gripper_model` | driven joint | mimic joints |
|---|---|---|
| `2f_85` | `robotiq_85_left_knuckle_joint` | `robotiq_85_right_knuckle_joint`, `robotiq_85_left_inner_knuckle_joint`, `robotiq_85_right_inner_knuckle_joint`, `robotiq_85_left_finger_tip_joint`, `robotiq_85_right_finger_tip_joint` |
| `2f_140` | `finger_joint` | `right_outer_knuckle_joint`, `left_inner_knuckle_joint`, `right_inner_knuckle_joint`, `left_inner_finger_joint`, `right_inner_finger_joint` |
| `hand_e` | `hande_left_finger_joint` | `hande_right_finger_joint` |
| `hand_e_c10` | `hande_c10_finger_1_joint` | `hande_c10_finger_2_joint`, `hande_c10_finger_3_joint` |

<!-- Humble EOL: simplify — the binary-release exception goes with it. -->
The plugin is not a dependency of this package. On Humble install
`ros-humble-topic-based-ros2-control`; on Jazzy and Lyrical it has no binary release, so build
[topic_based_ros2_control](https://github.com/PickNikRobotics/topic_based_ros2_control) in an
overlay once:

```bash
git clone https://github.com/PickNikRobotics/topic_based_ros2_control <ws>/src/topic_based_ros2_control
cd <ws>
colcon build --packages-select topic_based_ros2_control --cmake-args -DBUILD_TESTING=OFF
```

(`-DBUILD_TESTING=OFF` skips its `ros_testing` test dependency, which a runtime install does not
have.)
The `ros2_control` xacros also carry a `sim_gazebo` parameter (`gz_ros2_control/GazeboSimSystem`)
for cells that embed the gripper macro in their own Gazebo description; this launch does not wire
it, since Gazebo hosts its own `controller_manager`. The 2F-85 and 2F-140 macros still accept
PickNik's 0.0.1 names, `sim_ignition` for `sim_gazebo` and `fake_sensor_commands` for
`mock_sensor_commands`, with a deprecation warning; they are removed in the next major release.

### Commanding the gripper

<!-- Humble EOL: simplify — one action type and one example goal remain. -->

`robotiq_gripper_controller` serves two actions on the same gripper: `normalized_gripper_cmd`, the preferred one, and `gripper_cmd`, in the joint's own unit. Both are usable at any time. One controller drives the joint for both, so a goal on either preempts the goal running on the other, which ends aborted.

#### Normalized position (preferred)

`/robotiq_gripper_controller/normalized_gripper_cmd` takes a position from **0 = fully open to 1 = fully closed**. It is the position register scaled to 0..1 (`register / 255`), in the same direction as the register. It needs no calibration, so it means the same on every model and fingertip, and the conversion, done by the SDK, is exact: a position read back and sent again commands the same register. A value outside 0..1 is clamped, with a warning; NaN or infinity is rejected.

```bash
# Jazzy / Lyrical: the goal is the gripper_cmd goal with a normalized position
ros2 action send_goal /robotiq_gripper_controller/normalized_gripper_cmd \
  control_msgs/action/ParallelGripperCommand \
  "{command: {position: [0.5], velocity: [0.5], effort: [0.25]}}"

# Humble
ros2 action send_goal /robotiq_gripper_controller/normalized_gripper_cmd \
  control_msgs/action/GripperCommand \
  "{command: {position: 0.5, max_effort: 50.0}}"
```

From Jazzy on, the goal's `velocity` and `effort` are normalized the same way, from **0 = slowest or weakest to 1 = fastest or strongest**: the speed and force registers over 255. Speed 0 is the gripper's slowest motion, not a stop. A value outside 0..1 is clamped, with a warning, as the position is; NaN or infinity is rejected. Left empty, they fall back to the controller's `max_velocity` / `max_effort`, in `gripper_cmd`'s units. Only the driver acts on them: the mock takes and ignores them, and under `sim_topic_based:=true` the controller claims no speed or force interface, so they are dropped. Humble's controller commands neither speed nor force, on either action. The gripper reports neither, so nothing reads them back.

The goal takes the same message as `gripper_cmd` below, and its result reports the position normalized too. `robotiq_normalized_position_broadcaster` publishes the read-back on `/joint_states` as `robotiq_normalized_joint`, a name no URDF joint carries. Both work on every hardware plugin, `use_fake_hardware:=true` and the simulators included. With a prefixed description, set the broadcaster's `normalized_joint` parameter to the prefixed name.

A position read back never lands exactly on 0 or 1: the fingers' stops sit inside the register range, about 0.01 from the open end and 0.02 from the closed end on a Hand-E. Wait for the action's result, which the gripper's object detection decides, rather than for an end value.

The action and the broadcaster need the joint's `gripper_closed_position` and `gripper_profile`, which every shipped description gives every plugin; without them the controller warns and serves `gripper_cmd` alone, and the broadcaster does not configure. The speed scales by the range `gripper_profile` gives, unless the description overrides it, and the force by `gripper_max_force`, also given to every plugin; without them the controller takes the driver's defaults, as the driver does.

#### Joint position

On **Jazzy and Lyrical**, `robotiq_gripper_controller` is a `robotiq_controllers/GripperActionController`, the stock `parallel_gripper_action_controller/GripperActionController` with one parameter added (see below), so its action `/robotiq_gripper_controller/gripper_cmd` takes a `control_msgs/action/ParallelGripperCommand` — a `sensor_msgs/JointState` goal (not the older `GripperCommand`). On **Humble** it is `robotiq_controllers/GripperCommandController`, the stock `position_controllers/GripperActionController` with the same parameter, taking `control_msgs/action/GripperCommand`; see [Supported ROS 2 distros](#supported-ros-2-distros).

The bringup above holds its terminal, so open a **second terminal**, exec into the running container, then send a goal:

```bash
# host: open a second shell into the running container (per-distro container name)
docker exec -it robotiq_ros2_jazzy bash

# inside the container — Jazzy / Lyrical:
ros2 action send_goal /robotiq_gripper_controller/gripper_cmd \
  control_msgs/action/ParallelGripperCommand \
  "{command: {name: ['robotiq_85_left_knuckle_joint'], position: [0.4], effort: [40.0]}}"

# inside the container — Humble:
ros2 action send_goal /robotiq_gripper_controller/gripper_cmd \
  control_msgs/action/GripperCommand \
  "{command: {position: 0.4, max_effort: 50.0}}"
```

`position` is the joint angle in radians (≈ `0.0` open → ~`0.8` closed on a 2F-85), one finger's travel in metres on a Hand-E (`0.0` open → `0.025` closed); on Jazzy/Lyrical `effort` and `velocity` are optional max limits, mapped to the controller's `set_gripper_max_effort` / `set_gripper_max_velocity` interfaces. The driver rounds `position`, `velocity` and `effort` to the nearest register count; before 1.4.0 it truncated, so the same goal can now land one count higher.

`effort` sets the gripper's grip threshold, as a fraction of `gripper_max_force` written to rFR. It sets the maximum current at the motor, and does **not** directly control the maximum force the gripper applies: that is also largely influenced by the closing speed. Nothing reads a force out of the gripper, and `motor_current` is not convertible to one.

The result's `stalled` and `reached_goal` come from the gripper's own object detection (the `object_status` state interface), which `use_object_status` turns on in `config/robotiq_controllers.yaml` (`robotiq_controllers.humble.yaml` on Humble): stopped on an object while opening or closing means stalled, at the requested position means reached. A goal the gripper has not decided within `object_status_timeout` seconds of its acceptance, or of the last motion it reported, is aborted with both flags false; a faulted link looks like this. A goal that repeats the one just decided, to the register count the driver sends, gets the same result at once, as the gripper does not move for it. The controller reads the `gripper_closed_position` and `gripper_profile` behind that count from the robot description; on Humble it cannot, so a launch of your own must pass them as the controller parameters of those names, as `robotiq_control.launch.py` does. A goal also ends as reached once its position error is under `goal_tolerance`, which the launch sets per model through `gripper_goal_tolerance` (`0.02` rad on the 2F models, `0.0005` m on the Hand-E and the Hand-E C10).

With the flag off, the stock velocity check decides: a goal is reached when the position error is under `goal_tolerance`, stalled when the joint velocity stays under `stall_velocity_threshold` for `stall_timeout`. Under `sim_topic_based:=true` the launch sets that threshold per model through `gripper_stall_velocity_threshold` (`0.05` rad/s on the 2F models, `0.002` m/s on the Hand-E and the Hand-E C10). That is what the `use_fake_hardware:=true` and `sim_topic_based:=true` configs do, because neither plugin exports `object_status` and the controller refuses to activate without it. Keep it off for any hardware plugin of your own that does not report it.

### Gripper status

`robotiq_gripper_status_broadcaster` publishes the gripper's own status on `/robotiq_gripper_status_broadcaster/status`, as a `robotiq_msgs/GripperStatus`, at the controller rate:

```bash
ros2 topic echo /robotiq_gripper_status_broadcaster/status
```

`object_detection` is the gripper's own answer to "am I holding something", and the only authoritative one. The `gripper_cmd` action's `stalled` flag relays it where `use_object_status` is on, and is a velocity heuristic elsewhere; comparing the commanded opening against the achieved one is a guess either way. The message names all four of its states, and every fault code, as constants.

Where the gripper reports no fault this cycle, `gripper_fault` and `gripper_fault_severity` read `GRIPPER_FAULT_UNKNOWN`, not `NONE`. That is what a client sees under `use_fake_hardware:=true` and `sim_topic_based:=true`, whose plugins export no fault interface. Treat it as "cannot say" rather than "healthy"; `motor_current` says the same thing with `NaN`.

The broadcaster is spawned in every hardware mode. Only the driver reports these values, so under `use_fake_hardware:=true` and `sim_topic_based:=true` it activates, says so once, and publishes nothing. `use_dummy` keeps the driver loaded and does publish. While the driver reports a link fault, the topic is silent: the driver reports no object status until the link recovers, since the last reading would be stale.

### State interfaces

The same values reach a controller as state interfaces. `robotiq_driver` exports six on the gripper joint, all read out of the status block the SDK exchanges every cycle. Read them from `/dynamic_joint_states`, or with `ros2 control list_hardware_interfaces`.

| Interface | Unit | Description |
|---|---|---|
| `position` | rad (m on a Hand-E) | From gPO. On the 2F models, the angle of the driven knuckle joint, not the opening in millimetres: `0.0` open → ~`0.8` closed on a 2F-85 and `0.77` on a 2F-140, over a linear approximation of a travel the gripper reports in 227 counts. On the Hand-E, one finger's travel: `0.0` open → `0.025` closed |
| `velocity` | rad/s (m/s on a Hand-E) | Always `0.0`. The status block carries no velocity, and the driver does not differentiate the position |
| `motor_current` | A | gCU, the motor current the manual gives as 10 mA per count, so `0.0` to `2.55` |
| `object_status` | — | gOBJ verbatim: `0` moving, `1` object held while opening, `2` object held while closing, `3` at the requested position |
| `gripper_fault` | — | gFLT as the manual numbers it: `0` none, `5` action delayed, `7` activation required, `8` over temperature, `9` no communication, `10` under voltage, `11` automatic release running, `12` internal fault, `13` activation fault, `14` overcurrent, `15` automatic release complete. The register is four bits wide, so `1`, `2`, `3`, `4` and `6` can also arrive; they are undefined faults, not "no fault" |
| `gripper_fault_severity` | — | How bad the gripper fault is: `0` none, `1` warning, `2` minor, `3` major. A major fault clears only on a reactivation. An undefined code reports `3`, so a switch over the codes above cannot silently drop one |

All six read `NaN` until the component is activated; activation seeds them from the gripper's first settled status read, and `read()` refreshes them every cycle after that. With `asynchronous_activation`, `position` reads the open position and `velocity` reads `0.0` from the start of the activation, and the other four read `NaN` until it completes — see [Activation, faults and recovery](#activation-faults-and-recovery). The sentinel matters most for `object_status`, where every value in range is meaningful — `0` is "moving", not "no reading" — so `NaN` is the only way to say the gripper has not answered yet. Test for it before comparing against `0`..`3`.

`motor_current` is motor current, **not** grip force, and it is not convertible to one.

The driver reports the fault code and its severity separately because the SDK decodes both. Publishing the raw fault byte instead would put that decoding in every consumer.

The byte also carries kFLT, the controller's own fault, which nothing exposes. Nobody has needed it, and it is a different failure from the gripper's; open an issue if you do. Both names say `gripper_` for that reason, so adding the controller's pair later needs no rename.

The codes are numbers on the wire, so the driver also names the fault in its own throttled warning, for example `reports gripper fault OverTemperature (code 8)`. An undefined code reads `Unrecognized`. A consumer that wants the name in its own output takes it from the SDK's `toString`.

None of the four beyond `position` and `velocity` are `ros2_control` standard interface names (there are `HW_IF_` constants for position, velocity and effort, and nothing for any of these), so consumers spell them out. The descriptions declare them on the real-hardware branch only — `mock_components/GenericSystem`, Gazebo and the topic-based plugin never write them — so under `use_fake_hardware:=true` all four are absent rather than wrong.

### Hardware parameters

`robotiq_driver` reads these from the `<hardware>` block of the `ros2_control` description (`robotiq_description/urdf/<model>.ros2_control.xacro`):

| Parameter | Default | Description |
|---|---|---|
| `gripper_closed_position` | *required* | Joint position at a fully closed gripper, in radians on the 2F models and metres on the Hand-E — the scale of the linear position mapping |
| `gripper_profile` | `2f_85` | The SDK device profile whose register counts span the position mapping: `2f_85`, `2f_140`, `hand_e`, `hand_e_100` or `hand_e_c10`. Every shipped description sets it; the C10's endpoints are the Hand-E's (gPO 3 ↔ 250), measured on a C10. Leaving it out keeps the 2F-85's and logs a deprecation warning, as it is required from the next major release; an unknown name fails the component |
| `COM_port` | `/dev/ttyUSB0` | Serial port |
| `baudrate` | `115200` | Must match the gripper's persisted setting, which is why it is also a launch argument, `baudrate:=<rate>`. Rejected outside 1..1000000. Most units stay at 115200; the gripper's own rate is changed in the Robotiq User Interface (*Modbus RTU Parameters*), not from here, and the gripper must be rebooted afterwards |
| `timeout` | `0.5` | Per-transaction serial timeout, in seconds |
| `slave_address` | `0x09` | Modbus slave address; `0x09` as the manual prints it, a bare number as the decimal it looks like. Must match the address set in the Robotiq User Interface (*Modbus RTU Parameters*) |
| `connection_frequency` | `100` | Rate of the SDK's background exchange cycle, in Hz; `0` free-runs |
| `activation_timeout` | `15` | Seconds allowed for activation and for fault recovery |
| `asynchronous_activation` | `false` | Activate the gripper off the control loop instead of blocking the transition to active — see [Activation, faults and recovery](#activation-faults-and-recovery). Read like `use_dummy`. The gripper macros take it as the `asynchronous_activation` argument; like `gripper_max_speed`, the top-level `robotiq_gripper.urdf.xacro` and the launch files do not pass it through, so set it from a description that calls a macro |
| `gripper_max_speed` | from `gripper_profile` | The speed at rSP `255`. rSP spans the SDK profile's speed range: as is on the 2F models, halved on the Hand-E family, whose joint is one finger. rSP `0` is the gripper's slowest motion, not a standstill, so a request below it lands on rSP `0`. Set `gripper_max_speed` only for a gripper whose top speed differs from its profile's: it moves the top of the span, not the gripper's real speed, so it does not cap the speed; `gripper_speed_multiplier` does. Rejected unless finite and above zero; one at or below the profile's floor scales from `0`. `normalized_gripper_cmd` reads it the same way |
| `gripper_max_force` | `235` N | Full scale used to turn the effort command interface into an rFR register fraction, from zero up: unlike speed, no floor is published for the 2F range. `normalized_gripper_cmd` reads it from the description to command the same register. rFR caps the motor current rather than the applied force — see [Commanding the gripper](#commanding-the-gripper). Command-side only, and nothing scales a state interface by it. The Hand-E description sets `185` N and the Hand-E C10's `175` N, its joint's limit. Rejected unless finite and above zero |
| `gripper_speed_multiplier` / `gripper_force_multiplier` | `1.0` | Initial fractions published on those interfaces: of the speed range from its floor, and of `gripper_max_force` |
| `use_dummy` | `false` | Drive a fake gripper instead of hardware. Off for the usual falsey spellings — empty, `0`, `false`, `no`, `off`, in any case — on for anything else |

A malformed value is reported and the default stands; only the position mapping fails the transition: `gripper_closed_position` missing, malformed, zero or non-finite, or an unknown `gripper_profile`. A speed or force command the driver cannot turn into a register leaves that register at its previous value.

Changed in 1.4.0: speed commands scale from the profile's slowest speed rather than from zero, because rSP `0` is the gripper's slowest motion and not a standstill — the bottom of the register band used to be spent asking for speeds the gripper cannot reach. A given speed therefore reaches the gripper as a lower register than it did in 1.3.0.

> `use_dummy` selects the SDK's fake gripper: no port is opened, activation is instant, and the fingers report wherever they were last commanded. It keeps the real plugin loaded, so the gripper and activation controllers still bind. That is what distinguishes it from the `use_fake_hardware:=true` launch argument, which swaps the plugin out for `ros2_control`'s `mock_components/GenericSystem`.

### Several grippers in one description

Instantiate the gripper macro once per gripper, each with its own `name` (the `ros2_control`
component) and `prefix`. The prefix lands on every link, joint and on the reactivation GPIO, so no
interface name repeats:

```xml
<xacro:include filename="$(find robotiq_description)/urdf/robotiq_2f_85_macro.urdf.xacro" />

<xacro:robotiq_gripper name="LeftGripper" prefix="left_" parent="left_tool0" com_port="/dev/ttyUSB0">
  <origin xyz="0 0 0" rpy="0 0 0" />
</xacro:robotiq_gripper>
<xacro:robotiq_gripper name="RightGripper" prefix="right_" parent="right_tool0" com_port="/dev/ttyUSB1">
  <origin xyz="0 0 0" rpy="0 0 0" />
</xacro:robotiq_gripper>
```

Each gripper then gets its own controllers, pointed at its prefixed joint and GPIO; for the
activation controller that is `reactivate_gpio`:

```yaml
left_activation_controller:
  ros__parameters:
    reactivate_gpio: left_reactivate_gripper
right_activation_controller:
  ros__parameters:
    reactivate_gpio: right_reactivate_gripper
```

A description without a prefix keeps the GPIO name `reactivate_gripper`, which is also the
parameter's default, so a single-gripper setup needs no change. Two limits remain: each gripper
needs a serial port of its own, as two grippers on one port are not supported yet, and
`robotiq_gripper_status_broadcaster` reports only the first gripper in the description.

### Activation, faults and recovery

Activating the hardware component runs the gripper's reset handshake: it clears any latched fault and runs the calibration sweep. **It therefore releases any grip and moves the fingers through their full range** — activate with the workspace clear. Deactivating clears the command block including rACT, which resets the gripper and likewise releases any grip. This is what the driver has always done; the SDK exposes a conservative alternative (leave a healthy gripper alone, refuse to reset a faulted one) that is not wired up here yet.

With `asynchronous_activation`, activating the component starts the reset handshake in the background and returns at once, so the component is active before the gripper is. Until the activation completes, with the fingers back at the open position:

- the position state and command read the open position. It is a placeholder for where the activation ends, not a reading: the fingers close and re-open during the activation, so for about two seconds it differs from what the gripper reports,
- `motor_current`, `object_status`, `gripper_fault` and `gripper_fault_severity` read `NaN`,
- commands are discarded, not deferred: once the activation completes, the position command reads where the fingers settled,
- a reactivation request starts no recovery; the activation's result answers it on `reactivate_gripper_response`, or `0.0` if the component is deactivated first,
- deactivating, cleaning up or shutting down the component waits for the rest of the activation, which `activation_timeout` bounds, and the controller manager serves no hardware meanwhile.

If the activation fails, the next `read()` returns an error.

A fault can also be cleared without cycling the lifecycle state, by writing to the `<prefix>reactivate_gripper/reactivate_gripper_cmd` command interface (exposed as a GPIO on the description, and driven by `robotiq_activation_controller`, whose `reactivate_gpio` parameter names that GPIO and defaults to the unprefixed `reactivate_gripper`) — same handshake, same consequences. `reactivate_gripper_response` reads `1.0` once the recovery succeeds and `0.0` when it fails (the failure is also logged). A deactivation arriving while a recovery is in flight waits for it to finish before resetting.

`activation_timeout` bounds both. The old driver had no timeout and could block the transition indefinitely.

The controller's `~/reactivate_gripper` service (`std_srvs/Trigger`) returns `success: true` once the response reads `1.0`. It returns `success: false`, with the reason in `message`, as soon as it cannot write either interface or the response reads `0.0`, or when no answer arrives within `reactivate_timeout` seconds (default `20`). Keep `reactivate_timeout` longer than the driver's `activation_timeout`, which bounds the recovery itself.

### RViz

Pass `launch_rviz:=true` to open RViz with the gripper model (default config from `gripper_model`: `robotiq_description/rviz/view_urdf_2f_140.rviz` for the 2F-140, `view_urdf.rviz` otherwise); the joints update live from `joint_state_broadcaster`. Override with `rvizconfig:=/path/to/your.rviz`. Args combine — e.g. `use_fake_hardware:=true launch_rviz:=true` to visualize without hardware. Running via `docker/run.sh` already forwards X11, so the RViz window displays from inside the container (if it can't connect to the display, run `xhost +local:root` on the host once).

#### Visualizing the model without hardware

To inspect the model in RViz with no gripper attached (no `ros2_control`), use the visualization-only launch — `robot_state_publisher`, RViz, and a `joint_state_publisher_gui` slider:

```bash
ros2 launch robotiq_description view_gripper.launch.py gripper_model:=2f_85  # or 2f_140, hand_e, hand_e_c10
```

`gripper_model` picks the description and the RViz view; without it the launch shows the 2F-85. `model:=` loads a description of your own instead, and gets `gripper_model` only when you pass it, so a file that names its gripper renders as it is. `rvizconfig:=` overrides the view. On the 2F-85, drag the `robotiq_85_left_knuckle_joint` slider; the five finger joints follow it via URDF `mimic` (≈ `0.0` open → ~`0.8` closed).

Goal-based commanding also works without hardware: `robotiq_control.launch.py use_fake_hardware:=true launch_rviz:=true` brings up all four controllers against `mock_components/GenericSystem`, and `gripper_cmd` goals drive the model — the five finger joints follow the knuckle via URDF `mimic`, exactly as on hardware. Use the slider above when you want to pose the model by hand instead.

Mock and hardware publish the same `/joint_states` contract on every distro: the knuckle joint alone, with `robot_state_publisher` deriving the mimicked finger joints from the URDF. Only the Gazebo and topic-based paths (`sim_gazebo`, `sim_topic_based`) declare the mimicked joints to `ros2_control`, since those simulators supply their own joint state.

### Troubleshooting

**Spawners hang or reach the wrong `/controller_manager`.** Another ROS 2 system on the same network and DDS domain (0 by default) is visible to this one, so its nodes and services mix with yours. Set `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` (Jazzy and later) or a free `ROS_DOMAIN_ID` in every shell before launching.

## Testing

Unit tests live in each package's `test/` (or `tests/`) directory and run without hardware. Build and run all tests from the repository root:

<!-- Humble EOL: simplify the distro list in the source line below. -->

```bash
source /opt/ros/jazzy/setup.bash    # or humble / lyrical
colcon build
colcon test
colcon test-result --verbose
```

To scope to a single package, pass `--packages-select <package>` to `colcon build` and `colcon test`.

Test executables land under `build/<package>/`, mirroring the package's test-directory layout; run one directly for gtest options such as `--gtest_filter`:

```bash
./build/<package>/test/<test_executable> --gtest_filter='<TestSuite>.*'
```

<!-- Humble EOL: simplify the distro list below. -->
CI builds the packages and runs their unit tests on pull requests, once per supported distro — Humble, Jazzy and Lyrical ([`ci-ros-build-test.yml`](.github/workflows/ci-ros-build-test.yml)).

## Docker

The `docker/` folder provides scripts to build and run the TSF-85 and 2F grippers inside a container. The image build fetches both SDKs through their vendor packages, and `run.sh` fetches the tactile sensor's udev and device-discovery scripts from the same [robotiq-sdk](https://github.com/robotiq/robotiq-sdk) release, so both need network access.

| Script | Description |
|---|---|
| `run.sh` | Builds a single ROS 2 image with the **whole workspace** (sensor + grippers) and launches a shell with that product's devices mapped: `./run.sh [gripper\|sensor\|both]`. |
| `sensor_install.sh` | Sets up udev rules and permissions for bare-metal (non-Docker) use |

> `Dockerfile_TSF85_ROS2` and `build_launch_docker_ros2.sh` are kept as deprecation shims pointing to `Dockerfile` / `run.sh sensor`.

The `Dockerfile` is a multi-stage build: a `builder` stage compiles the workspace, and a slim `runtime` stage (the default) ships only the built workspace plus runtime deps — no compiler, no colcon/rosdep, no test deps.

Build it directly (the context **must** be the repo root — the Dockerfile `COPY`s `robotiq_tsf/`, `robotiq_tactile_sdk_vendor/` and `grippers/`):

```bash
docker build -f docker/Dockerfile -t robotiq_ros2:jazzy .
```

Build options:

<!-- Humble EOL: simplify the distro list below. -->
- `--build-arg ROS_DISTRO=…` (default `jazzy`) — `humble`, `jazzy` and `lyrical` are all built in CI.
- `--build-arg WITH_GUI=false` — **headless**: drop rviz2/rqt/joint-state-publisher-gui (and their mesa/Qt/VTK), for a much smaller image on robots that don't visualize.
- `--target builder` — a **dev** image with the full toolchain, for building inside the container.

```bash
docker build --build-arg WITH_GUI=false -f docker/Dockerfile -t robotiq_ros2:jazzy-headless .
docker build --target builder -f docker/Dockerfile -t robotiq_ros2:dev .
```

Then run it with the sensor/gripper devices mapped via `./docker/run.sh [gripper|sensor|both]`.

Pick the distro with `ROS_DISTRO` (default `jazzy`); each one gets its own image
tag and container name, so switching does not reuse the other's build:

<!-- Humble EOL: delete the humble line from the example below. -->

```bash
./docker/run.sh gripper                      # robotiq_ros2:jazzy   / robotiq_ros2_jazzy
ROS_DISTRO=humble  ./docker/run.sh gripper   # robotiq_ros2:humble  / robotiq_ros2_humble
ROS_DISTRO=lyrical ./docker/run.sh both      # robotiq_ros2:lyrical / robotiq_ros2_lyrical
```

The gripper MCP server ships as a second image layered on this one
(`mcp/Dockerfile`, `docker/docker-compose.yml`); see the Docker section of
[`mcp/README.md`](mcp/README.md).
