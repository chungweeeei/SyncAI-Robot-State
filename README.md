# syncai_robot_state (Rust)

The ROS 2 package `syncai_robot_state`, written with [`ros2_rust`](https://github.com/ros2-rust/ros2_rust)
(`rclrs` 0.8). It aggregates the robot's status sources into one `syncai_common/RobotState` at 1 Hz
and owns the robot's [state machine](#the-state-machine).

**Its external interface is a cross-repository contract**, with `syncai_backend` above all: the node
name `syncai_robot_state`, the executable `robot_state_node`, parameter names, topics, message
types, QoS, the three services it serves and the one it calls. Widening a field is free; changing or
removing one is not.

**This repo is itself a single colcon package** (`package.xml` / `Cargo.toml` at the root). Like its
sibling SyncAI-Robot-Driver-Manager, it is pulled into SyncAI-Robot-Workspace with vcstool as
`src/syncai_robot_state`, and the Workspace's nav, mapping and maintenance sessions start it.

## The node

```
 TF: map -> <robot_id>/base_link ─────┐  (syncai_localizer + syncai_lio_bridge)
 TF: map -> <robot_id>/pointlio_body ─┤  (z only: syncai_localizer + Point-LIO)
 localization_status ─────────────────┤  (syncai_localizer: map, converged, pose_epoch)
 odom ────────────────────────────────┤  (syncai_lio_bridge)
 wifi_status, get_mode (polled) ──────┼─► syncai_robot_state ─┬─► robot_state ───────► syncai_backend
 battery_state, motor_states_low_rate ┤                       └─► fleet/robot_state ─► syncai_dds_bridge
 mode, safety_locked, driver_status ──┘  (syncai_driver_manager)                       (the other robots)

 syncai_backend ── begin_task / end_task ──► syncai_robot_state   (every task run, a schedule's too)
 syncai_backend ── set_robot_state ────────► syncai_robot_state   (the operator's Confirm control)
```

Most of the message is a straight copy. **`state` is the exception**: it rolls up a state machine
this node owns, and through `begin_task` it is a decision the backend obeys. Refusing a task is the
whole of it: nothing here commands the robot.

A message goes out at `publish_rate`, and at once after every transition of the state machine.

### Interfaces

All names are relative, so they inherit the `<robot_id>` namespace, except `/tf` and `/tf_static`:
TF is global in ROS 2, which is why the launch file prefixes the FRAME names instead.

| Direction | Name | Type | QoS |
|---|---|---|---|
| Publish | `robot_state` | `syncai_common/RobotState` | BEST_EFFORT, VOLATILE, KeepLast(1) |
| Publish | `fleet/robot_state` | `syncai_common/FleetRobotState` | the same |
| Subscribe | `odom_topic`: `odom` | `nav_msgs/Odometry` | SensorData |
| Subscribe | `battery_state_topic`: `battery_state` | `sensor_msgs/BatteryState` | SensorData |
| Subscribe | `wifi_status_topic`: `wifi_status` | `syncai_common/WifiStatus` | BEST_EFFORT, VOLATILE, KeepLast(1) |
| Subscribe | `motor_states_topic`: `motor_states_low_rate` | `syncai_common/MotorStates` | SensorData. The driver's 20 Hz copy of `motor_states` (~200 Hz): only the latest sample is used |
| Subscribe | `mode_topic`: `mode` | `std_msgs/Int32MultiArray` | RELIABLE, VOLATILE, KeepLast(10) |
| Subscribe | `safety_locked_topic`: `safety_locked` | `std_msgs/Bool` | RELIABLE, TRANSIENT_LOCAL, KeepLast(1) |
| Subscribe | `driver_status_topic`: `""` (M20: `driver_status`) | `syncai_common/DriverStatus` | RELIABLE, TRANSIENT_LOCAL, KeepLast(1) |
| Subscribe | `localization_status` | `syncai_common/LocalizationStatus` | RELIABLE, TRANSIENT_LOCAL, KeepLast(1) |
| Subscribe | `/tf`, `/tf_static` | `tf2_msgs/TFMessage` | RELIABLE, KeepLast(100); `/tf_static` also TRANSIENT_LOCAL |
| Service | `set_robot_state` | `syncai_common/SetRobotState` | The operator's switch: confirm / withdraw the position, release an error |
| Service | `begin_task` | `syncai_common/BeginTask` | May this task start? An acceptance is the transition to `RUNNING` |
| Service | `end_task` | `syncai_common/EndTask` | How an accepted task ended |
| Service client | `get_mode` | `syncai_common/GetMode` | Polled at `mode_poll_rate`, at most one request in flight |

**Seven topic names are parameters**, set per robot model; the names above are the code defaults,
which are the G23's. An empty name is **not subscribed**, logged once at startup, and the fields it
feeds stay at their defaults, as they do while a publisher is missing. The QoS is fixed in code.

**A QoS mismatch is silent**: the two sides never match and nothing is received. Check with
`ros2 topic info /<robot_id>/<topic> --verbose`, and change both sides together.

- `mode`, `safety_locked`, `driver_status` and `localization_status` are published on a change only,
  so a dropped sample is not made good by the next one: they are RELIABLE. The last three are also
  latched, because this node may start after the last change. Against a publisher relaxed to
  VOLATILE, `safety_state` would read `false`, a standing fault would go unheard, and the position
  could never be confirmed.
- `robot_state` is best effort: a subscriber with the default rclcpp / rclpy QoS receives nothing.

**`fleet/robot_state`** is the other robots' copy: no motors, wifi or gait controller, plus the
robot's `footprint` and the loaded map's `map_frame`. `syncai_dds_bridge` sends it to the fleet's
`/robot_state`. `map_frame` is FNV-1a 64 of `map/<name>/poses.txt`, the same value Octo3D's
`mapFrameId()` computes: two robots share coordinates only where it is equal. The path is relative,
so **a node not started from the workspace root publishes an empty `map_frame`**, with no error.

### Parameters

| Parameter | Default | Set by |
|---|---|---|
| `robot_id` | `""` (yaml: `default_robot`) | the INI's `[system] robot_id`, also the node's namespace |
| `map` | `""` | the INI's `[map] name`. Reported until `localization_status` names the loaded map |
| `global_frame` | `map` | — (stays unprefixed) |
| `base_frame` | `base_link` | the launch: `<robot_id>/base_link` |
| `body_frame` | `pointlio_body` | the launch: `<robot_id>/pointlio_body` |
| `lidar_frame` | `lidar_top_imu` | the model file, prefixed with `<robot_id>/` by the launch |
| the seven `*_topic` | the table above | the model file |
| `footprint` | `""` (none) | the model file: the costmaps' `footprint`, `"[[x, y], …]"` in base_link |
| `latch_on_task_failure` | `true` | the params file; the M20's model file sets `false`, for loop testing |
| `publish_rate`, `mode_poll_rate` | `1.0` Hz | the params file |
| `low_battery_warn_percentage` / `low_battery_clear_percentage` | `20.0` / `25.0` % | the params file. A clear value not above the warn value is rejected and both fall back to 20 / 25 |

All are read once at startup and declared read-only, so `ros2 param set` is rejected.

The launch (arguments `system_config:=`, default `~/robot_ws/config/system.ini`, and `params_file:=`)
loads these in order, a later one winning key by key:

```
params/robot_state_params.yaml                     every model
params/models/<robot_model>.yaml                   [system] robot_model, g23 when absent
params/models/<robot_model>/<source>.yaml          [sensor.lidar] source, unless it is the model's own lidar
{ robot_id, map, the three robot frames }          from the INI
```

- **It refuses to start** on a missing model or source file, or when they leave out one of the seven
  topics, `lidar_frame` or `footprint` (`MODEL_KEYS`): the code defaults are the G23's, and another
  robot on them would look healthy with half its state missing. A new file needs a colcon build.
- **`mid360`, `mid360s` and `robosense` are the models' own lidars** (`OWN_LIDARS`) and add no file.
  The M20's `seyond` sets `lidar_frame: seyond1_imu`.
- **`lidar_frame` is the link of the IMU Point-LIO's body frame is**, not the lidar's: G23
  `lidar_top_imu`, M20 `imu`. It must be the link `syncai_lio_bridge` closes on.
- **On the M20** `mode_topic` is empty and `motor_states_low_rate` has no publisher, so
  `low_level_mode`'s policy and motion states and `motor_status` stay empty (`m20.yaml` has why).

### The state machine

`map → base_link` existing says nothing about where the robot is: the localizer broadcasts it before
anything has converged, and through a map switch. So a position counts only once an operator has
confirmed it, and this node is the one judge of whether a task may start. The localizer and the
driver report facts; `lifecycle.rs` decides.

```
start ──► UNINITIALIZED ──set_robot_state(IDLE), needs converged──► IDLE
IDLE ──begin_task accepted──► RUNNING ──end_task(COMPLETED / CANCELED)──► IDLE
RUNNING ──end_task(FAILED)──► ERROR ──set_robot_state──► IDLE or UNINITIALIZED
IDLE ──another pose_epoch / set_robot_state(UNINITIALIZED)──► UNINITIALIZED
any ──driver_status: an emergency stop / a PROTECTION fault──► ERROR
```

`state`, most severe first (`health::derive_status`):

| `state` | Condition |
|---|---|
| `ERROR` | a task ended `FAILED` (unless `latch_on_task_failure: false`, where it is only logged), or the robot's controller reported an emergency stop or a `PROTECTION` fault. **Latched** until `set_robot_state`. Refuses **every** task |
| `UNINITIALIZED` | no operator has confirmed the localizer's current estimate, or there is no `map → base_link`. Refuses a task that needs the position (MOVE / PATROL / CHARGE) |
| `RUNNING` | a task `begin_task` accepted and `end_task` has not closed. One at a time |
| `CHARGING` | latched: engaged by a `battery_state` reading `CHARGING`, released only by one reading `DISCHARGING` |
| `WARNING` | battery below the warn threshold, latched until above the clear one |
| `IDLE` | otherwise |

`state_message` says why in one sentence for an operator; `localization_converged` says the position
*can* be confirmed.

**The order is part of the contract.** `UNINITIALIZED` sits above `RUNNING` so that "neither `ERROR`
nor `UNINITIALIZED`" reads as "the position is confirmed"; the price is that a posture task on an
unconfirmed robot reads `UNINITIALIZED` while it runs. `ERROR` is first because it stops every task
and only a person ends it.

**A confirmation is a remembered `pose_epoch`, not a flag.** The robot is confirmed for as long as
the localizer still reports the epoch `set_robot_state(IDLE)` stored. A map switch, a new initial
pose, an auto-localize and a restarted localizer all change it, so each withdraws the confirmation,
even when the new guess converges between two samples. A converged boot guess confirms nothing.

**`begin_task`** is the first activity of every task run. Refusals, in the order they are judged:

| Code | When | Applies to |
|---|---|---|
| `ERROR_LATCHED` | an error is latched | every task |
| `NOT_INITIALIZED` | the position is not confirmed, or there is no pose | a task with `needs_localization` |
| `BUSY` | another `task_id` is running | every task |

A refusal changes nothing. An acceptance *is* the transition, so two runs cannot both be let through.
It is idempotent per `task_id`, judged before anything else: a caller that lost the first answer
would otherwise read `BUSY` against itself and never send the `end_task` that frees the robot.

**`end_task`** is matched by `task_id` and is a no-op otherwise, so a repeated report is harmless and
a run this node forgot (it restarted mid-task) latches nothing.

**`set_robot_state`** is the only way into "confirmed" and the only way out of `ERROR`. A refusal
releases nothing:

| Code | When |
|---|---|
| `INVALID_TARGET` | anything but `IDLE` or `UNINITIALIZED`: the rest are derived |
| `FAULT_ACTIVE` | either target, while the robot's controller still reports what latched `ERROR` |
| `NOT_CONVERGED` | `IDLE` without a converged estimate: no localizer heard from (the whole mapping session), no map, or a guess that has not landed |

Either target also drops a task still counted as running: that is the recovery for a workflow
terminated from outside, whose `end_task` never comes. Refusing the switch under a live task is
therefore the backend's job, from its own job list.

**Faults of the robot's own controller** (`driver_status`, the M20's today):

- **The latch outlives the report.** An M20 leaves its soft emergency stop by itself after 3 s and is
  then lying on the floor with nothing else saying why.
- A robot that went quiet (`link_alive: false`) is judged on its last word; a lost link by itself is
  not a fault.
- Everything reported while latched is added to the one reason, since the stop and the code that
  explains it arrive separately. A driver fault takes the message over a failed task's.
- A `WARNING` code latches nothing; it is shown in `state_message` when there is nothing else to say.
- **Nothing stops a running task on a driver fault**: this node cannot, and the backend does not read
  `state` while a job runs. The task stays counted until its own `end_task`.

**In memory only.** A restart is `UNINITIALIZED` with no error and no task: it can forget a
confirmation, never invent one.

**`CHARGING` is latched** because `power_supply_status` is the sign of the pack's **net** current with
a 0.1 A deadband, and a nearly full pack's current tapers into it with the robot still on its
charger. It is not a percentage rule: a full robot idling elsewhere must not read `CHARGING`.

## Developing

ROS 2 has no official macOS support, so the build runs in a Linux container: edit on the host, build
in the Dev Container (`.devcontainer/`: ROS 2 Humble, Rust 1.85, `rclrs` built from source into
`/opt/ros2_rust_underlay`). It is only for this repo on its own; the Workspace builds the package
with its own image.

1. In VS Code, **Dev Containers: Reopen in Container**; or `devcontainer up --workspace-folder .`,
   then `docker exec -it syncai-robot-state bash -l`. The first run compiles the underlay (slow),
   then imports `syncai_common` and builds once.
2. Build and check:

```bash
cd /workspace && colcon build --symlink-install --packages-select syncai_robot_state
cd /workspace/src/syncai_robot_state
cargo fmt
cargo clippy --target-dir /workspace/build/.clippy --all-targets
cargo test --target-dir /workspace/build/.clippy
```

CI (`.github/workflows/ci.yml`, every push to `main` / `dev` and every PR) runs the same in the Dev
Container image; `.github/scripts/ci.sh` reproduces it by hand inside the container.

**`syncai_common`**, the stack's shared `msg` / `srv` / `action` package, is
[SyncAI-Robot-Interface](https://github.com/chungweeeei/SyncAI-Robot-Interface), imported from its
`dev` branch by `interface.repos`. Change messages there. To update it, in the container:

```bash
cd /workspace && vcs import --force < src/syncai_robot_state/interface.repos   # discards local changes
```

### Running it without the robot

Use a `ROS_DOMAIN_ID` of its own, in every terminal, so the fakes never reach a real robot. The M20's
file is loaded for `driver_status`; `latch_on_task_failure` is put back on.

```bash
export ROS_DOMAIN_ID=77
ros2 run syncai_robot_state robot_state_node --ros-args -r __ns:=/default_robot \
    --params-file params/robot_state_params.yaml --params-file params/models/m20.yaml \
    -p latch_on_task_failure:=true
```

```bash
export ROS_DOMAIN_ID=77

# The publisher is best effort: without the flag echo receives nothing
ros2 topic echo --qos-reliability best_effort /default_robot/robot_state

# A pose 1 m / 2 m out, rotated 90 degrees. Without a pointlio_body its own z is reported, with a warning
ros2 topic pub -r 10 /tf tf2_msgs/msg/TFMessage \
  "{transforms: [{header: {frame_id: map}, child_frame_id: base_link, transform: \
    {translation: {x: 1.0, y: 2.0, z: 0.0}, rotation: {z: 0.7071068, w: 0.7071068}}}]}"

# The localizer's part: converged, and still UNINITIALIZED (0). Confirm it -> IDLE (1)
ros2 topic pub --once --qos-reliability reliable --qos-durability transient_local \
  /default_robot/localization_status syncai_common/msg/LocalizationStatus \
  "{map: office, converged: true, pose_epoch: 7}"
ros2 service call /default_robot/set_robot_state syncai_common/srv/SetRobotState "{state: 1}"

# RUNNING (2), then ERROR (4); set_robot_state again releases it
ros2 service call /default_robot/begin_task syncai_common/srv/BeginTask \
  "{task_id: t1, needs_localization: true}"
ros2 service call /default_robot/end_task syncai_common/srv/EndTask \
  "{task_id: t1, outcome: 2, reason: 'the goal is occupied'}"

# An emergency stop -> ERROR, refused FAULT_ACTIVE (3) until the same topic reports it gone
ros2 topic pub --once --qos-reliability reliable --qos-durability transient_local \
  /default_robot/driver_status syncai_common/msg/DriverStatus \
  "{link_alive: true, motion_state: 2, motion_state_name: 'soft emergency stop', soft_estop: true}"

# Confirmed and idle: 0.19 -> WARNING (3), 0.22 holds it, 0.26 clears it; 0.0 (a corrupt BMS token)
# changes nothing
ros2 topic pub -r 5 /default_robot/battery_state sensor_msgs/msg/BatteryState \
  "{percentage: 0.19, present: true}"
```

Another `pose_epoch` on `localization_status` withdraws the confirmation.

## Design notes

* **The reported z is base_link's real height, not the z of `map -> base_link`.** syncai_lio_bridge
  projects that chain to the plane for the 2D nav stack, so its z is 0 on every storey. The height
  comes through the one chain that climbs: `(map <- body_frame) · (base <- lidar_frame)⁻¹`, in full
  3D because on a stair the IMU's forward offset moves its height too. x / y / yaw and
  `localization_valid` stay with `map -> base_link`; while the lidar chain is missing the planar z is
  reported with a throttled warning.
* **TF is looked up by this package** (`tf.rs`), since rclrs has no `tf2_ros`. Only the newest
  transform per child frame is kept, so once `map -> base_link` has been seen `localization_valid`
  stays true, even if the localizer dies. tf2 would not catch that either.
* **`RobotState.mode` is polled** because sys_manager derives it and publishes no topic. It reads
  `AUTO` until the first answer and lags a switch by up to two poll periods.
* **`wifi_info` is a JSON string whose bytes the backend parses**: keys in alphabetical order, and no
  sample is the literal `null`.
* **`motor_status.timestamp` is seconds here but nanoseconds on the `motor_states` topic.**

## Known limits

* **No input has a freshness check.** The last battery sample never expires: a driver that died at
  80 % reads `IDLE` for good. A localizer that died converged leaves a confirmed robot confirmed, and
  going lost does not withdraw a confirmation: its health is not on the topic, on purpose.
  `low_level_mode` is `0 / 0 / false` before the first sample and also for a genuine "PPO / Stand,
  lock released". `motor_status.timestamp` advancing is the nearest proxy for a live driver.
* **The gate is only as wide as its callers.** A goal sent straight to `navigate_to_goal` (rviz, the
  CLI) and the console's teleop are accepted in any state.
* **A running task is never timed out.** If its `end_task` never comes, the robot answers `BUSY` until
  an operator's `set_robot_state`.
* **A failed task's `ERROR` does not survive a restart of this node.** A driver fault still reported
  is latched again from the latched `driver_status`.
