# CLAUDE.md

The ROS 2 package `syncai_robot_state`, in Rust (`rclrs` 0.8): it aggregates the robot's status
sources into one `syncai_common/RobotState` at 1 Hz, and owns the robot's state machine
(`set_robot_state` / `begin_task` / `end_task`).

**README.md is the reference** for the interfaces, the parameters and their layers, the state machine
and the known limits. Read the section you are about to change, and update it in the same change.
This file is what an editor needs besides that.

**The external interface is a contract with `syncai_backend`** and, for `fleet/robot_state`, with
`syncai_dds_bridge` and the other robots. Widening a field is free; changing or removing a name,
type, QoS or parameter is a cross-repository change. What the backend relies on in the state machine:

- the rollup's order (`ERROR` > `UNINITIALIZED` > `RUNNING` > …), which lets a reader take
  "confirmed" off `state`;
- `begin_task` idempotent per `task_id`, and `end_task` a no-op for an unknown one: its retries need
  both;
- `ERROR` released only by `set_robot_state`.

The repo root is the package itself; SyncAI-Robot-Workspace pulls it into `src/syncai_robot_state`
with vcstool. `interface.repos` and `.devcontainer/` are only for developing it on its own. Layout and
conventions are shared with SyncAI-Robot-Driver-Manager.

## Build and test

The host has no ROS: only `cargo fmt` works there. Everything else runs in the Dev Container
`syncai-robot-state` (`devcontainer up --workspace-folder .`), where `/workspace` is a named volume
and this repo is mounted at `/workspace/src/syncai_robot_state`.

```bash
docker exec syncai-robot-state bash -lc 'cd /workspace && colcon build --symlink-install --packages-select syncai_robot_state'
docker exec syncai-robot-state bash -lc 'cd /workspace/src/syncai_robot_state && cargo fmt --check'
docker exec syncai-robot-state bash -lc 'cd /workspace/src/syncai_robot_state && cargo clippy --target-dir /workspace/build/.clippy --all-targets'
docker exec syncai-robot-state bash -lc 'cd /workspace/src/syncai_robot_state && cargo test --target-dir /workspace/build/.clippy'
```

- Before finishing: zero warnings from build / clippy / fmt, and all tests pass. CI runs the same
  (`.github/scripts/ci.sh`); keep the script and this list in step.
- `cargo` needs one `colcon build` first, which generates `/workspace/.cargo/config.toml`. If
  `syncai_common` is missing (a fresh volume), `cd /workspace && vcs import < src/syncai_robot_state/interface.repos`.
- Ignore warnings from `/opt/ros2_rust_underlay/...` and "Patch `<pkg>` was not used in the crate graph".
- **Without the Dev Container**, the Workspace's `syncai-robot-base` image builds and tests it too
  (Rust 1.89; `rustup component add clippy` first). Use a copy of the repo and `syncai_common`.
- **A build rewrites `Cargo.lock`**: colcon-ros-cargo's patch drops the `source` / `checksum` lines of
  `rclrs` and `rosidl_runtime_rs`. Do not commit that diff.
- The launch file has no tests: after editing it, start it with a hand-written `system_config:=` INI.

### Running a test node

- The Dev Container is on the host network with `ROS_DOMAIN_ID=2`, shared with the driver manager's,
  so its graph may include a real robot. Nothing here can move it, but **`export ROS_DOMAIN_ID=77`
  before publishing fake topics** (README, "Running it without the robot").
- **Stop it with `pkill -x robot_state_node`.** `pkill -f` inside `docker exec ... bash -lc '...'`
  matches the exec's own command line and kills the shell; killing the `ros2 run` wrapper leaves the
  node running, and two nodes at 1 Hz look like one at 2 Hz.

## Architecture (`src/robot_state_node/`)

| File | Responsibility |
| --- | --- |
| `mod.rs` | Wiring: parameters → publishers → one worker → subscriptions, services, timers |
| `parameters.rs` | The load-time parameters (all read-only), and Hz → period |
| `state.rs` | The worker's payload: sample intake, the publish tick, building both messages |
| `subscribers.rs` | The ten subscriptions, their QoS, and the message → plain type conversion |
| `services.rs` | The three services: request → `Lifecycle` → log, publish, response |
| `lifecycle.rs` | **Pure**: the state machine and every sentence an operator reads about it |
| `health.rs` | **Pure**: the battery latches and the `state` rollup (`derive_status`) |
| `tf.rs` | **Pure**: the TF buffer and lookup replacing `tf2_ros` |
| `wifi.rs` | **Pure**: `WifiStatus` → the `wifi_info` JSON string |
| `fleet.rs` | The map frame (reads `map/<name>/poses.txt`) and the `footprint` parameter |
| `mode_poll.rs` | The `get_mode` client poll |

- **New logic goes in a pure module, with unit tests.** ROS messages are converted at the
  subscription boundary, so the tests need no ROS environment.
- **One worker, no lock.** Every callback runs on ONE rclrs `Worker` and none of them blocks. A second
  worker would buy a lock and nothing else.
- **The loaded map is `RobotStateData::loaded_map()`**, never `config.map`: a map switch does not
  restart this node.
- **A new per-model parameter** goes in every `params/models/*.yaml` and the launch's `MODEL_KEYS`. A
  new own lidar goes in `OWN_LIDARS` here and in every launch that has a copy.

## rclrs pitfalls

- **Params YAML keys do not expand wildcards**: only `/**` or the node's full name match.
  `/**/syncai_robot_state` is silently ignored and everything falls back to the code defaults.
- **Message packages go in `<depend>` in `package.xml`, not in `Cargo.toml`**; without it
  `ros_env::<pkg>` does not exist.
- **`ros-env` is 0.2 here and 0.3 inside rclrs**, and their message types are incompatible. Do not use
  rclrs helpers that return message types (`Time::to_ros_msg`); build them from `Time::nsec`.
- **A worker is a callback group**: `worker.create_*` callbacks are `FnMut(&mut Payload, Msg)` and
  never overlap; `node.create_*` ones queue on the executor's thread.
- **A client's `call_then` callback runs outside the worker**, so it would need a lock. `Client::call`
  returns a `Promise` that a worker callback can `try_recv` on a later tick (`mode_poll.rs`).
- **No `prune_pending_requests`**: a request given up on stays in the client's board until its reply.
- **The log macros take `&Logger`**: `log_warn!(&self.logger, ..)`; `self.logger.throttle(d)` works as
  it is.
- **No SIGINT handler**: Ctrl-C ends the process and `Drop` does not run. A process backgrounded with
  `&` in a script ignores SIGINT; send SIGTERM.
- **"rustc 1.85.0 is not supported" while building the image**: rclrs commits no lock file, so its
  dependencies drift. The Dockerfile's `CARGO_RESOLVER_INCOMPATIBLE_RUST_VERSIONS=fallback` handles
  it; do not bump the pin alone, `clippy.toml` and `rustfmt.toml` are written for 1.85.
- **`tf2_msgs` comes from the apt deb**, which ships its own Rust bindings; the underlay does not
  rebuild it.

## Conventions

- Everything is in English: comments, log messages, docs. Log messages carry a `[Module]` prefix
  (`[RobotStateNode]`, `[ModePoll]`, `[Parameters]`, `[Subscriptions]`).
- **Comments say what a later edit could break**, in two or three lines, where the constraint bites.
  History and dates go in the commit message; a fact that spans repos goes in the README, once.
- Formatting follows `rustfmt.toml` (100 columns); `Cargo.toml` forbids `unsafe` and warns on
  `clippy::all`.
- Conventional Commits, in English (`.github/prompt/copilot-commit-message-instructions.md`).
- Message definitions are changed in SyncAI-Robot-Interface, not in the imported `syncai_common`.
