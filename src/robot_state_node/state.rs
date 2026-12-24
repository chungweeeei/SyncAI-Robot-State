//! The worker payload, the sample intake and the build-and-publish tick. All of it runs on the
//! node's single [`Worker`] and takes no lock (`mod.rs`, "Threading").

use rclrs::*;
use ros_env::geometry_msgs::msg::Point32;
use ros_env::syncai_common::msg::{
    FleetRobotState, MotorStates, RobotLowLevelMode, RobotPose, RobotState, RobotStatus,
};
use std::time::Duration;

use super::fleet::MapFrame;
use super::health::{
    self, ChargeReading, ChargingLatch, LatchChange, LowBatteryLatch, Rollup, Status,
};
use super::lifecycle::{Driver, DriverChange, Lifecycle, Localization};
use super::mode_poll::ModePoll;
use super::parameters::Config;
use super::tf::{InvalidTransform, LookupError, ReportedPose, TfBuffer, Transform};
use super::wifi::{self, WifiInfo};

const TF_LOG_THROTTLE: Duration = Duration::from_secs(2);
const SAMPLE_LOG_THROTTLE: Duration = Duration::from_secs(5);

/// Everything the node holds: the latest sample of each input, the TF tree, the two battery
/// latches, the state machine, and the handles needed to publish.
pub struct RobotStateData {
    config: Config,
    publisher: Publisher<RobotState>,
    fleet_publisher: Publisher<FleetRobotState>,
    clock: Clock,
    pub(super) logger: Logger,
    mode_poll: ModePoll,
    /// The loaded map's frame, brought up to date by [`Self::publish`].
    map_frame: MapFrame,

    tf: TfBuffer,
    low_battery: LowBatteryLatch,
    /// The robot's state machine. Advanced by `localization_status` and by the three services;
    /// read by the rollup in [`Self::build_state`].
    pub(super) lifecycle: Lifecycle,

    /// Forward speed from `odom`: its `linear.x`, the only field read.
    odom_velocity: Option<f64>,
    /// Already scaled to the 0-100 this message reports; `sensor_msgs/BatteryState` is 0-1.
    battery_percentage: Option<f64>,
    /// Engaged by a CHARGING `battery_state`, released by a DISCHARGING one ([`ChargingLatch`]
    /// has why). Clear until a sample arrives.
    charging: ChargingLatch,
    wifi: Option<WifiInfo>,
    /// Kept whole: `motor_status` IS a MotorStates, so the array and its timestamp stay in step.
    motor_states: Option<MotorStates>,
    /// Fed by TWO topics: `policy_state` / `motion_state` from `mode`, `safety_state` from
    /// `safety_locked`. Each intake writes only its own fields, so neither topic can reset what the
    /// other reported.
    ///
    /// It carries NO freshness information: 0 / 0 / false is both the value before the first
    /// sample and a genuine "PPO / Stand, lock released", and nothing here judges which. If a
    /// receipt time is ever added, a REJECTED sample must not refresh it.
    low_level_mode: RobotLowLevelMode,
}

impl RobotStateData {
    pub fn new(
        config: Config,
        publisher: Publisher<RobotState>,
        fleet_publisher: Publisher<FleetRobotState>,
        clock: Clock,
        logger: Logger,
        mode_poll: ModePoll,
    ) -> Self {
        let lifecycle = Lifecycle::new(config.latch_on_task_failure);
        Self {
            config,
            publisher,
            fleet_publisher,
            clock,
            logger,
            mode_poll,
            map_frame: MapFrame::default(),
            tf: TfBuffer::default(),
            low_battery: LowBatteryLatch::default(),
            lifecycle,
            odom_velocity: None,
            battery_percentage: None,
            charging: ChargingLatch::default(),
            wifi: None,
            motor_states: None,
            low_level_mode: RobotLowLevelMode::default(),
        }
    }

    // --- sample intake, one per subscription -------------------------------------------------

    pub fn accept_odom(&mut self, forward_velocity: f64) {
        self.odom_velocity = Some(forward_velocity);
    }

    /// `percentage` is `sensor_msgs/BatteryState.percentage`, 0-1, scaled here once to the 0-100
    /// everything below uses. syncai_driver_manager divides the BMS's 0-100 by 100 to build the
    /// message: change one side without the other and the reading is off by 100x.
    ///
    /// `charge` is its `power_supply_status`, which advances the [`ChargingLatch`].
    pub fn accept_battery(&mut self, percentage: f32, charge: ChargeReading) {
        let percentage = f64::from(percentage) * 100.0;
        self.battery_percentage = Some(percentage);
        if let Some(charging) = self.charging.update(charge) {
            log_info!(
                &self.logger,
                "[RobotStateNode] battery {} at {percentage:.1}%",
                if charging {
                    "charging; state -> CHARGING"
                } else {
                    "discharging; no longer CHARGING"
                },
            );
        }
    }

    pub fn accept_wifi(&mut self, info: WifiInfo) {
        self.wifi = Some(info);
    }

    pub fn accept_motor_states(&mut self, states: MotorStates) {
        self.motor_states = Some(states);
    }

    /// `data[0]` = policy state, `data[1]` = motion state. Anything shorter is REJECTED, not
    /// padded: 0 is a legitimate value on both indices (PPO / Stand), so a padded element would
    /// let a malformed packet claim the robot is standing. The previous reading stays in place.
    ///
    /// More than two elements is NOT an error: a controller that starts reporting a third value
    /// widens the array additively.
    pub fn accept_low_level_mode(&mut self, data: &[i32]) {
        let [policy_state, motion_state, ..] = data else {
            log_warn!(
                self.logger.throttle(SAMPLE_LOG_THROTTLE),
                "[RobotStateNode] Ignoring `mode` sample with {} element(s); expected at least 2 \
                 (data[0] policy state, data[1] motion state). Holding the previous low_level_mode.",
                data.len(),
            );
            return;
        };

        // Field by field, not a fresh struct: `safety_state` comes from a different topic and a
        // `mode` sample must not reset it to false.
        self.low_level_mode.policy_state = *policy_state;
        self.low_level_mode.motion_state = *motion_state;
    }

    /// syncai_driver_manager's software safety lock, true = engaged. Logged on a change only: a
    /// late join or a driver restart re-delivers the current value.
    pub fn accept_safety_locked(&mut self, engaged: bool) {
        if engaged != self.low_level_mode.safety_state {
            log_info!(
                &self.logger,
                "[RobotStateNode] safety lock {}",
                if engaged { "ENGAGED" } else { "released" },
            );
        }
        self.low_level_mode.safety_state = engaged;
    }

    pub fn accept_transform(&mut self, parent: &str, child: &str, transform: Transform) {
        if let Err(e) = self.tf.insert(parent, child, transform) {
            self.warn_invalid_transform(parent, child, e);
        }
    }

    fn warn_invalid_transform(&self, parent: &str, child: &str, reason: InvalidTransform) {
        log_warn!(
            self.logger.throttle(SAMPLE_LOG_THROTTLE),
            "[RobotStateNode] Ignoring TF '{parent}' -> '{child}': {reason}"
        );
    }

    // --- the state machine -------------------------------------------------------------------

    /// The localizer's latched facts. [`Lifecycle`] decides what they withdraw; this adds the
    /// log line that says WHY a confirmed robot is UNINITIALIZED again. An identical sample is a
    /// replay of the latched topic and is not logged.
    pub fn accept_localization_status(&mut self, sample: Localization) {
        if self.lifecycle.localization() == Some(&sample) {
            return;
        }
        let previous_epoch = self.lifecycle.localization().map(|l| l.epoch);
        let withdrawn = self.lifecycle.accept_localization(sample.clone());
        if withdrawn {
            log_warn!(
                &self.logger,
                "[RobotStateNode] position confirmation withdrawn: the localizer's estimate is \
                 no longer the one that was confirmed (pose_epoch {} -> {}, map '{}', converged \
                 {}); state -> UNINITIALIZED until an operator confirms again",
                previous_epoch.map_or_else(|| "none".to_owned(), |e| e.to_string()),
                sample.epoch,
                sample.map,
                sample.converged,
            );
            // The console must not show a confirmed robot for the rest of the publish period.
            self.publish();
        } else {
            log_info!(
                &self.logger,
                "[RobotStateNode] localization: map '{}', converged {}, pose_epoch {} \
                 (position confirmed: {})",
                sample.map,
                sample.converged,
                sample.epoch,
                self.lifecycle.is_confirmed(),
            );
        }
    }

    /// syncai_driver_manager's latched facts about the robot's own controller. [`Lifecycle`]
    /// decides what latches ERROR; this logs it and publishes at once. An identical sample is a
    /// replay of the latched topic. `motion_state` is the controller's name for its state, for
    /// the log only.
    pub fn accept_driver_status(&mut self, sample: Driver, motion_state: &str) {
        if self.lifecycle.driver() == Some(&sample) {
            return;
        }
        let link_alive = sample.link_alive;
        match self.lifecycle.accept_driver(sample) {
            DriverChange::Latched => {
                log_error!(
                    &self.logger,
                    "[RobotStateNode] the robot's controller reports a fault: {} (motion state \
                     '{motion_state}', link alive: {link_alive}); state -> ERROR, latched: \
                     every task is refused until an operator releases it with set_robot_state",
                    self.lifecycle
                        .fault()
                        .map_or("", |fault| fault.reason.as_str()),
                );
                // The console must not show a healthy robot for the rest of the publish period.
                self.publish();
            }
            DriverChange::Cleared => {
                log_info!(
                    &self.logger,
                    "[RobotStateNode] the robot's controller no longer reports a fault (motion \
                     state '{motion_state}'); ERROR stays latched until an operator releases it",
                );
                self.publish();
            }
            DriverChange::Nothing => {}
        }
    }

    /// There is a `map -> base_link` to report: the second condition for "initialized"
    /// ([`Lifecycle::is_initialized`]), asked here for the services, which run between ticks.
    pub(super) fn pose_available(&self) -> bool {
        self.robot_pose().is_ok()
    }

    /// The pose to report, off the TF tree as it is now.
    fn robot_pose(&self) -> Result<ReportedPose, LookupError> {
        self.tf.robot_pose(&self.config.frames)
    }

    pub(super) fn rollup(&self, pose_available: bool) -> Status {
        health::derive_status(Rollup {
            error: self.lifecycle.fault().is_some(),
            initialized: self.lifecycle.is_initialized(pose_available),
            running: self.lifecycle.task().is_some(),
            charging: self.charging.is_engaged(),
            low_battery: self.low_battery.is_engaged(),
        })
    }

    pub(super) fn status(&self) -> Status {
        self.rollup(self.pose_available())
    }

    // --- the tick ------------------------------------------------------------------------------

    /// The low-battery latch first, then the build that reads it. This is the only place that
    /// latch advances, once per publish period: the state machine's own transitions call
    /// [`Self::publish`], not this.
    pub fn on_timer(&mut self) {
        self.update_low_battery();
        self.publish();
    }

    /// The localizer's loaded map once it has said, which a map switch changes without a
    /// restart of this node; the launch's `[map] name` until then.
    fn loaded_map(&self) -> &str {
        self.lifecycle
            .localization()
            .map_or(self.config.map.as_str(), |l| l.map.as_str())
    }

    /// Build and send one `robot_state`. Called by the tick, and at once after every transition
    /// of the state machine, so a caller's next read shows what it just did.
    pub(super) fn publish(&mut self) {
        // Here, not in the tick: a map switch publishes at once, and `map` must not go out with
        // the previous map's `map_frame`.
        let map = self.loaded_map().to_owned();
        self.map_frame.refresh(&map);
        let msg = self.build_state();
        let fleet = self.build_fleet_state(&msg);
        if let Err(e) = self.publisher.publish(msg) {
            log_error!(
                self.logger.throttle(SAMPLE_LOG_THROTTLE),
                "[RobotStateNode] publish robot_state failed: {e}"
            );
        }
        if let Err(e) = self.fleet_publisher.publish(fleet) {
            log_error!(
                self.logger.throttle(SAMPLE_LOG_THROTTLE),
                "[RobotStateNode] publish fleet/robot_state failed: {e}"
            );
        }
    }

    /// What the other robots get of `state`: no motors, wifi or gait controller.
    fn build_fleet_state(&self, state: &RobotState) -> FleetRobotState {
        #[allow(clippy::cast_possible_truncation)] // a body's corners, within 2 m
        let footprint = self
            .config
            .footprint
            .iter()
            .map(|&[x, y]| Point32 {
                x: x as f32,
                y: y as f32,
                z: 0.0,
            })
            .collect();
        FleetRobotState {
            version: FleetRobotState::VERSION,
            robot_id: state.robot_id.clone(),
            map: state.map.clone(),
            map_frame: self.map_frame.id().to_owned(),
            mode: state.mode,
            state: state.state,
            state_message: state.state_message.clone(),
            localization_valid: state.localization_valid,
            pose: state.localization_status.position.clone(),
            speed: state.localization_status.velocity,
            battery_percentage: state.battery_status.battery_percentage,
            footprint,
        }
    }

    pub fn poll_mode(&mut self) {
        self.mode_poll.tick();
    }

    fn update_low_battery(&mut self) {
        let change = self
            .low_battery
            .update(self.battery_percentage, self.config.battery_thresholds);

        match change {
            LatchChange::Held => {}
            LatchChange::NoUsableSample { sample: None } => log_warn!(
                self.logger.throttle(SAMPLE_LOG_THROTTLE),
                "[RobotStateNode] No battery_state received yet; holding low_battery latch at {}",
                self.low_battery.is_engaged(),
            ),
            LatchChange::NoUsableSample {
                sample: Some(percentage),
            } => log_warn!(
                self.logger.throttle(SAMPLE_LOG_THROTTLE),
                "[RobotStateNode] Unusable battery sample ({percentage}%); holding low_battery \
                 latch at {}",
                self.low_battery.is_engaged(),
            ),
            LatchChange::Engaged(percentage) => log_warn!(
                &self.logger,
                "[RobotStateNode] battery {percentage:.1}% below {:.1}%; state -> WARNING",
                self.config.battery_thresholds.warn(),
            ),
            LatchChange::Cleared(percentage) => log_info!(
                &self.logger,
                "[RobotStateNode] battery recovered to {percentage:.1}% (above {:.1}%)",
                self.config.battery_thresholds.clear(),
            ),
        }
    }

    /// Build the message from the current TF and cached samples. A pure read of the latch —
    /// advancing it is [`Self::update_low_battery`]'s job.
    fn build_state(&self) -> RobotState {
        let mut msg = RobotState {
            // Whole SECONDS, because this field is passed verbatim to GET /api/v1/robot/state. It
            // is a wall clock for the UI, not a sequence number: two messages inside one second
            // carry the same value, so it cannot order samples or measure the rate. Subscribe
            // motor_states directly for sub-second resolution.
            timestamp: self.timestamp_seconds(),
            robot_id: self.config.robot_id.clone(),
            map: self.loaded_map().to_owned(),
            mode: self.mode_poll.reported_mode(),
            ..Default::default()
        };

        // A failed lookup must not skip the message: battery, wifi and joint temperatures are
        // what an operator reads while working out why the robot will not localize.
        match self.robot_pose() {
            Ok(ReportedPose {
                pose,
                planar_z_reason,
            }) => {
                msg.localization_valid = true;
                msg.localization_status.position = RobotPose {
                    x: pose.x,
                    y: pose.y,
                    z: pose.z,
                    yaw: pose.yaw,
                };
                // The planar z is 0 on every storey, which puts an upstairs robot on the ground
                // floor for every consumer. Worth a line, not a dropped pose.
                if let Some(e) = planar_z_reason {
                    log_warn!(
                        self.logger.throttle(TF_LOG_THROTTLE),
                        "[RobotStateNode] Height through the lidar unavailable ({e}); reporting \
                         the z of TF {} -> {}, which is planar",
                        self.config.frames.global,
                        self.config.frames.base,
                    );
                }
            }
            Err(e) => {
                // localization_status stays zero-initialised. Deliberately NOT the last known
                // pose: a stale pose with no age attached reads as a live one, whereas the map
                // origin is an obviously suspicious value.
                msg.localization_valid = false;
                log_warn!(
                    self.logger.throttle(TF_LOG_THROTTLE),
                    "[RobotStateNode] TF {} -> {} unavailable ({e}); publishing robot_state with \
                     localization_valid=false",
                    self.config.frames.global,
                    self.config.frames.base,
                );
            }
        }

        // The rollup (health::derive_status has the precedence). `localization_valid` is one of
        // its inputs, not its meaning: UNINITIALIZED is "no operator has confirmed the position".
        msg.state = status_code(self.rollup(msg.localization_valid));
        msg.localization_converged = self.lifecycle.is_converged();
        msg.state_message = self.lifecycle.message(msg.localization_valid);

        // Forward speed only (linear.x), not the speed magnitude: negative when reversing, and
        // lateral motion is ignored.
        msg.localization_status.velocity = self.odom_velocity.unwrap_or(0.0);
        msg.battery_status.battery_percentage = self.battery_percentage.unwrap_or(0.0);
        msg.network_status.wifi_info = wifi::wifi_info_json(self.wifi.as_ref());

        // Verbatim but for the unit: MotorStates.timestamp is nanoseconds on the topic and whole
        // seconds here, like this message's own timestamp. Empty while nothing publishes it.
        if let Some(motor_states) = &self.motor_states {
            msg.motor_status = motor_states.clone();
            msg.motor_status.timestamp = motor_states.timestamp / 1_000_000_000;
        }

        // Straight through: it is not judged, and it does not touch msg.state.
        msg.low_level_mode = self.low_level_mode.clone();

        msg
    }

    fn timestamp_seconds(&self) -> u64 {
        u64::try_from(self.clock.now().nsec.div_euclid(1_000_000_000)).unwrap_or(0)
    }
}

pub(super) fn status_code(status: Status) -> u8 {
    match status {
        Status::Error => RobotStatus::ERROR,
        Status::Uninitialized => RobotStatus::UNINITIALIZED,
        Status::Running => RobotStatus::RUNNING,
        Status::Charging => RobotStatus::CHARGING,
        Status::Warning => RobotStatus::WARNING,
        Status::Idle => RobotStatus::IDLE,
    }
}
