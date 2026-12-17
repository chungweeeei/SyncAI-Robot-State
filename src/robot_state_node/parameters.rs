use rclrs::*;
use std::sync::Arc;
use std::time::Duration;

use super::fleet;
use super::health::{self, Thresholds};
use super::tf::Frames;

/// The range a rate parameter may turn into. Both ends are guards: `Duration::from_secs_f64`
/// panics on a period it cannot hold, and a zero period is a timer that never stops firing.
const MIN_PERIOD: Duration = Duration::from_millis(1);
const MAX_PERIOD: Duration = Duration::from_secs(3600);

/// Hz -> timer period. A non-positive, NaN or infinite rate is read as 1 Hz rather than trusted,
/// and the period is held inside [`MIN_PERIOD`]..=[`MAX_PERIOD`].
#[must_use]
pub fn period_from_rate(rate_hz: f64) -> Duration {
    let safe_rate = if rate_hz > 0.0 && rate_hz.is_finite() {
        rate_hz
    } else {
        1.0
    };

    // Clamped BEFORE the conversion: a subnormal rate divides to +inf, and from_secs_f64 panics
    // on a value that overflows a Duration.
    let seconds = 1.0 / safe_rate;
    Duration::from_secs_f64(seconds.clamp(MIN_PERIOD.as_secs_f64(), MAX_PERIOD.as_secs_f64()))
}

/// The effective values the worker's payload reads on every tick. Not read through the parameter
/// handles: the battery thresholds may differ from what was declared, when the supplied pair was
/// rejected.
pub struct Config {
    pub robot_id: String,
    /// The loaded map's bare name, from the INI's `[map] name` by way of the launch file; empty
    /// when the robot has no map.
    pub map: String,
    pub frames: Frames,
    pub battery_thresholds: Thresholds,
    /// Whether a task ending FAILED latches ERROR ([`super::lifecycle::Lifecycle::new`]).
    pub latch_on_task_failure: bool,
    /// The robot's corners in base_frame, sent on `fleet/robot_state`; empty = none.
    pub footprint: Vec<[f64; 2]>,
}

/// What is read once, to wire the node up: where to subscribe and how often the timers fire.
pub struct Wiring {
    pub topics: Topics,
    pub publish_period: Duration,
    pub mode_poll_period: Duration,
}

/// The input topics, set per robot model in params/models/<robot_model>.yaml. A relative name
/// resolves under the node's `<robot_id>` namespace. An empty name is not subscribed, and the
/// RobotState fields it feeds stay at their defaults.
pub struct Topics {
    pub odom: String,
    pub battery_state: String,
    pub wifi_status: String,
    pub motor_states: String,
    pub mode: String,
    pub safety_locked: String,
    pub driver_status: String,
}

/// The node's parameters, all load-time only and declared `read_only()`: each is read once, in
/// [`Parameters::declare`], so a `ros2 param set` is rejected rather than silently ignored.
///
/// Only the handles are held: a parameter is undeclared when its handle drops.
pub struct Parameters {
    _text: Vec<ReadOnlyParameter<Arc<str>>>,
    _number: Vec<ReadOnlyParameter<f64>>,
    _flag: Vec<ReadOnlyParameter<bool>>,
}

/// Declares one read-only parameter at a time: keeps its handle, hands back its value.
struct Declarer<'a> {
    node: &'a Node,
    text: Vec<ReadOnlyParameter<Arc<str>>>,
    number: Vec<ReadOnlyParameter<f64>>,
    flag: Vec<ReadOnlyParameter<bool>>,
}

impl Declarer<'_> {
    fn text(
        &mut self,
        name: &str,
        default: &str,
        description: &str,
    ) -> Result<String, DeclarationError> {
        let parameter = self
            .node
            .declare_parameter(name)
            // Turbofished: nothing downstream pins the element type, so a bare
            // Arc::from leaves the parameter as ReadOnlyParameter<Arc<_>>
            .default(Arc::<str>::from(default))
            .description(description)
            .read_only()?;
        let value = parameter.get().to_string();
        self.text.push(parameter);
        Ok(value)
    }

    fn number(
        &mut self,
        name: &str,
        default: f64,
        description: &str,
    ) -> Result<f64, DeclarationError> {
        let parameter = self
            .node
            .declare_parameter(name)
            .default(default)
            .description(description)
            .read_only()?;
        let value = parameter.get();
        self.number.push(parameter);
        Ok(value)
    }

    fn flag(
        &mut self,
        name: &str,
        default: bool,
        description: &str,
    ) -> Result<bool, DeclarationError> {
        let parameter = self
            .node
            .declare_parameter(name)
            .default(default)
            .description(description)
            .read_only()?;
        let value = parameter.get();
        self.flag.push(parameter);
        Ok(value)
    }

    /// An input topic (see [`Topics`]). The defaults are the G23's names.
    fn topic(&mut self, name: &str, default: &str, from: &str) -> Result<String, DeclarationError> {
        self.text(
            name,
            default,
            &format!("{from} topic; relative = under <robot_id>, empty = not subscribed"),
        )
    }
}

impl Parameters {
    pub fn declare(node: &Node) -> Result<(Self, Config, Wiring), DeclarationError> {
        let mut declare = Declarer {
            node,
            text: Vec::new(),
            number: Vec::new(),
            flag: Vec::new(),
        };

        let robot_id = declare.text("robot_id", "", "stamped into RobotState.robot_id")?;
        let map = declare.text(
            "map",
            "",
            "stamped into RobotState.map; the loaded map's bare name",
        )?;
        let global_frame =
            declare.text("global_frame", "map", "TF frame the pose is reported in")?;
        let base_frame = declare.text(
            "base_frame",
            "base_link",
            "TF frame of the robot; the launch file prefixes it with <robot_id>/",
        )?;
        let body_frame = declare.text(
            "body_frame",
            "pointlio_body",
            "Point-LIO body (= the lidar's IMU) TF frame the robot's height is read through; the \
             launch file prefixes it with <robot_id>/",
        )?;
        let lidar_frame = declare.text(
            "lidar_frame",
            "lidar_top_imu",
            "URDF link of the lidar's IMU that ties body_frame back to base_frame; the launch file \
             prefixes it with <robot_id>/",
        )?;
        let publish_rate =
            declare.number("publish_rate", 1.0, "robot_state publish rate, in Hz")?;
        // Not tied to publish_rate: each poll costs sys_manager subprocesses (mode_poll.rs).
        let mode_poll_rate = declare.number("mode_poll_rate", 1.0, "get_mode poll rate, in Hz")?;
        let low_battery_warn_percentage = declare.number(
            "low_battery_warn_percentage",
            health::DEFAULT_WARN_PERCENTAGE,
            "latch state=WARNING below this battery percentage (0-100)",
        )?;
        let low_battery_clear_percentage = declare.number(
            "low_battery_clear_percentage",
            health::DEFAULT_CLEAR_PERCENTAGE,
            "release the WARNING latch above this battery percentage (0-100)",
        )?;
        let latch_on_task_failure = declare.flag(
            "latch_on_task_failure",
            true,
            "a task ending FAILED latches ERROR until an operator releases it; false = it does \
             not (a driver fault still does)",
        )?;
        let footprint_text = declare.text(
            "footprint",
            "",
            "the robot's corners in base_frame, \"[[x, y], ...]\" as the costmaps take it; sent \
             on fleet/robot_state so that the other robots keep off it; empty = none",
        )?;
        let footprint = fleet::parse_footprint(&footprint_text).unwrap_or_else(|e| {
            log_error!(
                node.logger(),
                "[Parameters] footprint '{footprint_text}' not used ({e}): the other robots see \
                 this one as a disc"
            );
            Vec::new()
        });
        let topics = Topics {
            odom: declare.topic("odom_topic", "odom", "nav_msgs/Odometry (forward speed)")?,
            battery_state: declare.topic(
                "battery_state_topic",
                "battery_state",
                "sensor_msgs/BatteryState",
            )?,
            wifi_status: declare.topic(
                "wifi_status_topic",
                "wifi_status",
                "syncai_common/WifiStatus",
            )?,
            motor_states: declare.topic(
                "motor_states_topic",
                "motor_states_low_rate",
                "syncai_common/MotorStates",
            )?,
            mode: declare.topic(
                "mode_topic",
                "mode",
                "std_msgs/Int32MultiArray (gait controller state)",
            )?,
            safety_locked: declare.topic(
                "safety_locked_topic",
                "safety_locked",
                "std_msgs/Bool (safety lock, latched)",
            )?,
            // Empty by default: a G23's driver_manager does not publish it
            driver_status: declare.topic(
                "driver_status_topic",
                "",
                "syncai_common/DriverStatus (the controller's own faults, latched)",
            )?,
        };

        let battery_thresholds =
            Thresholds::new(low_battery_warn_percentage, low_battery_clear_percentage)
                .unwrap_or_else(|invalid| {
                    let fallback = Thresholds::default();
                    log_error!(
                        node.logger(),
                        "[Parameters] {invalid}; falling back to {:.1}/{:.1}",
                        fallback.warn(),
                        fallback.clear(),
                    );
                    fallback
                });

        let config = Config {
            robot_id,
            map,
            frames: Frames {
                global: global_frame,
                base: base_frame,
                body: body_frame,
                lidar: lidar_frame,
            },
            battery_thresholds,
            latch_on_task_failure,
            footprint,
        };
        let wiring = Wiring {
            topics,
            publish_period: period_from_rate(publish_rate),
            mode_poll_period: period_from_rate(mode_poll_rate),
        };

        log_info!(
            node.logger(),
            "[Parameters] robot_id: '{}', map: '{}', TF {} -> {}, height through {} / {}",
            config.robot_id,
            config.map,
            config.frames.global,
            config.frames.base,
            config.frames.body,
            config.frames.lidar,
        );
        log_info!(
            node.logger(),
            "[Parameters] publish every {:?}, get_mode poll every {:?}, \
             low battery: warn below {:.1}%, clear above {:.1}%, latch_on_task_failure: {}",
            wiring.publish_period,
            wiring.mode_poll_period,
            config.battery_thresholds.warn(),
            config.battery_thresholds.clear(),
            config.latch_on_task_failure,
        );
        // A topic left empty is logged by Subscriptions::create as skipped
        log_info!(
            node.logger(),
            "[Parameters] topics: odom '{}', battery_state '{}', wifi_status '{}', \
             motor_states '{}', mode '{}', safety_locked '{}'",
            wiring.topics.odom,
            wiring.topics.battery_state,
            wiring.topics.wifi_status,
            wiring.topics.motor_states,
            wiring.topics.mode,
            wiring.topics.safety_locked,
        );

        Ok((
            Self {
                _text: declare.text,
                _number: declare.number,
                _flag: declare.flag,
            },
            config,
            wiring,
        ))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_rate_becomes_its_period() {
        assert_eq!(period_from_rate(1.0), Duration::from_secs(1));
        assert_eq!(period_from_rate(10.0), Duration::from_millis(100));
        assert_eq!(period_from_rate(2.0), Duration::from_millis(500));
    }

    #[test]
    fn a_non_positive_rate_is_clamped_to_one_hz_rather_than_trusted() {
        assert_eq!(period_from_rate(0.0), Duration::from_secs(1));
        assert_eq!(period_from_rate(-5.0), Duration::from_secs(1));
    }

    /// `Duration::from_secs_f64` panics on NaN and on the infinity a denormal rate divides to, so
    /// a hostile params file must not reach it.
    #[test]
    fn unusable_rates_do_not_panic() {
        assert_eq!(period_from_rate(f64::NAN), Duration::from_secs(1));
        assert_eq!(period_from_rate(f64::INFINITY), Duration::from_secs(1));
        assert_eq!(period_from_rate(f64::NEG_INFINITY), Duration::from_secs(1));
        assert_eq!(period_from_rate(f64::MIN_POSITIVE), MAX_PERIOD);
        // The smallest subnormal divides to +inf, which must clamp like any other huge period
        assert_eq!(period_from_rate(5e-324), MAX_PERIOD);
        // A rate so high the period rounds to zero would give a timer that never stops firing
        assert_eq!(period_from_rate(1e9), MIN_PERIOD);
    }
}
