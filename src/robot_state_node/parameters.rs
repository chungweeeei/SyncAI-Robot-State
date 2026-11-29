use rclrs::*;
use std::sync::Arc;
use std::time::Duration;

use super::health::{self, Thresholds};

/// The range a rate parameter may turn into.
///
/// Both ends are guards the C++ version does not need and does not have: `duration_cast` saturates
/// where `Duration::from_secs_f64` panics, and an rclcpp wall timer tolerates a zero period.
/// `1 / f64::MIN_POSITIVE` is ~4.5e307 seconds — finite, so it passes an `is_finite` check, and far
/// past what a `Duration` can hold; a subnormal rate divides all the way to infinity.
const MIN_PERIOD: Duration = Duration::from_millis(1);
const MAX_PERIOD: Duration = Duration::from_secs(3600);

/// Hz -> timer period, with the C++ version's clamp.
///
/// A non-positive rate would make the timer either fail or fire as fast as the executor allows, so
/// it is clamped to a slow but harmless 1 Hz rather than trusted. NaN and infinity take the same
/// path, and the resulting period is then held inside [`MIN_PERIOD`]..=[`MAX_PERIOD`].
#[must_use]
pub fn period_from_rate(rate_hz: f64) -> Duration {
    let safe_rate = if rate_hz > 0.0 && rate_hz.is_finite() {
        rate_hz
    } else {
        1.0
    };

    // A positive finite rate divides to a positive number or to +inf (for a subnormal), never to
    // NaN, and `clamp` maps +inf onto MAX_PERIOD. Clamped BEFORE the conversion: from_secs_f64
    // panics on a value that overflows a Duration, so clamping the Duration afterwards would be
    // too late.
    let seconds = 1.0 / safe_rate;
    Duration::from_secs_f64(seconds.clamp(MIN_PERIOD.as_secs_f64(), MAX_PERIOD.as_secs_f64()))
}

/// The effective values the node runs on, after clamping and validation.
///
/// Held as plain owned values rather than read through the parameter handles on every tick: they
/// cannot change (see [`Parameters`]), and the battery thresholds may differ from what was
/// declared when the supplied pair was rejected.
pub struct Config {
    pub robot_id: String,
    /// Stamped into `RobotState.map`: the loaded map's bare name, from the INI's `[map] name` by
    /// way of the launch file (empty when the robot has no map), verbatim into the REST payload.
    pub map: String,
    /// TF frame names are not namespaced by ROS; the launch file prefixes `base_frame`,
    /// `body_frame` and `lidar_frame` with `<robot_id>/` and leaves `global_frame` as plain `map`.
    pub global_frame: String,
    pub base_frame: String,
    /// Point-LIO's body frame, which is the lidar's built-in IMU: the one chain whose z still
    /// climbs (see `TfBuffer::height_through_lidar`).
    pub body_frame: String,
    /// The URDF's link for that IMU (`lidar_top_imu`), whose static `base_frame -> lidar_frame`
    /// closes the body chain back onto the base.
    pub lidar_frame: String,
    pub transform_tolerance: f64,
    pub publish_period: Duration,
    pub mode_poll_period: Duration,
    pub battery_thresholds: Thresholds,
    pub topics: Topics,
}

/// The input topics (2026-11-24), per robot model: params/models/<robot_model>.yaml sets them,
/// since a robot whose drivers are not the G23's publishes its state elsewhere. Relative names
/// resolve under the node's `<robot_id>` namespace, as the hard-coded ones did. An empty name
/// skips that subscription (the M20's `mode`: nothing publishes it in a form this node reads),
/// and the RobotState fields it feeds stay at their defaults, as they do while a publisher is
/// missing. `/tf` and `/tf_static` are not here: they are global by definition.
#[derive(Debug, Clone)]
pub struct Topics {
    pub odom: String,
    pub battery_state: String,
    pub wifi_status: String,
    pub motor_states: String,
    pub mode: String,
    pub safety_locked: String,
}

/// The node's parameters, all of them load-time only.
///
/// **Difference from the C++ version:** these are declared `read_only()`. The C++ node reads every
/// parameter once in `initParameters()` and has no `add_on_set_parameters_callback`, so
/// `ros2 param set` there appears to succeed and silently changes nothing. Declaring them
/// read-only makes that same fact visible: the set is rejected instead of ignored. Values still
/// come from the params file and the launch file's overrides, which are applied at declaration
/// time, before the parameter is locked.
///
/// The handles are kept for the node's lifetime because a parameter is undeclared when its handle
/// drops.
pub struct Parameters {
    _robot_id: ReadOnlyParameter<Arc<str>>,
    _map: ReadOnlyParameter<Arc<str>>,
    _global_frame: ReadOnlyParameter<Arc<str>>,
    _base_frame: ReadOnlyParameter<Arc<str>>,
    _body_frame: ReadOnlyParameter<Arc<str>>,
    _lidar_frame: ReadOnlyParameter<Arc<str>>,
    _transform_tolerance: ReadOnlyParameter<f64>,
    _publish_rate: ReadOnlyParameter<f64>,
    _mode_poll_rate: ReadOnlyParameter<f64>,
    _low_battery_warn_percentage: ReadOnlyParameter<f64>,
    _low_battery_clear_percentage: ReadOnlyParameter<f64>,
    _topics: [ReadOnlyParameter<Arc<str>>; 6],
}

impl Parameters {
    pub fn declare(node: &Node) -> Result<(Self, Config), DeclarationError> {
        let text = |name: &str, default: &str, description: &str| {
            node.declare_parameter(name)
                // Turbofished: nothing downstream pins the element type, so a bare
                // Arc::from leaves the parameter as ReadOnlyParameter<Arc<_>>
                .default(Arc::<str>::from(default))
                .description(description)
                .read_only()
        };
        let number = |name: &str, default: f64, description: &str| {
            node.declare_parameter(name)
                .default(default)
                .description(description)
                .read_only()
        };

        let robot_id = text("robot_id", "", "stamped into RobotState.robot_id")?;
        let map = text(
            "map",
            "",
            "stamped into RobotState.map; the loaded map's bare name",
        )?;
        let global_frame = text("global_frame", "map", "TF frame the pose is reported in")?;
        let base_frame = text(
            "base_frame",
            "base_link",
            "TF frame of the robot; the launch file prefixes it with <robot_id>/",
        )?;
        // Not in the C++ version: the height through the lidar is a widening (see the README).
        let body_frame = text(
            "body_frame",
            "pointlio_body",
            "Point-LIO body (= the lidar's IMU) TF frame the robot's height is read through; the \
             launch file prefixes it with <robot_id>/",
        )?;
        let lidar_frame = text(
            "lidar_frame",
            "lidar_top_imu",
            "URDF link of the lidar's IMU that ties body_frame back to base_frame; the launch file \
             prefixes it with <robot_id>/",
        )?;
        let transform_tolerance = number(
            "transform_tolerance",
            0.1,
            "TF lookup tolerance, in seconds",
        )?;
        // 10.0 is the C++ code default, and the shipped params file overrides it with 1.0 — so a
        // launched node runs at 1 Hz despite this number and despite every "10 Hz" in the docs.
        let publish_rate = number("publish_rate", 10.0, "robot_state publish rate, in Hz")?;
        // Deliberately decoupled from publish_rate rather than tied to it: every get_mode call
        // makes sys_manager spawn `byobu has-session` subprocesses, and the mode only changes over
        // a tens-of-seconds switch. Raising publish_rate must not drag this up with it.
        let mode_poll_rate = number("mode_poll_rate", 1.0, "get_mode poll rate, in Hz")?;
        let low_battery_warn_percentage = number(
            "low_battery_warn_percentage",
            health::DEFAULT_WARN_PERCENTAGE,
            "latch state=WARNING below this battery percentage (0-100)",
        )?;
        let low_battery_clear_percentage = number(
            "low_battery_clear_percentage",
            health::DEFAULT_CLEAR_PERCENTAGE,
            "release the WARNING latch above this battery percentage (0-100)",
        )?;
        // The input topics (see Topics). The defaults are the names hard-coded until 2026-11-24,
        // the G23's, so a node run without a model file subscribes as it always did.
        let topic = |name: &str, default: &str, from: &str| {
            text(
                name,
                default,
                &format!("{from} topic; relative = under <robot_id>, empty = not subscribed"),
            )
        };
        let odom_topic = topic("odom_topic", "odom", "nav_msgs/Odometry (forward speed)")?;
        let battery_state_topic = topic(
            "battery_state_topic",
            "battery_state",
            "sensor_msgs/BatteryState",
        )?;
        let wifi_status_topic = topic(
            "wifi_status_topic",
            "wifi_status",
            "syncai_common/WifiStatus",
        )?;
        let motor_states_topic = topic(
            "motor_states_topic",
            "motor_states_low_rate",
            "syncai_common/MotorStates",
        )?;
        let mode_topic = topic(
            "mode_topic",
            "mode",
            "std_msgs/Int32MultiArray (gait controller state)",
        )?;
        let safety_locked_topic = topic(
            "safety_locked_topic",
            "safety_locked",
            "std_msgs/Bool (safety lock, latched)",
        )?;

        let battery_thresholds = Thresholds::new(
            low_battery_warn_percentage.get(),
            low_battery_clear_percentage.get(),
        )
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
            robot_id: robot_id.get().to_string(),
            map: map.get().to_string(),
            global_frame: global_frame.get().to_string(),
            base_frame: base_frame.get().to_string(),
            body_frame: body_frame.get().to_string(),
            lidar_frame: lidar_frame.get().to_string(),
            transform_tolerance: transform_tolerance.get(),
            publish_period: period_from_rate(publish_rate.get()),
            mode_poll_period: period_from_rate(mode_poll_rate.get()),
            battery_thresholds,
            topics: Topics {
                odom: odom_topic.get().to_string(),
                battery_state: battery_state_topic.get().to_string(),
                wifi_status: wifi_status_topic.get().to_string(),
                motor_states: motor_states_topic.get().to_string(),
                mode: mode_topic.get().to_string(),
                safety_locked: safety_locked_topic.get().to_string(),
            },
        };

        log_info!(
            node.logger(),
            "[Parameters] robot_id: '{}', map: '{}', TF {} -> {} (tolerance {:.2} s), height \
             through {} / {}",
            config.robot_id,
            config.map,
            config.global_frame,
            config.base_frame,
            config.transform_tolerance,
            config.body_frame,
            config.lidar_frame,
        );
        log_info!(
            node.logger(),
            "[Parameters] publish every {:?}, get_mode poll every {:?}, \
             low battery: warn below {:.1}%, clear above {:.1}%",
            config.publish_period,
            config.mode_poll_period,
            config.battery_thresholds.warn(),
            config.battery_thresholds.clear(),
        );
        // A topic left empty is logged by Subscriptions::create as skipped
        log_info!(
            node.logger(),
            "[Parameters] topics: odom '{}', battery_state '{}', wifi_status '{}', \
             motor_states '{}', mode '{}', safety_locked '{}'",
            config.topics.odom,
            config.topics.battery_state,
            config.topics.wifi_status,
            config.topics.motor_states,
            config.topics.mode,
            config.topics.safety_locked,
        );

        Ok((
            Self {
                _robot_id: robot_id,
                _map: map,
                _global_frame: global_frame,
                _base_frame: base_frame,
                _body_frame: body_frame,
                _lidar_frame: lidar_frame,
                _transform_tolerance: transform_tolerance,
                _publish_rate: publish_rate,
                _mode_poll_rate: mode_poll_rate,
                _low_battery_warn_percentage: low_battery_warn_percentage,
                _low_battery_clear_percentage: low_battery_clear_percentage,
                _topics: [
                    odom_topic,
                    battery_state_topic,
                    wifi_status_topic,
                    motor_states_topic,
                    mode_topic,
                    safety_locked_topic,
                ],
            },
            config,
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
