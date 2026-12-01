//! The ten subscriptions, all on the node's single worker.
//!
//! Seven topic names are parameters (`Topics`, per robot model); an empty one is not subscribed.
//! `/tf` and `/tf_static` are absolute because TF is global in ROS 2, which is why the launch
//! file prefixes the FRAME names with `<robot_id>/` instead.
//!
//! Each QoS mirrors its publisher. A mismatch is silent — the subscription never matches and
//! receives nothing — so check with `ros2 topic info /<robot_id>/<topic> --verbose`.

use rclrs::*;
use ros_env::nav_msgs::msg::Odometry;
use ros_env::sensor_msgs::msg::BatteryState;
use ros_env::std_msgs::msg::{Bool, Int32MultiArray};
use ros_env::syncai_common::msg::{
    DriverFault as DriverFaultMsg, DriverStatus, LocalizationStatus, MotorStates, WifiStatus,
};
use ros_env::tf2_msgs::msg::TFMessage;

use super::health::ChargeReading;
use super::lifecycle::{Driver, DriverFault, Localization};
use super::parameters::Topics;
use super::state::RobotStateData;
use super::tf::{Quaternion, Transform};
use super::wifi::WifiInfo;

/// tf2's own listener QoS: depth 100 and reliable, with `/tf_static` also transient-local so the
/// static transforms published before this node started are still delivered.
const TF_DEPTH: u32 = 100;

/// `None` where the model's file left the topic empty.
type Optional<T> = Option<WorkerSubscription<T, RobotStateData>>;

pub struct Subscriptions {
    _odom: Optional<Odometry>,
    _battery_state: Optional<BatteryState>,
    _wifi_status: Optional<WifiStatus>,
    _motor_states: Optional<MotorStates>,
    _mode: Optional<Int32MultiArray>,
    _safety_locked: Optional<Bool>,
    _driver_status: Optional<DriverStatus>,
    _localization_status: WorkerSubscription<LocalizationStatus, RobotStateData>,
    _tf: WorkerSubscription<TFMessage, RobotStateData>,
    _tf_static: WorkerSubscription<TFMessage, RobotStateData>,
}

/// Runs `subscribe` on `topic`, or logs that `what` is skipped and returns `None` when the
/// topic is empty. The skip is said once at startup, because a RobotState field that never
/// fills looks the same as a publisher that never came up.
fn optional<T>(
    topic: &str,
    what: &str,
    logger: &Logger,
    subscribe: impl FnOnce(&str) -> Result<T, RclrsError>,
) -> Result<Option<T>, RclrsError> {
    if topic.is_empty() {
        log_info!(
            logger,
            "[Subscriptions] {what}: no topic set for this robot model, not subscribed"
        );
        return Ok(None);
    }
    subscribe(topic).map(Some)
}

impl Subscriptions {
    pub fn create(
        worker: &Worker<RobotStateData>,
        topics: &Topics,
        logger: &Logger,
    ) -> Result<Self, RclrsError> {
        Ok(Self {
            // From syncai_lio_bridge
            _odom: optional(&topics.odom, "odom", logger, |topic| {
                worker.create_subscription(
                    topic.sensor_data_qos(),
                    |data: &mut RobotStateData, msg: Odometry| {
                        data.accept_odom(msg.twist.twist.linear.x);
                    },
                )
            })?,

            // From syncai_driver_manager
            _battery_state: optional(&topics.battery_state, "battery_state", logger, |topic| {
                worker.create_subscription(
                    topic.sensor_data_qos(),
                    |data: &mut RobotStateData, msg: BatteryState| {
                        let charge = match msg.power_supply_status {
                            BatteryState::POWER_SUPPLY_STATUS_CHARGING => ChargeReading::Charging,
                            BatteryState::POWER_SUPPLY_STATUS_DISCHARGING => {
                                ChargeReading::Discharging
                            }
                            _ => ChargeReading::Neither,
                        };
                        data.accept_battery(msg.percentage, charge);
                    },
                )
            })?,

            // From syncai_sys_manager
            _wifi_status: optional(&topics.wifi_status, "wifi_status", logger, |topic| {
                worker.create_subscription(
                    topic.keep_last(1).best_effort().volatile(),
                    |data: &mut RobotStateData, msg: WifiStatus| {
                        data.accept_wifi(WifiInfo {
                            ssid: msg.ssid,
                            bssid: msg.bssid,
                            rssi: msg.rssi,
                            ip_address: msg.ip_address,
                            mac_address: msg.mac_address,
                        });
                    },
                )
            })?,

            // From syncai_driver_manager: its 20 Hz motor_states_low_rate, not the ~200 Hz
            // motor_states, since only the latest sample is used. Against a driver_manager that
            // does not publish it, motor_status stays empty with no error.
            _motor_states: optional(&topics.motor_states, "motor_states", logger, |topic| {
                worker.create_subscription(
                    topic.sensor_data_qos(),
                    |data: &mut RobotStateData, msg: MotorStates| {
                        data.accept_motor_states(msg);
                    },
                )
            })?,

            // The gait controller's state, as syncai_driver_manager reports it. RELIABLE depth
            // 10, mirroring that publisher: the topic is edge-triggered, so a dropped sample can
            // be the only announcement of a state change. If the publisher is relaxed to
            // best-effort, this subscription stops matching, silently.
            _mode: optional(&topics.mode, "mode", logger, |topic| {
                worker.create_subscription(
                    topic.keep_last(10),
                    |data: &mut RobotStateData, msg: Int32MultiArray| {
                        // `layout` is never populated by the driver: the positional meaning
                        // of data[] is convention.
                        data.accept_low_level_mode(&msg.data);
                    },
                )
            })?,

            // syncai_driver_manager's software safety lock. RELIABLE + TRANSIENT_LOCAL depth 1,
            // mirroring its latched publisher: it publishes once at startup and then on a change
            // only, and this node starts after it, so a VOLATILE reader would never hear the
            // startup sample.
            //
            // The price: a transient-local reader matches only a transient-local writer. Relax
            // that publisher to VOLATILE and this stops matching SILENTLY, leaving safety_state
            // `false` for good. Change the two together.
            _safety_locked: optional(&topics.safety_locked, "safety_locked", logger, |topic| {
                worker.create_subscription(
                    topic.keep_last(1).reliable().transient_local(),
                    |data: &mut RobotStateData, msg: Bool| {
                        data.accept_safety_locked(msg.data);
                    },
                )
            })?,

            // What the robot's own controller reports of itself, from syncai_driver_manager:
            // the second cause of ERROR. Latched, at safety_locked's price: against a VOLATILE
            // publisher a fault standing when this node starts is never heard.
            _driver_status: optional(&topics.driver_status, "driver_status", logger, |topic| {
                worker.create_subscription(
                    topic.keep_last(1).reliable().transient_local(),
                    |data: &mut RobotStateData, msg: DriverStatus| {
                        data.accept_driver_status(
                            Driver {
                                link_alive: msg.link_alive,
                                soft_estop: msg.soft_estop,
                                hard_estop: msg.hard_estop,
                                faults: msg
                                    .faults
                                    .into_iter()
                                    .map(|fault| DriverFault {
                                        code: fault.code,
                                        component: fault.component,
                                        // Anything but a declared warning: an unknown severity
                                        // must not pass as harmless
                                        protection: fault.severity != DriverFaultMsg::WARNING,
                                        name: fault.name,
                                    })
                                    .collect(),
                            },
                            &msg.motion_state_name,
                        );
                    },
                )
            })?,

            // From syncai_localizer: which map, has the last guess converged, and the epoch
            // naming the estimate a confirmation was given for. Latched, for the reason and at
            // the price safety_locked is: against a VOLATILE publisher the position could never
            // be confirmed.
            //
            // The mapping session runs no localizer, so the robot stays UNINITIALIZED there.
            _localization_status: worker.create_subscription(
                "localization_status"
                    .keep_last(1)
                    .reliable()
                    .transient_local(),
                |data: &mut RobotStateData, msg: LocalizationStatus| {
                    data.accept_localization_status(Localization {
                        map: msg.map,
                        converged: msg.converged,
                        epoch: msg.pose_epoch,
                    });
                },
            )?,

            _tf: worker.create_subscription(
                "/tf".keep_last(TF_DEPTH),
                |data: &mut RobotStateData, msg: TFMessage| {
                    accept_tf_message(data, msg);
                },
            )?,
            _tf_static: worker.create_subscription(
                "/tf_static".keep_last(TF_DEPTH).transient_local(),
                |data: &mut RobotStateData, msg: TFMessage| {
                    accept_tf_message(data, msg);
                },
            )?,
        })
    }
}

/// Both TF topics land here: the buffer expires nothing, so it has no reason to tell static
/// transforms from dynamic ones (see `tf.rs`).
fn accept_tf_message(data: &mut RobotStateData, msg: TFMessage) {
    for stamped in &msg.transforms {
        let translation = &stamped.transform.translation;
        let rotation = &stamped.transform.rotation;
        data.accept_transform(
            strip_leading_slash(&stamped.header.frame_id),
            strip_leading_slash(&stamped.child_frame_id),
            Transform {
                translation: [translation.x, translation.y, translation.z],
                rotation: Quaternion {
                    x: rotation.x,
                    y: rotation.y,
                    z: rotation.z,
                    w: rotation.w,
                },
            },
        );
    }
}

/// A bridged or hand-written ROS 1 publisher still emits a leading slash. tf2 strips it too:
/// otherwise `/map` and `map` are two frames and the lookup fails with nothing in the log.
fn strip_leading_slash(frame_id: &str) -> &str {
    frame_id.strip_prefix('/').unwrap_or(frame_id)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_ros1_style_frame_id_loses_its_slash() {
        assert_eq!(strip_leading_slash("/map"), "map");
        assert_eq!(strip_leading_slash("map"), "map");
        assert_eq!(
            strip_leading_slash("/robot01/base_link"),
            "robot01/base_link"
        );
        assert_eq!(strip_leading_slash(""), "");
    }
}
