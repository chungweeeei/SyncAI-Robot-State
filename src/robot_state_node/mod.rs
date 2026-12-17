mod fleet;
mod health;
mod lifecycle;
mod mode_poll;
mod parameters;
mod services;
mod state;
mod subscribers;
mod tf;
mod wifi;

use std::error::Error;

use rclrs::*;
use ros_env::syncai_common::msg::{FleetRobotState, RobotState};

use mode_poll::ModePoll;
use parameters::Parameters;
use services::Services;
use state::RobotStateData;
use subscribers::Subscriptions;

/// Aggregates the robot's status sources into one `syncai_common/RobotState` on the relative
/// topic `robot_state`, and owns the robot's state machine ([`lifecycle::Lifecycle`]): through
/// `begin_task` it answers whether a task may start. Refusing a task is the one thing it decides;
/// nothing here commands the robot.
///
/// syncai_backend is the only consumer and caller, and is out of tree: the topic and the three
/// services are a cross-repository contract. Widening a field is free, changing or removing one
/// is not.
///
/// # Threading
///
/// Everything runs on ONE rclrs [`Worker`]: the nine subscriptions, the three services, the
/// publish timer and the get_mode poll timer. Callbacks on a worker never overlap, so the sample
/// caches, the TF buffer, the health latches, the state machine and the mode poll need no lock,
/// and the node has none.
///
/// Nothing on the worker blocks: the pose is looked up in the in-memory [`tf::TfBuffer`], and the
/// mode poll is a readiness check, an async send, and a reply collected on a later tick
/// ([`ModePoll`]). Do not add a second worker without a blocking callback to justify it — it
/// would buy a lock and nothing else.
pub struct RobotStateNode {
    // Fields drop in declaration order: the timers stop firing before the subscriptions and the
    // worker that their callbacks run on go away.
    _timers: Timers,
    _services: Services,
    _subscriptions: Subscriptions,
    _worker: Worker<RobotStateData>,
    // Parameters are undeclared when their handles drop, so they are kept for the node's life
    _parameters: Parameters,
    _node: Node,
}

impl RobotStateNode {
    pub fn new(node: Node) -> Result<Self, Box<dyn Error>> {
        let (parameters, config, wiring) = Parameters::declare(&node)?;

        // BEST_EFFORT, depth 1: a periodic snapshot. A best-effort publisher cannot satisfy a
        // RELIABLE subscriber, so one made with the rclcpp / rclpy default QoS receives NOTHING.
        let publisher: Publisher<RobotState> =
            node.create_publisher("robot_state".keep_last(1).best_effort().volatile())?;
        // The other robots' view (fleet.rs), with the same QoS: syncai_dds_bridge reads it best
        // effort and sends it to the fleet's /robot_state.
        let fleet_publisher: Publisher<FleetRobotState> =
            node.create_publisher("fleet/robot_state".keep_last(1).best_effort().volatile())?;

        let worker = node.create_worker(RobotStateData::new(
            config,
            publisher,
            fleet_publisher,
            node.get_clock(),
            node.logger().clone(),
            ModePoll::create(&node)?,
        ));

        let subscriptions = Subscriptions::create(&worker, &wiring.topics, node.logger())?;
        let services = Services::create(&worker)?;
        let timers = Timers::create(&worker, wiring.publish_period, wiring.mode_poll_period)?;

        log_info!(
            node.logger(),
            "[RobotStateNode] Robot State initialized successfully"
        );

        Ok(Self {
            _timers: timers,
            _services: services,
            _subscriptions: subscriptions,
            _worker: worker,
            _parameters: parameters,
            _node: node,
        })
    }
}

struct Timers {
    _publish: WorkerTimer<RobotStateData>,
    _mode_poll: WorkerTimer<RobotStateData>,
}

impl Timers {
    fn create(
        worker: &Worker<RobotStateData>,
        publish_period: std::time::Duration,
        mode_poll_period: std::time::Duration,
    ) -> Result<Self, RclrsError> {
        Ok(Self {
            _publish: worker.create_timer_repeating(
                publish_period,
                |data: &mut RobotStateData| {
                    data.on_timer();
                },
            )?,
            // Shares the worker with the publish tick: the poll cannot be slow — it checks
            // readiness, sends asynchronously and collects the reply on a later tick.
            _mode_poll: worker.create_timer_repeating(
                mode_poll_period,
                |data: &mut RobotStateData| {
                    data.poll_mode();
                },
            )?,
        })
    }
}
