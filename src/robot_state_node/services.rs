//! The three services of the robot's state machine and their handlers, on the node's single
//! worker — so a `begin_task` cannot interleave with a `localization_status` sample or with
//! another `begin_task`, and "confirmed, and nothing else running" is judged and applied in one
//! step.
//!
//! syncai_backend calls all three and is out of tree: each name and each .srv is a
//! cross-repository contract (README, "The state machine").

use rclrs::*;
use ros_env::syncai_common::msg::RobotStatus;
use ros_env::syncai_common::srv::{
    BeginTask, BeginTask_Request, BeginTask_Response, EndTask, EndTask_Request, EndTask_Response,
    SetRobotState, SetRobotState_Request, SetRobotState_Response,
};

use super::health::Status;
use super::lifecycle::{
    BeginRefusal, Begun, Ended, FaultSource, Outcome, Released, SwitchRefusal, Target,
};
use super::state::{RobotStateData, status_code};

pub struct Services {
    _set_robot_state: WorkerService<SetRobotState, RobotStateData>,
    _begin_task: WorkerService<BeginTask, RobotStateData>,
    _end_task: WorkerService<EndTask, RobotStateData>,
}

impl Services {
    pub fn create(worker: &Worker<RobotStateData>) -> Result<Self, RclrsError> {
        Ok(Self {
            _set_robot_state: worker.create_service::<SetRobotState, _>(
                "set_robot_state",
                |data: &mut RobotStateData, request: SetRobotState_Request| {
                    data.set_robot_state(request)
                },
            )?,
            _begin_task: worker.create_service::<BeginTask, _>(
                "begin_task",
                |data: &mut RobotStateData, request: BeginTask_Request| data.begin_task(request),
            )?,
            _end_task: worker.create_service::<EndTask, _>(
                "end_task",
                |data: &mut RobotStateData, request: EndTask_Request| data.end_task(request),
            )?,
        })
    }
}

/// The handlers: each maps the request, asks [`super::lifecycle::Lifecycle`], logs what came back
/// with the values that decided it, and publishes at once on a transition.
impl RobotStateData {
    /// `set_robot_state`: the operator's switch. See [`Lifecycle::set_state`] for the rules.
    fn set_robot_state(&mut self, request: SetRobotState_Request) -> SetRobotState_Response {
        let target = match request.state {
            RobotStatus::IDLE => Target::Idle,
            RobotStatus::UNINITIALIZED => Target::Uninitialized,
            other => {
                log_warn!(
                    &self.logger,
                    "[RobotStateNode] set_robot_state refused: state {other} cannot be asked \
                     for (only IDLE = {} and UNINITIALIZED = {}; the rest are derived)",
                    RobotStatus::IDLE,
                    RobotStatus::UNINITIALIZED,
                );
                return SetRobotState_Response {
                    success: false,
                    code: SetRobotState_Response::INVALID_TARGET,
                    message: "Only a confirmed or an unconfirmed position can be asked for."
                        .to_owned(),
                    state: status_code(self.status()),
                };
            }
        };

        match self.lifecycle.set_state(target) {
            Ok(released) => {
                let status = self.status();
                self.log_switch(target, &released, status);
                // Now, not on the next tick: the caller's very next read of robot_state should
                // show what it just did.
                self.publish();
                SetRobotState_Response {
                    success: true,
                    code: SetRobotState_Response::NONE,
                    message: switch_sentence(target, &released),
                    state: status_code(status),
                }
            }
            Err(why) => {
                let status = self.status();
                log_warn!(
                    &self.logger,
                    "[RobotStateNode] set_robot_state({target:?}) refused: {why:?} \
                     (localization: {:?}); the state stays {}",
                    self.lifecycle.localization(),
                    status.name(),
                );
                SetRobotState_Response {
                    success: false,
                    code: match &why {
                        SwitchRefusal::NotConverged(_) => SetRobotState_Response::NOT_CONVERGED,
                        SwitchRefusal::FaultActive(_) => SetRobotState_Response::FAULT_ACTIVE,
                    },
                    message: why.sentence(),
                    state: status_code(status),
                }
            }
        }
    }

    fn log_switch(&self, target: Target, released: &Released, status: Status) {
        let epoch = self.lifecycle.localization().map(|l| l.epoch);
        match target {
            Target::Idle => log_info!(
                &self.logger,
                "[RobotStateNode] position confirmed by the operator at pose_epoch {:?}; state \
                 -> {}",
                epoch,
                status.name(),
            ),
            Target::Uninitialized => log_info!(
                &self.logger,
                "[RobotStateNode] position confirmation withdrawn by the operator; state -> {}",
                status.name(),
            ),
        }
        match released
            .fault
            .as_ref()
            .map(|fault| (&fault.source, &fault.reason))
        {
            Some((FaultSource::Task { task_id }, reason)) => log_info!(
                &self.logger,
                "[RobotStateNode] error released by the operator (task '{task_id}' had failed: \
                 {})",
                if reason.is_empty() {
                    "no reason given"
                } else {
                    reason.as_str()
                },
            ),
            Some((FaultSource::Driver, reason)) => log_info!(
                &self.logger,
                "[RobotStateNode] error released by the operator (the robot's controller had \
                 reported: {reason})",
            ),
            None => {}
        }
        if let Some(task) = &released.task {
            // A run whose end_task never came, or a switch under a live task that the backend
            // should have refused: from here the two look the same.
            log_warn!(
                &self.logger,
                "[RobotStateNode] task '{task}' was still counted as running and has been \
                 dropped by the operator's switch; a later end_task for it will be ignored",
            );
        }
    }

    /// `begin_task`: may this task start? See [`Lifecycle::begin_task`].
    fn begin_task(&mut self, request: BeginTask_Request) -> BeginTask_Response {
        let pose_available = self.pose_available();
        match self.lifecycle.begin_task(
            &request.task_id,
            request.needs_localization,
            pose_available,
        ) {
            Ok(Begun::Started) => {
                log_info!(
                    &self.logger,
                    "[RobotStateNode] task '{}' accepted (needs localization: {}); state -> {}",
                    request.task_id,
                    request.needs_localization,
                    self.rollup(pose_available).name(),
                );
                self.publish();
                BeginTask_Response {
                    accepted: true,
                    code: BeginTask_Response::NONE,
                    message: "The task was accepted.".to_owned(),
                }
            }
            Ok(Begun::AlreadyRunning) => {
                log_info!(
                    &self.logger,
                    "[RobotStateNode] task '{}' asked to begin again and is already running; \
                     accepted again (a retried call)",
                    request.task_id,
                );
                BeginTask_Response {
                    accepted: true,
                    code: BeginTask_Response::NONE,
                    message: "The task is already running.".to_owned(),
                }
            }
            Err(refusal) => {
                let (code, message) = match &refusal {
                    BeginRefusal::ErrorLatched(fault) if fault.source == FaultSource::Driver => (
                        BeginTask_Response::ERROR_LATCHED,
                        "The robot refused the task: it reported a fault and the error has not \
                         been released.",
                    ),
                    BeginRefusal::ErrorLatched(_) => (
                        BeginTask_Response::ERROR_LATCHED,
                        "The robot refused the task: an earlier task failed and the error has \
                         not been released.",
                    ),
                    BeginRefusal::NotInitialized => (
                        BeginTask_Response::NOT_INITIALIZED,
                        "The robot refused the task: its position on the map has not been \
                         confirmed by an operator.",
                    ),
                    BeginRefusal::Busy { .. } => (
                        BeginTask_Response::BUSY,
                        "The robot refused the task: another task is running.",
                    ),
                };
                log_warn!(
                    &self.logger,
                    "[RobotStateNode] task '{}' refused: {refusal:?} (needs localization: {}, \
                     position confirmed: {}, pose available: {pose_available}, localization: \
                     {:?}); the state stays {}",
                    request.task_id,
                    request.needs_localization,
                    self.lifecycle.is_confirmed(),
                    self.lifecycle.localization(),
                    self.rollup(pose_available).name(),
                );
                BeginTask_Response {
                    accepted: false,
                    code,
                    message: message.to_owned(),
                }
            }
        }
    }

    /// `end_task`: how an accepted task ended. See [`Lifecycle::end_task`].
    fn end_task(&mut self, request: EndTask_Request) -> EndTask_Response {
        let outcome = match request.outcome {
            EndTask_Request::COMPLETED => Outcome::Completed,
            EndTask_Request::FAILED => Outcome::Failed,
            EndTask_Request::CANCELED => Outcome::Canceled,
            other => {
                // 0 is deliberately no outcome (EndTask.srv): a request nobody filled in must
                // not close a task as completed.
                log_warn!(
                    &self.logger,
                    "[RobotStateNode] end_task for '{}' refused: outcome {other} is not one of \
                     COMPLETED / FAILED / CANCELED; nothing changed",
                    request.task_id,
                );
                return EndTask_Response {
                    success: false,
                    message: "The report names no outcome.".to_owned(),
                };
            }
        };

        match self
            .lifecycle
            .end_task(&request.task_id, outcome, &request.reason)
        {
            Ended::Closed => {
                log_info!(
                    &self.logger,
                    "[RobotStateNode] task '{}' ended {outcome:?}; state -> {}",
                    request.task_id,
                    self.status().name(),
                );
                self.publish();
                EndTask_Response {
                    success: true,
                    message: "The task was closed.".to_owned(),
                }
            }
            Ended::Latched => {
                log_error!(
                    &self.logger,
                    "[RobotStateNode] task '{}' FAILED ({}); state -> ERROR, latched: every \
                     task is refused until an operator releases it with set_robot_state",
                    request.task_id,
                    if request.reason.trim().is_empty() {
                        "no reason given"
                    } else {
                        request.reason.trim()
                    },
                );
                self.publish();
                EndTask_Response {
                    success: true,
                    message: "The task was closed and the error is held.".to_owned(),
                }
            }
            Ended::FailedNotLatched => {
                log_warn!(
                    &self.logger,
                    "[RobotStateNode] task '{}' FAILED ({}); not latched \
                     (latch_on_task_failure: false); state -> {}",
                    request.task_id,
                    if request.reason.trim().is_empty() {
                        "no reason given"
                    } else {
                        request.reason.trim()
                    },
                    self.status().name(),
                );
                self.publish();
                EndTask_Response {
                    success: true,
                    message: "The task was closed; a failed task does not hold an error on \
                              this robot."
                        .to_owned(),
                }
            }
            Ended::NotRunning => {
                log_warn!(
                    &self.logger,
                    "[RobotStateNode] end_task({outcome:?}) for '{}' ignored: the robot is \
                     running {}. Nothing changed, and no error is latched from it",
                    request.task_id,
                    self.lifecycle
                        .task()
                        .map_or_else(|| "no task".to_owned(), |t| format!("task '{t}'")),
                );
                EndTask_Response {
                    success: false,
                    message: "The robot is not running that task.".to_owned(),
                }
            }
        }
    }
}

/// What the operator is told their switch did. Shown verbatim by the console.
fn switch_sentence(target: Target, released: &Released) -> String {
    let mut sentence = match target {
        Target::Idle => "The robot's position is confirmed.",
        Target::Uninitialized => "The robot's position is no longer confirmed.",
    }
    .to_owned();
    if released.fault.is_some() {
        sentence.push_str(" The error was released.");
    }
    sentence
}
