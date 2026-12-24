//! The robot's state machine: whether an operator has confirmed the position, whether a task is
//! running, whether a failure is latched — and so whether a task may start.
//!
//! Pure: no ROS types, no clock, no logging. The handlers in `services.rs` call in, log what came
//! back and publish; [`super::health::derive_status`] rolls the facts held here up with the
//! battery into the one `state` the message carries.
//!
//! The localizer reports facts (`localization_status`: which map, has the last guess converged,
//! an epoch naming the estimate) and this node decides; the README's "The state machine" has why
//! it lives here and what each rule is for.
//!
//! ```text
//!   start ──► UNINITIALIZED ──set_state(Idle), needs converged──► IDLE
//!   IDLE ──begin_task accepted──► RUNNING ──end_task(Completed / Canceled)──► IDLE
//!   RUNNING ──end_task(Failed)──► ERROR ──set_state──► IDLE or UNINITIALIZED
//!   RUNNING ──end_task(Failed), latch_on_task_failure off──► IDLE (nothing latched)
//!   IDLE ──another pose_epoch / set_state(Uninitialized)──► UNINITIALIZED
//!   any ──driver_status: emergency stop / protection fault──► ERROR ──set_state, once the
//!                                                     robot no longer reports it──► as above
//! ```
//!
//! In memory only: a restart of this node is UNINITIALIZED with no error and no task. It can
//! forget a confirmation, never invent one.

/// The localizer's latest `localization_status`, as much of it as the machine reads.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Localization {
    /// The loaded map's name; empty when the localizer runs with no map.
    pub map: String,
    /// The guess queued last has converged (`relocalize_check`'s answer). What a confirmation is
    /// allowed on — NOT a running quality signal: it stays true through a lost stretch.
    pub converged: bool,
    /// Names the estimate. Any other value than the one a confirmation was given at means the
    /// estimate is not the one that was confirmed.
    pub epoch: u64,
}

/// Who latched ERROR. [`Lifecycle::message`] words the two differently: a fault of the robot's
/// own controller must not reach the operator as a failed task.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum FaultSource {
    /// A task ended FAILED. The id is for the log, not shown to the operator.
    Task { task_id: String },
    /// The robot's own controller reported it (`driver_status`).
    Driver,
}

/// What latched ERROR.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct Fault {
    pub source: FaultSource,
    /// A task's: the reporter's own sentence (the failed step's error), may be empty. A
    /// driver's: everything it reported while latched ([`Driver::fault_parts`]), `; ` between.
    pub reason: String,
}

/// One fault code off `driver_status`.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct DriverFault {
    pub code: u32,
    pub component: u32,
    /// The controller protects itself on it; false for a warning.
    pub protection: bool,
    pub name: String,
}

impl DriverFault {
    /// "0x8211 CPU Usage Overload Protection", with the component when the robot names one.
    fn label(&self) -> String {
        if self.component == 0 {
            format!("{:#06x} {}", self.code, self.name)
        } else {
            format!(
                "{:#06x} {} (component {:#x})",
                self.code, self.name, self.component
            )
        }
    }
}

/// syncai_driver_manager's latest `driver_status`, as much of it as the machine reads. Facts:
/// what latches ERROR is decided here ([`Self::fault_parts`]), not by the driver.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct Driver {
    /// False: the fields below are the last word heard. Still judged — a robot that went quiet
    /// in an emergency stop is not known to have left it.
    pub link_alive: bool,
    pub soft_estop: bool,
    pub hard_estop: bool,
    pub faults: Vec<DriverFault>,
}

impl Driver {
    /// What in this sample latches ERROR, each as the operator reads it: an emergency stop and
    /// every protection fault. Empty when the robot reports nothing of the kind.
    pub fn fault_parts(&self) -> Vec<String> {
        let mut parts = Vec::new();
        if self.hard_estop {
            parts.push("hard emergency stop".to_owned());
        }
        if self.soft_estop {
            parts.push("soft emergency stop".to_owned());
        }
        parts.extend(
            self.faults
                .iter()
                .filter(|fault| fault.protection)
                .map(DriverFault::label),
        );
        parts
    }

    fn warnings(&self) -> Vec<String> {
        self.faults
            .iter()
            .filter(|fault| !fault.protection)
            .map(DriverFault::label)
            .collect()
    }
}

/// What a `driver_status` sample did, for the caller to log.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum DriverChange {
    Nothing,
    /// ERROR is latched on it, or a latched driver fault has more to say.
    Latched,
    /// The robot no longer reports what latched ERROR. Still latched: the operator releases it.
    Cleared,
}

/// Why the operator's switch was refused.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum SwitchRefusal {
    NotConverged(NotConverged),
    /// The robot's controller still reports this: there is nothing to release yet.
    FaultActive(String),
}

/// The two states an operator can ask for. Everything else is derived.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Target {
    /// "The robot is where the map shows it."
    Idle,
    /// Withdraw the confirmation.
    Uninitialized,
}

/// Why a confirmation was refused. Each is a different thing for the operator to do.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum NotConverged {
    /// No `localization_status` has ever arrived: the localizer is not up — which is every
    /// moment of the mapping session, where none runs.
    NoLocalizer,
    /// The localizer runs with no map.
    NoMap,
    /// A guess is pending, or the last one was withdrawn without converging.
    GuessPending,
}

/// What an operator's switch let go of, for the log line.
#[derive(Clone, Debug, PartialEq, Eq, Default)]
pub struct Released {
    pub fault: Option<Fault>,
    /// A task still counted as running: its `end_task` never came, or the operator switched
    /// under a live one.
    pub task: Option<String>,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Begun {
    /// The task is running from now on.
    Started,
    /// This task id was already running: the caller is retrying a call whose answer it lost.
    AlreadyRunning,
}

#[derive(Clone, Debug, PartialEq, Eq)]
pub enum BeginRefusal {
    /// A failure is latched. Every task, whatever it needs.
    ErrorLatched(Fault),
    /// The task drives on the map and the position is not confirmed.
    NotInitialized,
    /// Another task is running.
    Busy { running: String },
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Outcome {
    Completed,
    Failed,
    Canceled,
}

#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ended {
    /// The task is no longer counted as running; nothing else changed.
    Closed,
    /// The same, and ERROR is latched.
    Latched,
    /// A FAILED task closed like a completed one: `latch_on_task_failure` is off.
    FailedNotLatched,
    /// The robot is not running that task. Nothing changed.
    NotRunning,
}

#[derive(Debug)]
pub struct Lifecycle {
    /// Whether a FAILED task latches ERROR. Off for a loop test that must run on past a failed
    /// round; a driver fault latches either way.
    latch_on_task_failure: bool,
    /// The `pose_epoch` an operator confirmed the position at, NOT a flag: the confirmation is
    /// withdrawn by comparison, not by an event. A flag cleared by a callback would be one missed
    /// or reordered sample away from surviving a map switch.
    confirmed_epoch: Option<u64>,
    fault: Option<Fault>,
    task: Option<String>,
    localization: Option<Localization>,
    driver: Option<Driver>,
}

impl Default for Lifecycle {
    fn default() -> Self {
        Self::new(true)
    }
}

impl Lifecycle {
    pub fn new(latch_on_task_failure: bool) -> Self {
        Self {
            latch_on_task_failure,
            confirmed_epoch: None,
            fault: None,
            task: None,
            localization: None,
            driver: None,
        }
    }

    /// Take a `localization_status` sample. Returns true when it withdrew a confirmation, for
    /// the caller to log.
    pub fn accept_localization(&mut self, sample: Localization) -> bool {
        let was_confirmed = self.is_confirmed();
        self.localization = Some(sample);
        was_confirmed && !self.is_confirmed()
    }

    pub fn localization(&self) -> Option<&Localization> {
        self.localization.as_ref()
    }

    /// An operator has confirmed the estimate the localizer holds NOW.
    pub fn is_confirmed(&self) -> bool {
        match (self.confirmed_epoch, &self.localization) {
            (Some(confirmed), Some(localization)) => confirmed == localization.epoch,
            _ => false,
        }
    }

    /// The one definition of "initialized", shared by the rollup, by [`Self::begin_task`]'s gate
    /// and by [`Self::message`], so that the three cannot disagree.
    ///
    /// `pose_available` is the TF lookup's answer: with no `map -> base_link` the pose in the
    /// message is a zero placeholder, and the state must not claim otherwise.
    pub fn is_initialized(&self, pose_available: bool) -> bool {
        self.is_confirmed() && pose_available
    }

    /// There is an estimate an operator could confirm.
    pub fn is_converged(&self) -> bool {
        self.converged().is_ok()
    }

    fn converged(&self) -> Result<u64, NotConverged> {
        match &self.localization {
            None => Err(NotConverged::NoLocalizer),
            Some(localization) if localization.map.is_empty() => Err(NotConverged::NoMap),
            Some(localization) if !localization.converged => Err(NotConverged::GuessPending),
            Some(localization) => Ok(localization.epoch),
        }
    }

    pub fn fault(&self) -> Option<&Fault> {
        self.fault.as_ref()
    }

    pub fn driver(&self) -> Option<&Driver> {
        self.driver.as_ref()
    }

    /// Take a `driver_status` sample. An emergency stop or a protection fault latches ERROR —
    /// over a failed task's too, since it is the more urgent thing to read — and the latch
    /// outlives the report: an M20's soft emergency stop is over in 3 s by itself.
    ///
    /// While latched, anything further the robot reports is added to the reason: the stop and
    /// the code that explains it come in separate reports, in either order.
    pub fn accept_driver(&mut self, sample: Driver) -> DriverChange {
        let was_active = self.driver_fault_active().is_some();
        let parts = sample.fault_parts();
        self.driver = Some(sample);

        if parts.is_empty() {
            return if was_active {
                DriverChange::Cleared
            } else {
                DriverChange::Nothing
            };
        }
        match &mut self.fault {
            Some(Fault {
                source: FaultSource::Driver,
                reason,
            }) => {
                let mut grew = false;
                for part in parts {
                    if !reason.split("; ").any(|known| known == part) {
                        reason.push_str("; ");
                        reason.push_str(&part);
                        grew = true;
                    }
                }
                if grew {
                    DriverChange::Latched
                } else {
                    DriverChange::Nothing
                }
            }
            _ => {
                self.fault = Some(Fault {
                    source: FaultSource::Driver,
                    reason: parts.join("; "),
                });
                DriverChange::Latched
            }
        }
    }

    /// What the robot's controller reports NOW that latches ERROR, if anything.
    fn driver_fault_active(&self) -> Option<String> {
        let parts = self.driver.as_ref()?.fault_parts();
        (!parts.is_empty()).then(|| parts.join("; "))
    }

    pub fn task(&self) -> Option<&str> {
        self.task.as_deref()
    }

    /// The operator's switch. The only way into "confirmed" and the only way out of ERROR.
    ///
    /// Either target releases a latched fault and drops a task still counted as running — on
    /// purpose: a workflow terminated from outside never sends its `end_task`, and the robot
    /// would answer BUSY for good. Refusing the switch under a live task is the backend's job.
    ///
    /// Refused, for either target, while the robot's controller still reports what latched
    /// ERROR: released under it, the next task would start on a robot in an emergency stop.
    ///
    /// A refusal changes nothing, a latched error included.
    pub fn set_state(&mut self, target: Target) -> Result<Released, SwitchRefusal> {
        if let Some(active) = self.driver_fault_active() {
            return Err(SwitchRefusal::FaultActive(active));
        }
        match target {
            Target::Idle => {
                self.confirmed_epoch = Some(self.converged().map_err(SwitchRefusal::NotConverged)?);
            }
            Target::Uninitialized => self.confirmed_epoch = None,
        }
        Ok(Released {
            fault: self.fault.take(),
            task: self.task.take(),
        })
    }

    /// May this task start? An acceptance is also the transition: the task is running on return.
    ///
    /// The retry is recognised before anything else is judged: a caller whose first answer was
    /// lost must get the same one, or it reads BUSY against itself and never sends the `end_task`
    /// that would let the robot go.
    ///
    /// The refusals are judged in the order the operator needs them: the latched error (it holds
    /// for every task), the unconfirmed position (it stays until someone acts), then BUSY.
    pub fn begin_task(
        &mut self,
        task_id: &str,
        needs_localization: bool,
        pose_available: bool,
    ) -> Result<Begun, BeginRefusal> {
        if self.task.as_deref() == Some(task_id) {
            return Ok(Begun::AlreadyRunning);
        }
        if let Some(fault) = &self.fault {
            return Err(BeginRefusal::ErrorLatched(fault.clone()));
        }
        if needs_localization && !self.is_initialized(pose_available) {
            return Err(BeginRefusal::NotInitialized);
        }
        if let Some(running) = &self.task {
            return Err(BeginRefusal::Busy {
                running: running.clone(),
            });
        }
        self.task = Some(task_id.to_owned());
        Ok(Begun::Started)
    }

    /// Close a task `begin_task` accepted. Matched by id, a no-op otherwise: a repeated report
    /// is harmless, and a FAILED report for a task this node forgot (it restarted mid-task)
    /// latches nothing.
    ///
    /// Completed and Canceled change nothing but the task: "back to IDLE" is the rollup's doing.
    pub fn end_task(&mut self, task_id: &str, outcome: Outcome, reason: &str) -> Ended {
        if self.task.as_deref() != Some(task_id) {
            return Ended::NotRunning;
        }
        self.task = None;
        match outcome {
            Outcome::Completed | Outcome::Canceled => Ended::Closed,
            Outcome::Failed if !self.latch_on_task_failure => Ended::FailedNotLatched,
            Outcome::Failed => {
                // A driver fault already latched is why the task failed: it keeps the message
                if self.fault.is_none() {
                    self.fault = Some(Fault {
                        source: FaultSource::Task {
                            task_id: task_id.to_owned(),
                        },
                        reason: reason.trim().to_owned(),
                    });
                }
                Ended::Latched
            }
        }
    }

    /// One sentence for the operator saying why the robot is ERROR or UNINITIALIZED, or that a
    /// task runs; empty when the state's own name says it all.
    ///
    /// Shown verbatim by the console, so it names no node, topic, service or id.
    pub fn message(&self, pose_available: bool) -> String {
        if let Some(fault) = &self.fault {
            return match &fault.source {
                FaultSource::Driver if self.driver_fault_active().is_some() => format!(
                    "The robot reports a fault: {}. The error can be released once the robot \
                     no longer reports it.",
                    fault.reason
                ),
                FaultSource::Driver => format!(
                    "The robot reported a fault: {}. Release the error before the robot takes \
                     another task.",
                    fault.reason
                ),
                FaultSource::Task { .. } if fault.reason.is_empty() => {
                    "A task failed. Release the error before the robot takes another task."
                        .to_owned()
                }
                FaultSource::Task { .. } => format!(
                    "A task failed: {} Release the error before the robot takes another task.",
                    with_full_stop(&fault.reason)
                ),
            };
        }
        if !self.is_initialized(pose_available) {
            return match self.converged() {
                Err(NotConverged::NoLocalizer) => {
                    "The robot has no position estimate yet.".to_owned()
                }
                Err(NotConverged::NoMap) => "No map is loaded.".to_owned(),
                Err(NotConverged::GuessPending) => {
                    "The robot has not found its position on the map. Set an initial pose."
                        .to_owned()
                }
                Ok(_) if !pose_available => "The robot has no position estimate yet.".to_owned(),
                Ok(_) => "Waiting for an operator to confirm the robot's position.".to_owned(),
            };
        }
        if self.task.is_some() {
            return "A task is running.".to_owned();
        }
        // Advisory, like the WARNING state: shown, and nothing acts on it
        let warnings = self
            .driver
            .as_ref()
            .map(Driver::warnings)
            .unwrap_or_default();
        if !warnings.is_empty() {
            return format!("The robot reports a warning: {}.", warnings.join("; "));
        }
        String::new()
    }
}

impl SwitchRefusal {
    /// The refusal an operator reads.
    pub fn sentence(&self) -> String {
        match self {
            SwitchRefusal::NotConverged(why) => why.sentence().to_owned(),
            SwitchRefusal::FaultActive(active) => {
                format!("The error cannot be released: the robot still reports a fault ({active}).")
            }
        }
    }
}

impl BeginRefusal {
    /// The refusal an operator reads.
    pub fn sentence(&self) -> &'static str {
        match self {
            BeginRefusal::ErrorLatched(fault) if fault.source == FaultSource::Driver => {
                "The robot refused the task: it reported a fault and the error has not been \
                 released."
            }
            BeginRefusal::ErrorLatched(_) => {
                "The robot refused the task: an earlier task failed and the error has not been \
                 released."
            }
            BeginRefusal::NotInitialized => {
                "The robot refused the task: its position on the map has not been confirmed by an \
                 operator."
            }
            BeginRefusal::Busy { .. } => "The robot refused the task: another task is running.",
        }
    }
}

impl NotConverged {
    /// The refusal an operator reads when Confirm is turned down.
    pub fn sentence(self) -> &'static str {
        match self {
            NotConverged::NoLocalizer => {
                "The position cannot be confirmed: the robot has no position estimate yet."
            }
            NotConverged::NoMap => "The position cannot be confirmed: no map is loaded.",
            NotConverged::GuessPending => {
                "The position cannot be confirmed: the robot has not found its position on the \
                 map. Set an initial pose first."
            }
        }
    }
}

/// A reason is somebody else's text and may or may not end its sentence; the message goes on
/// after it.
fn with_full_stop(reason: &str) -> String {
    if reason.ends_with(['.', '!', '?']) {
        reason.to_owned()
    } else {
        format!("{reason}.")
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn located(epoch: u64, converged: bool) -> Localization {
        Localization {
            map: "office".to_owned(),
            converged,
            epoch,
        }
    }

    /// A machine whose position an operator confirmed at epoch 7.
    fn confirmed() -> Lifecycle {
        let mut lifecycle = Lifecycle::default();
        lifecycle.accept_localization(located(7, true));
        lifecycle.set_state(Target::Idle).unwrap();
        lifecycle
    }

    #[test]
    fn it_starts_unconfirmed_with_nothing_latched() {
        let lifecycle = Lifecycle::default();
        assert!(!lifecycle.is_confirmed());
        assert!(!lifecycle.is_converged());
        assert_eq!(lifecycle.fault(), None);
        assert_eq!(lifecycle.task(), None);
    }

    #[test]
    fn a_converged_guess_confirms_nothing_by_itself() {
        let mut lifecycle = Lifecycle::default();
        assert!(!lifecycle.accept_localization(located(7, true)));
        assert!(lifecycle.is_converged());
        assert!(!lifecycle.is_confirmed());
    }

    #[test]
    fn confirming_needs_a_converged_estimate() {
        let mut lifecycle = Lifecycle::default();
        assert_eq!(
            lifecycle.set_state(Target::Idle),
            Err(SwitchRefusal::NotConverged(NotConverged::NoLocalizer))
        );

        lifecycle.accept_localization(Localization {
            map: String::new(),
            converged: false,
            epoch: 1,
        });
        assert_eq!(
            lifecycle.set_state(Target::Idle),
            Err(SwitchRefusal::NotConverged(NotConverged::NoMap))
        );

        lifecycle.accept_localization(located(2, false));
        assert_eq!(
            lifecycle.set_state(Target::Idle),
            Err(SwitchRefusal::NotConverged(NotConverged::GuessPending))
        );
        assert!(!lifecycle.is_confirmed());

        lifecycle.accept_localization(located(2, true));
        assert_eq!(lifecycle.set_state(Target::Idle), Ok(Released::default()));
        assert!(lifecycle.is_confirmed());
    }

    #[test]
    fn another_epoch_withdraws_the_confirmation() {
        let mut lifecycle = confirmed();
        // The same estimate reported again (a late joiner's replay) withdraws nothing.
        assert!(!lifecycle.accept_localization(located(7, true)));
        assert!(lifecycle.is_confirmed());

        // A new guess: the epoch moves before the guess has converged...
        assert!(lifecycle.accept_localization(located(8, false)));
        assert!(!lifecycle.is_confirmed());
        // ...and its converging does not give the confirmation back.
        assert!(!lifecycle.accept_localization(located(8, true)));
        assert!(!lifecycle.is_confirmed());
    }

    #[test]
    fn a_guess_that_converged_between_two_samples_still_withdraws() {
        // Queued and converged before anything was published in between: `converged` never
        // read false, and only the epoch says the estimate is another one.
        let mut lifecycle = confirmed();
        assert!(lifecycle.accept_localization(located(8, true)));
        assert!(!lifecycle.is_confirmed());
    }

    #[test]
    fn the_operator_can_withdraw_a_confirmation() {
        let mut lifecycle = confirmed();
        assert_eq!(
            lifecycle.set_state(Target::Uninitialized),
            Ok(Released::default())
        );
        assert!(!lifecycle.is_confirmed());
    }

    #[test]
    fn a_task_that_drives_needs_a_confirmed_position() {
        let mut lifecycle = Lifecycle::default();
        lifecycle.accept_localization(located(7, true));
        // A pose is there to report, and still nobody has confirmed it.
        assert_eq!(
            lifecycle.begin_task("move", true, true),
            Err(BeginRefusal::NotInitialized)
        );
        // Refused, so nothing is running and nothing is latched.
        assert_eq!(lifecycle.task(), None);
        assert_eq!(lifecycle.fault(), None);
        // Standing up needs no position.
        assert_eq!(
            lifecycle.begin_task("stand", false, false),
            Ok(Begun::Started)
        );
        assert_eq!(lifecycle.task(), Some("stand"));
    }

    #[test]
    fn one_task_at_a_time_and_a_retry_is_not_a_second_task() {
        let mut lifecycle = confirmed();
        assert_eq!(lifecycle.begin_task("a", true, true), Ok(Begun::Started));
        assert_eq!(
            lifecycle.begin_task("a", true, true),
            Ok(Begun::AlreadyRunning)
        );
        assert_eq!(
            lifecycle.begin_task("b", true, true),
            Err(BeginRefusal::Busy {
                running: "a".to_owned()
            })
        );
        assert_eq!(lifecycle.task(), Some("a"));
    }

    #[test]
    fn a_retry_is_recognised_even_after_the_confirmation_went() {
        // The estimate changed under a running task. Its own retried begin must still read
        // "running", or the caller is told no and never closes it.
        let mut lifecycle = confirmed();
        lifecycle.begin_task("a", true, true).unwrap();
        lifecycle.accept_localization(located(8, false));
        assert_eq!(
            lifecycle.begin_task("a", true, true),
            Ok(Begun::AlreadyRunning)
        );
    }

    #[test]
    fn initialized_needs_both_the_confirmation_and_a_pose() {
        let mut lifecycle = Lifecycle::default();
        lifecycle.accept_localization(located(7, true));
        assert!(!lifecycle.is_initialized(true));
        assert!(!lifecycle.is_initialized(false));

        lifecycle.set_state(Target::Idle).unwrap();
        assert!(lifecycle.is_initialized(true));
        // Confirmed, with no `map -> base_link` to report: the gate and the message say so too.
        assert!(!lifecycle.is_initialized(false));
        assert_eq!(
            lifecycle.begin_task("move", true, false),
            Err(BeginRefusal::NotInitialized)
        );
        assert_eq!(
            lifecycle.message(false),
            "The robot has no position estimate yet."
        );
    }

    #[test]
    fn finishing_or_cancelling_changes_nothing_but_the_task() {
        for outcome in [Outcome::Completed, Outcome::Canceled] {
            let mut lifecycle = confirmed();
            lifecycle.begin_task("a", true, true).unwrap();
            assert_eq!(lifecycle.end_task("a", outcome, ""), Ended::Closed);
            assert_eq!(lifecycle.task(), None);
            assert_eq!(lifecycle.fault(), None);
            assert!(lifecycle.is_confirmed());
        }
    }

    #[test]
    fn a_posture_task_on_an_unconfirmed_robot_does_not_confirm_it() {
        let mut lifecycle = Lifecycle::default();
        lifecycle.accept_localization(located(7, true));
        lifecycle.begin_task("stand", false, false).unwrap();
        assert_eq!(
            lifecycle.end_task("stand", Outcome::Completed, ""),
            Ended::Closed
        );
        assert!(!lifecycle.is_confirmed());
    }

    #[test]
    fn a_failed_task_latches_until_the_operator_releases_it() {
        let mut lifecycle = confirmed();
        lifecycle.begin_task("a", true, true).unwrap();
        assert_eq!(
            lifecycle.end_task("a", Outcome::Failed, " goal occupied "),
            Ended::Latched
        );
        let fault = Fault {
            source: FaultSource::Task {
                task_id: "a".to_owned(),
            },
            reason: "goal occupied".to_owned(),
        };
        assert_eq!(lifecycle.fault(), Some(&fault));

        // Every task, the ones that need no position included.
        assert_eq!(
            lifecycle.begin_task("b", true, true),
            Err(BeginRefusal::ErrorLatched(fault.clone()))
        );
        assert_eq!(
            lifecycle.begin_task("stand", false, true),
            Err(BeginRefusal::ErrorLatched(fault.clone()))
        );
        // A refusal is not a failure: still one fault, still the first.
        assert_eq!(lifecycle.fault(), Some(&fault));

        assert_eq!(
            lifecycle.set_state(Target::Idle),
            Ok(Released {
                fault: Some(fault),
                task: None
            })
        );
        assert_eq!(lifecycle.fault(), None);
        assert_eq!(lifecycle.begin_task("b", true, true), Ok(Begun::Started));
    }

    #[test]
    fn an_error_can_be_released_without_confirming() {
        let mut lifecycle = confirmed();
        lifecycle.begin_task("a", true, true).unwrap();
        lifecycle.end_task("a", Outcome::Failed, "x");
        assert!(lifecycle.set_state(Target::Uninitialized).is_ok());
        assert_eq!(lifecycle.fault(), None);
        assert!(!lifecycle.is_confirmed());
    }

    #[test]
    fn a_refused_confirmation_releases_nothing() {
        let mut lifecycle = confirmed();
        lifecycle.begin_task("a", true, true).unwrap();
        lifecycle.end_task("a", Outcome::Failed, "x");
        lifecycle.accept_localization(located(8, false));
        assert_eq!(
            lifecycle.set_state(Target::Idle),
            Err(SwitchRefusal::NotConverged(NotConverged::GuessPending))
        );
        assert!(lifecycle.fault().is_some());
    }

    #[test]
    fn the_switch_drops_a_task_whose_end_never_came() {
        let mut lifecycle = confirmed();
        lifecycle.begin_task("gone", true, true).unwrap();
        assert_eq!(
            lifecycle.set_state(Target::Idle),
            Ok(Released {
                fault: None,
                task: Some("gone".to_owned())
            })
        );
        assert_eq!(lifecycle.begin_task("next", true, true), Ok(Begun::Started));
        // The stray report, if it ever comes, is for a task this robot is not running.
        assert_eq!(
            lifecycle.end_task("gone", Outcome::Failed, "x"),
            Ended::NotRunning
        );
        assert_eq!(lifecycle.fault(), None);
        assert_eq!(lifecycle.task(), Some("next"));
    }

    #[test]
    fn a_report_for_an_unknown_task_changes_nothing() {
        let mut lifecycle = confirmed();
        assert_eq!(
            lifecycle.end_task("never-begun", Outcome::Failed, "x"),
            Ended::NotRunning
        );
        assert_eq!(lifecycle.fault(), None);

        // And a report repeated after it was taken is the same no-op.
        lifecycle.begin_task("a", true, true).unwrap();
        assert_eq!(
            lifecycle.end_task("a", Outcome::Completed, ""),
            Ended::Closed
        );
        assert_eq!(
            lifecycle.end_task("a", Outcome::Failed, "x"),
            Ended::NotRunning
        );
        assert_eq!(lifecycle.fault(), None);
    }

    #[test]
    fn the_message_says_what_the_robot_is_waiting_for() {
        let mut lifecycle = Lifecycle::default();
        assert_eq!(
            lifecycle.message(false),
            "The robot has no position estimate yet."
        );

        lifecycle.accept_localization(Localization {
            map: String::new(),
            converged: false,
            epoch: 1,
        });
        assert_eq!(lifecycle.message(true), "No map is loaded.");

        lifecycle.accept_localization(located(2, false));
        assert_eq!(
            lifecycle.message(true),
            "The robot has not found its position on the map. Set an initial pose."
        );

        lifecycle.accept_localization(located(2, true));
        assert_eq!(
            lifecycle.message(true),
            "Waiting for an operator to confirm the robot's position."
        );

        lifecycle.set_state(Target::Idle).unwrap();
        assert_eq!(lifecycle.message(true), "");

        lifecycle.begin_task("a", true, true).unwrap();
        assert_eq!(lifecycle.message(true), "A task is running.");

        lifecycle.end_task("a", Outcome::Failed, "The goal is occupied");
        assert_eq!(
            lifecycle.message(true),
            "A task failed: The goal is occupied. Release the error before the robot takes \
             another task."
        );
    }

    #[test]
    fn a_failure_with_no_reason_still_reads_as_a_sentence() {
        let mut lifecycle = confirmed();
        lifecycle.begin_task("a", true, true).unwrap();
        lifecycle.end_task("a", Outcome::Failed, "  ");
        assert_eq!(
            lifecycle.message(true),
            "A task failed. Release the error before the robot takes another task."
        );
    }

    fn soft_estop() -> Driver {
        Driver {
            link_alive: true,
            soft_estop: true,
            ..Driver::default()
        }
    }

    fn standing() -> Driver {
        Driver {
            link_alive: true,
            ..Driver::default()
        }
    }

    fn cpu_overload(protection: bool) -> DriverFault {
        DriverFault {
            code: if protection { 0x8211 } else { 0x8201 },
            component: 0,
            protection,
            name: if protection {
                "CPU Usage Overload Protection"
            } else {
                "CPU Usage Overload Warning"
            }
            .to_owned(),
        }
    }

    #[test]
    fn a_soft_emergency_stop_latches_and_outlives_itself() {
        let mut lifecycle = confirmed();
        assert_eq!(lifecycle.accept_driver(standing()), DriverChange::Nothing);
        assert_eq!(lifecycle.fault(), None);

        assert_eq!(lifecycle.accept_driver(soft_estop()), DriverChange::Latched);
        assert_eq!(
            lifecycle.fault(),
            Some(&Fault {
                source: FaultSource::Driver,
                reason: "soft emergency stop".to_owned(),
            })
        );
        assert_eq!(
            lifecycle.message(true),
            "The robot reports a fault: soft emergency stop. The error can be released once \
             the robot no longer reports it."
        );

        // 3 s later the robot is idle by itself; the error is not
        assert_eq!(lifecycle.accept_driver(standing()), DriverChange::Cleared);
        assert!(lifecycle.fault().is_some());
        assert_eq!(
            lifecycle.message(true),
            "The robot reported a fault: soft emergency stop. Release the error before the \
             robot takes another task."
        );
        assert!(matches!(
            lifecycle.begin_task("a", false, true),
            Err(BeginRefusal::ErrorLatched(_))
        ));

        assert!(lifecycle.set_state(Target::Idle).is_ok());
        assert_eq!(lifecycle.fault(), None);
        assert_eq!(lifecycle.accept_driver(standing()), DriverChange::Nothing);
    }

    #[test]
    fn a_fault_the_robot_still_reports_cannot_be_released() {
        let mut lifecycle = confirmed();
        lifecycle.accept_driver(Driver {
            link_alive: true,
            hard_estop: true,
            ..Driver::default()
        });
        for target in [Target::Idle, Target::Uninitialized] {
            assert_eq!(
                lifecycle.set_state(target),
                Err(SwitchRefusal::FaultActive("hard emergency stop".to_owned()))
            );
        }
        // Refused, so nothing changed: confirmed still, the error still held
        assert!(lifecycle.is_confirmed());
        assert!(lifecycle.fault().is_some());

        // Gone quiet in it: the last word still stands
        lifecycle.accept_driver(Driver {
            link_alive: false,
            hard_estop: true,
            ..Driver::default()
        });
        assert!(lifecycle.set_state(Target::Idle).is_err());
    }

    #[test]
    fn the_code_that_explains_a_stop_joins_its_reason() {
        let mut lifecycle = confirmed();
        lifecycle.accept_driver(soft_estop());
        let with_code = Driver {
            faults: vec![DriverFault {
                component: 0x21,
                ..cpu_overload(true)
            }],
            ..soft_estop()
        };
        assert_eq!(
            lifecycle.accept_driver(with_code.clone()),
            DriverChange::Latched
        );
        assert_eq!(
            lifecycle.fault().unwrap().reason,
            "soft emergency stop; 0x8211 CPU Usage Overload Protection (component 0x21)"
        );
        // The same again says nothing new
        let again = Driver {
            link_alive: false,
            ..with_code
        };
        assert_eq!(lifecycle.accept_driver(again), DriverChange::Nothing);
    }

    #[test]
    fn a_warning_is_shown_and_latches_nothing() {
        let mut lifecycle = confirmed();
        let warning = Driver {
            faults: vec![cpu_overload(false)],
            ..standing()
        };
        assert_eq!(lifecycle.accept_driver(warning), DriverChange::Nothing);
        assert_eq!(lifecycle.fault(), None);
        assert_eq!(
            lifecycle.message(true),
            "The robot reports a warning: 0x8201 CPU Usage Overload Warning."
        );
        assert_eq!(lifecycle.begin_task("a", true, true), Ok(Begun::Started));
        assert_eq!(lifecycle.message(true), "A task is running.");
    }

    #[test]
    fn a_task_running_through_a_driver_fault_is_still_closed_by_its_report() {
        let mut lifecycle = confirmed();
        lifecycle.begin_task("a", true, true).unwrap();
        lifecycle.accept_driver(soft_estop());
        lifecycle.accept_driver(standing());
        assert_eq!(lifecycle.task(), Some("a"));

        // The task fails of it; the message stays the robot's own fault
        assert_eq!(
            lifecycle.end_task("a", Outcome::Failed, "follow path failed"),
            Ended::Latched
        );
        assert_eq!(lifecycle.task(), None);
        assert_eq!(lifecycle.fault().unwrap().source, FaultSource::Driver);
    }

    /// A fault of the robot's own controller must not reach the operator as a failed task.
    #[test]
    fn a_refused_task_is_told_which_kind_of_error_is_latched() {
        let mut lifecycle = confirmed();
        lifecycle.begin_task("a", true, true).unwrap();
        lifecycle.end_task("a", Outcome::Failed, "x");
        let refusal = lifecycle.begin_task("b", true, true).unwrap_err();
        assert!(refusal.sentence().contains("an earlier task failed"));

        lifecycle.accept_driver(soft_estop());
        let refusal = lifecycle.begin_task("b", true, true).unwrap_err();
        assert!(refusal.sentence().contains("it reported a fault"));
    }

    #[test]
    fn a_driver_fault_takes_over_a_failed_tasks_message() {
        let mut lifecycle = confirmed();
        lifecycle.begin_task("a", true, true).unwrap();
        lifecycle.end_task("a", Outcome::Failed, "goal occupied");
        assert_eq!(lifecycle.accept_driver(soft_estop()), DriverChange::Latched);
        assert_eq!(lifecycle.fault().unwrap().source, FaultSource::Driver);
    }

    /// `confirmed()` with `latch_on_task_failure` off.
    fn confirmed_not_latching() -> Lifecycle {
        let mut lifecycle = Lifecycle::new(false);
        lifecycle.accept_localization(located(7, true));
        lifecycle.set_state(Target::Idle).unwrap();
        lifecycle
    }

    #[test]
    fn a_failed_task_latches_nothing_when_the_switch_is_off() {
        let mut lifecycle = confirmed_not_latching();
        lifecycle.begin_task("a", true, true).unwrap();
        assert_eq!(
            lifecycle.end_task("a", Outcome::Failed, "docking failed"),
            Ended::FailedNotLatched
        );
        assert_eq!(lifecycle.task(), None);
        assert_eq!(lifecycle.fault(), None);
        assert!(lifecycle.is_confirmed());
        assert_eq!(lifecycle.begin_task("b", true, true), Ok(Begun::Started));
    }

    #[test]
    fn a_driver_fault_latches_with_the_switch_off_too() {
        let mut lifecycle = confirmed_not_latching();
        assert_eq!(lifecycle.accept_driver(soft_estop()), DriverChange::Latched);
        assert!(matches!(
            lifecycle.begin_task("a", true, true),
            Err(BeginRefusal::ErrorLatched(_))
        ));
    }
}
