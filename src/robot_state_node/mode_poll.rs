//! `RobotState.mode` — which byobu session is up, polled from syncai_sys_manager.
//!
//! A service poll and not a subscription: sys_manager DERIVES the mode by asking byobu which
//! session exists and never stores it, so it publishes no mode topic. Each call costs it two
//! `byobu has-session` subprocesses, which is why the poll has a rate of its own, kept slow.

use rclrs::*;
use ros_env::syncai_common::msg::RobotMode;
use ros_env::syncai_common::srv::{GetMode, GetMode_Request, GetMode_Response};
use std::time::Duration;

/// How many poll ticks an unanswered request may sit before it is presumed dead and a fresh one is
/// sent: 5 s at the default 1 Hz, far longer than a healthy sys_manager needs.
const STALE_TICKS: u32 = 5;

const LOG_THROTTLE: Duration = Duration::from_secs(10);

/// For log lines only — the message carries the numeric constant.
fn mode_name(mode: u8) -> &'static str {
    match mode {
        RobotMode::MAINTENANCE => "MAINTENANCE",
        RobotMode::MANUAL => "MANUAL",
        RobotMode::AUTO => "AUTO",
        RobotMode::CALIBRATION => "CALIBRATION",
        _ => "UNKNOWN",
    }
}

/// What a tick does about a request that is still unanswered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Unanswered {
    /// Not waited on for long enough to presume it dead.
    Wait,
    /// Presumed dead after `polls` ticks (sys_manager restarted between the send and its reply).
    /// Send a fresh request.
    GiveUp { polls: u32 },
}

/// One more poll has gone by without a reply.
fn another_poll(waited: &mut u32) -> Unanswered {
    *waited += 1;
    if *waited < STALE_TICKS {
        Unanswered::Wait
    } else {
        Unanswered::GiveUp { polls: *waited }
    }
}

struct InFlight {
    reply: Promise<GetMode_Response>,
    /// Polls it has gone unanswered.
    waited: u32,
}

/// Lives in the worker's payload and takes no lock: the reply is collected on a later tick from
/// the [`Promise`] the request returned. A `call_then` callback would run on the executor's task
/// pool, outside the worker, and need one.
pub struct ModePoll {
    client: Client<GetMode>,
    logger: Logger,
    /// Starts at AUTO, not MAINTENANCE: this node only runs inside a session sys_manager built
    /// or adopted, so "no answer yet" means "the poll has not fired", not "the stack is down".
    reported: u8,
    /// The request in flight, if any. At most one: a sys_manager busy with a mode switch would
    /// otherwise queue one request per tick and answer them all at once.
    ///
    /// Dropping it is how a request is given up on: rclrs discards a reply whose `Promise` is
    /// gone, so a late answer to an abandoned request cannot overwrite the fresher one.
    in_flight: Option<InFlight>,
}

impl ModePoll {
    pub fn create(node: &Node) -> Result<Self, RclrsError> {
        Ok(Self {
            client: node.create_client::<GetMode>("get_mode")?,
            logger: node.logger().clone(),
            reported: RobotMode::AUTO,
            in_flight: None,
        })
    }

    /// The last answer, or AUTO if none has arrived. Up to two poll periods stale: one for the
    /// request, one until the tick that collects its reply.
    pub fn reported_mode(&self) -> u8 {
        self.reported
    }

    /// One poll. Non-blocking by construction: collect the reply if it has come, a readiness
    /// check, then at most one async request.
    pub fn tick(&mut self) {
        // Collected before the readiness check: a sys_manager that answered and then went down
        // has still answered.
        if let Some(request) = &mut self.in_flight {
            match request.reply.try_recv() {
                Ok(Some(response)) => {
                    self.in_flight = None;
                    self.adopt(&response);
                }
                Ok(None) => {}
                // The client let go of the request without an answer; none will come.
                Err(_) => self.in_flight = None,
            }
        }

        match self.client.service_is_ready() {
            Ok(true) => {}
            Ok(false) => {
                // An absent sys_manager is a normal condition to ride out: the cached mode
                // holds. Waiting for the service would block the worker.
                log_warn!(
                    self.logger.throttle(LOG_THROTTLE),
                    "[ModePoll] get_mode service unavailable; holding mode {}",
                    mode_name(self.reported),
                );
                return;
            }
            Err(e) => {
                log_warn!(
                    self.logger.throttle(LOG_THROTTLE),
                    "[ModePoll] could not check whether get_mode is ready: {e}"
                );
                return;
            }
        }

        if let Some(request) = &mut self.in_flight {
            match another_poll(&mut request.waited) {
                Unanswered::Wait => return,
                Unanswered::GiveUp { polls } => {
                    // rclrs has no `prune_pending_requests`: the abandoned request stays in the
                    // client's request board. One entry per reply lost mid-flight; while
                    // sys_manager is down, the readiness check above stops us sending at all.
                    log_warn!(
                        &self.logger,
                        "[ModePoll] get_mode unanswered for {polls} polls; retrying"
                    );
                    self.in_flight = None;
                }
            }
        }

        match self.client.call(&GetMode_Request::default()) {
            Ok(reply) => self.in_flight = Some(InFlight { reply, waited: 0 }),
            // Nothing went out, so nothing is in flight: the next tick sends again.
            Err(e) => log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[ModePoll] failed to send a get_mode request: {e}"
            ),
        }
    }

    /// Adopted even when success is false: per GetMode.srv that means AMBIGUOUS (two sessions
    /// exist) and `mode` holds the first match, still the best available answer.
    fn adopt(&mut self, response: &GetMode_Response) {
        if !response.success {
            log_warn!(
                self.logger.throttle(LOG_THROTTLE),
                "[ModePoll] get_mode reports an ambiguous mode: {}",
                response.message,
            );
        }
        let previous = std::mem::replace(&mut self.reported, response.mode);
        if previous != response.mode {
            log_info!(
                &self.logger,
                "[ModePoll] mode {} -> {} (session '{}')",
                mode_name(previous),
                mode_name(response.mode),
                response.session,
            );
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_unanswered_request_is_waited_on_then_given_up() {
        let mut waited = 0;
        for _ in 1..STALE_TICKS {
            assert_eq!(another_poll(&mut waited), Unanswered::Wait);
        }
        assert_eq!(
            another_poll(&mut waited),
            Unanswered::GiveUp { polls: STALE_TICKS }
        );
    }

    #[test]
    fn unknown_mode_numbers_have_a_name_for_the_log() {
        assert_eq!(mode_name(RobotMode::AUTO), "AUTO");
        assert_eq!(mode_name(RobotMode::MANUAL), "MANUAL");
        assert_eq!(mode_name(RobotMode::MAINTENANCE), "MAINTENANCE");
        assert_eq!(mode_name(RobotMode::CALIBRATION), "CALIBRATION");
        assert_eq!(mode_name(250), "UNKNOWN");
    }
}
