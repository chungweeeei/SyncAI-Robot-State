//! `RobotState.mode` — which byobu session is up, polled from syncai_sys_manager.
//!
//! Deliberately a service poll and not a subscription: sys_manager DERIVES the mode by asking
//! byobu which session exists and never stores it, so it is the only party that can answer, and it
//! publishes no mode topic. Adding one there would mean a second source of truth to keep honest.
//!
//! The previous implementation hardcoded AUTO, which made the frontend's mode chip a lie whenever
//! a mapping session was live.

use rclrs::*;
use ros_env::syncai_common::msg::RobotMode;
use ros_env::syncai_common::srv::{GetMode, GetMode_Request, GetMode_Response};
use std::time::Duration;

/// How many poll ticks an unanswered request may sit before it is presumed dead and a fresh one is
/// sent. At the default 1 Hz that is 5 s — far longer than a healthy sys_manager needs (get_mode is
/// two `byobu has-session` subprocesses), but short enough to recover from a sys_manager restart
/// within a few polls instead of waiting forever on a reply that will never come.
const STALE_TICKS: u32 = 5;

const LOG_THROTTLE: Duration = Duration::from_secs(10);

/// For log lines only — the message carries the numeric constant.
fn mode_name(mode: u8) -> &'static str {
    match mode {
        RobotMode::MAINTENANCE => "MAINTENANCE",
        RobotMode::MANUAL => "MANUAL",
        RobotMode::AUTO => "AUTO",
        _ => "UNKNOWN",
    }
}

/// What a tick does about a request that is still unanswered.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
enum Unanswered {
    /// Not waited on for long enough to presume it dead.
    Wait,
    /// Presumed dead after `polls` ticks — e.g. sys_manager restarted between the send and its
    /// reply, so the response will never arrive. Send a fresh request.
    GiveUp { polls: u32 },
}

/// One more poll has gone by without a reply. Pure, so the give-up rule is tested without a
/// client.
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

/// Lives in the worker's payload and is only ever touched from the poll timer and the publish
/// tick, so it needs no lock: the reply is not handled by a callback on the executor's task pool
/// but collected here, on the next tick, from the [`Promise`] the request returned.
pub struct ModePoll {
    client: Client<GetMode>,
    logger: Logger,
    /// Starts at AUTO, not MAINTENANCE: this node only ever runs inside a session that sys_manager
    /// built or adopted, so "no answer yet" almost always means "the 1 Hz poll has not fired",
    /// not "the stack is down" — and AUTO is also exactly what the field reported for its entire
    /// hardcoded life. In a mapping session it reads AUTO for a poll period or two before
    /// correcting itself to MANUAL.
    reported: u8,
    /// The request in flight, if any. At most one: without this a sys_manager mid-switch (its
    /// switch handler holds a lock across ~40 byobu commands, and get_mode shares the node)
    /// would accumulate one queued request per tick, all answering at once when it frees up.
    ///
    /// Dropping it is how a request is given up on: rclrs discards a reply whose `Promise` is
    /// gone, so a late answer to an abandoned request can neither overwrite the fresher one nor
    /// be mistaken for it.
    in_flight: Option<InFlight>,
}

impl ModePoll {
    pub fn create(node: &Node) -> Result<Self, RclrsError> {
        Ok(Self {
            // Relative name, so it lands on <robot_id>/get_mode next to sys_manager's server
            client: node.create_client::<GetMode>("get_mode")?,
            logger: node.logger().clone(),
            reported: RobotMode::AUTO,
            in_flight: None,
        })
    }

    /// The last answer, or AUTO if none has arrived. Up to two poll periods stale by
    /// construction — one for the request, one until the tick that collects its reply; that is
    /// the accepted cost of not spamming sys_manager with subprocess-backed service calls at the
    /// publish rate, and of taking no lock for it.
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
                // An absent sys_manager is a normal condition to ride out — it restarts
                // independently of the sessions it manages — so the cached mode simply holds,
                // the same policy as every sample cache in this node. Waiting for the service
                // would block the worker instead.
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
                    // client's request board until its reply comes, if it ever does. That costs
                    // one entry per reply lost mid-flight — while sys_manager is simply down,
                    // the readiness check above stops us sending at all.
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

    /// Adopted even when success is false: per GetMode.srv, false means AMBIGUOUS (both sessions
    /// exist, possible only if they were built by hand) and `mode` then holds the first match —
    /// still the best available answer, and better than freezing the field on a staler one.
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
        assert_eq!(mode_name(250), "UNKNOWN");
    }
}
