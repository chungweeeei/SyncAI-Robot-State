//! The two battery latches — low battery and charging — and the `state` rollup that reads them
//! together with the state machine's facts (`lifecycle.rs`: confirmed position, running task,
//! latched failure).
//!
//! Pure: no ROS types, no clock, no logging. The caller decides what to say about the
//! [`LatchChange`] it gets back.

use std::fmt;

/// The hysteresis band, in percent (0-100): a bare comparison would flip `state` between IDLE
/// and WARNING on every publish for a pack sitting on the threshold.
///
/// The fields are private so that `clear > warn` holds for every value that exists.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Thresholds {
    warn: f64,
    clear: f64,
}

/// The default pair, and the fallback when a params file supplies an unusable one. 20% is the
/// number the frontend's status strip and syncai_driver_manager's safety TODO use for the same
/// condition.
pub const DEFAULT_WARN_PERCENTAGE: f64 = 20.0;
pub const DEFAULT_CLEAR_PERCENTAGE: f64 = 25.0;

impl Default for Thresholds {
    fn default() -> Self {
        Self {
            warn: DEFAULT_WARN_PERCENTAGE,
            clear: DEFAULT_CLEAR_PERCENTAGE,
        }
    }
}

impl Thresholds {
    /// Build a band, rejecting one that is not: equal thresholds are no hysteresis at all, and
    /// a clear value below the warn value is a latch that can never clear.
    pub fn new(warn: f64, clear: f64) -> Result<Self, InvalidBand> {
        if clear > warn {
            Ok(Self { warn, clear })
        } else {
            Err(InvalidBand { warn, clear })
        }
    }

    /// Latch WARNING below this.
    pub fn warn(self) -> f64 {
        self.warn
    }

    /// Release the latch only above this.
    pub fn clear(self) -> f64 {
        self.clear
    }
}

/// A warn/clear pair that is not a hysteresis band, carried for the log line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct InvalidBand {
    pub warn: f64,
    pub clear: f64,
}

impl fmt::Display for InvalidBand {
    fn fmt(&self, f: &mut fmt::Formatter<'_>) -> fmt::Result {
        write!(
            f,
            "low_battery_clear_percentage ({:.1}) must exceed low_battery_warn_percentage ({:.1})",
            self.clear, self.warn
        )
    }
}

/// What one tick did to the latch. Everything but [`Self::Held`] is worth a log line.
#[derive(Clone, Copy, Debug, PartialEq)]
pub enum LatchChange {
    /// Either inside the hysteresis band, or already on the side the reading calls for.
    Held,
    /// No evidence either way, so the latch keeps whatever it had.
    NoUsableSample {
        /// `None` when no `battery_state` has ever arrived; otherwise the reading that was
        /// rejected (always 0 or below, see [`LowBatteryLatch::update`]).
        sample: Option<f64>,
    },
    /// Crossed below `warn`; carries the reading that did it.
    Engaged(f64),
    /// Recovered above `clear`; carries the reading that did it.
    Cleared(f64),
}

/// Latched "the battery is low", driving `state = WARNING`. It only REPORTS: crossing the
/// threshold does not lie the robot down or block cmd_vel.
#[derive(Default)]
pub struct LowBatteryLatch {
    engaged: bool,
}

impl LowBatteryLatch {
    pub fn is_engaged(&self) -> bool {
        self.engaged
    }

    /// Advance the latch from the latest battery reading, in percent (0-100).
    ///
    /// Two readings would latch WARNING on a healthy robot, so neither moves the latch: no
    /// sample at all (a driver_manager that has not started), and `percentage == 0`, which
    /// syncai_driver_manager publishes for a BMS token it could not parse.
    pub fn update(&mut self, sample: Option<f64>, thresholds: Thresholds) -> LatchChange {
        let Some(percentage) = sample.filter(|p| *p > 0.0) else {
            return LatchChange::NoUsableSample { sample };
        };

        if !self.engaged && percentage < thresholds.warn {
            self.engaged = true;
            LatchChange::Engaged(percentage)
        } else if self.engaged && percentage > thresholds.clear {
            self.engaged = false;
            LatchChange::Cleared(percentage)
        } else {
            // Between the two thresholds the latch is left alone: that gap is the band.
            LatchChange::Held
        }
    }
}

/// What one `battery_state` says about charging: its `power_supply_status`, reduced to the two
/// values the [`ChargingLatch`] acts on.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum ChargeReading {
    /// `POWER_SUPPLY_STATUS_CHARGING`: the pack's net current over +0.1 A.
    Charging,
    /// `POWER_SUPPLY_STATUS_DISCHARGING`: the net current under -0.1 A.
    Discharging,
    /// Anything else, chiefly `NOT_CHARGING`: the current inside the deadband.
    Neither,
}

/// Latched "on the charger", driving `state = CHARGING`.
///
/// `power_supply_status` is the sign of the pack's NET current with a 0.1 A deadband, and a
/// nearly full pack's charge current tapers into that deadband with the contacts still made. So
/// the latch engages on a `Charging` reading and releases only on a `Discharging` one, which a
/// robot taken off the charger reads within a sample. Not a percentage rule: a full robot
/// standing idle elsewhere must not read `CHARGING`.
#[derive(Default)]
pub struct ChargingLatch {
    engaged: bool,
}

impl ChargingLatch {
    pub fn is_engaged(&self) -> bool {
        self.engaged
    }

    /// Advance the latch; `Some(new value)` when it changed.
    pub fn update(&mut self, reading: ChargeReading) -> Option<bool> {
        let next = match reading {
            ChargeReading::Charging => true,
            ChargeReading::Discharging => false,
            ChargeReading::Neither => self.engaged,
        };
        if next == self.engaged {
            None
        } else {
            self.engaged = next;
            Some(next)
        }
    }
}

/// The coarse `state` rollup, one variant per `RobotStatus` value. `state.rs` maps it to the
/// message's constants.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Status {
    Error,
    Uninitialized,
    Running,
    Charging,
    Warning,
    Idle,
}

impl Status {
    /// The `RobotStatus` constant's name, for the log: a line that says "state -> 4" sends its
    /// reader to the .msg.
    pub fn name(self) -> &'static str {
        match self {
            Status::Error => "ERROR",
            Status::Uninitialized => "UNINITIALIZED",
            Status::Running => "RUNNING",
            Status::Charging => "CHARGING",
            Status::Warning => "WARNING",
            Status::Idle => "IDLE",
        }
    }
}

/// Everything the rollup reads, named: five bools in a row would type-check in any order.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Rollup {
    /// A failure is latched (`Lifecycle::fault`).
    pub error: bool,
    /// An operator has confirmed the position AND there is a pose to report
    /// (`Lifecycle::is_initialized`).
    pub initialized: bool,
    /// A task is running (`Lifecycle::task`).
    pub running: bool,
    /// The [`ChargingLatch`].
    pub charging: bool,
    /// The [`LowBatteryLatch`].
    pub low_battery: bool,
}

/// Most-severe-first. **The order is a contract with syncai_backend** (README, "The state
/// machine"):
///
/// * `Error` first: it stops EVERY task and only a person ends it.
/// * `Uninitialized` above `Running`, so "neither `Error` nor `Uninitialized`" reads as "the
///   position is confirmed" without a field for it.
/// * `Charging` above `Warning`: a low pack on its charger is the problem being solved. The
///   low-battery latch keeps running underneath.
pub fn derive_status(facts: Rollup) -> Status {
    if facts.error {
        Status::Error
    } else if !facts.initialized {
        Status::Uninitialized
    } else if facts.running {
        Status::Running
    } else if facts.charging {
        Status::Charging
    } else if facts.low_battery {
        Status::Warning
    } else {
        Status::Idle
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_charging_latch_engages_only_on_a_charge_current() {
        let mut latch = ChargingLatch::default();
        // A full robot standing idle, its current in the deadband, has not been seen charging
        assert_eq!(latch.update(ChargeReading::Neither), None);
        assert!(!latch.is_engaged());
        assert_eq!(latch.update(ChargeReading::Charging), Some(true));
        assert!(latch.is_engaged());
        assert_eq!(latch.update(ChargeReading::Charging), None);
    }

    #[test]
    fn a_filling_pack_on_the_charger_stays_charging() {
        let mut latch = ChargingLatch::default();
        latch.update(ChargeReading::Charging);
        // The charge current tapers into the deadband as the pack fills
        assert_eq!(latch.update(ChargeReading::Neither), None);
        assert!(latch.is_engaged());
    }

    #[test]
    fn taken_off_the_charger_it_releases_on_the_first_discharge() {
        let mut latch = ChargingLatch::default();
        latch.update(ChargeReading::Charging);
        latch.update(ChargeReading::Neither);
        assert_eq!(latch.update(ChargeReading::Discharging), Some(false));
        assert!(!latch.is_engaged());
        assert_eq!(latch.update(ChargeReading::Neither), None);
        assert!(!latch.is_engaged());
    }

    /// A confirmed robot at rest on a healthy pack; each test changes what it is about.
    const AT_REST: Rollup = Rollup {
        error: false,
        initialized: true,
        running: false,
        charging: false,
        low_battery: false,
    };

    #[test]
    fn a_latched_error_outranks_everything() {
        for initialized in [false, true] {
            for running in [false, true] {
                let facts = Rollup {
                    error: true,
                    initialized,
                    running,
                    charging: true,
                    low_battery: true,
                };
                assert_eq!(derive_status(facts), Status::Error);
            }
        }
    }

    #[test]
    fn an_unconfirmed_robot_is_uninitialized_whatever_else_is_true() {
        for running in [false, true] {
            for charging in [false, true] {
                for low_battery in [false, true] {
                    let facts = Rollup {
                        initialized: false,
                        running,
                        charging,
                        low_battery,
                        ..AT_REST
                    };
                    assert_eq!(derive_status(facts), Status::Uninitialized);
                }
            }
        }
    }

    #[test]
    fn a_running_task_outranks_the_battery() {
        let facts = Rollup {
            running: true,
            charging: true,
            low_battery: true,
            ..AT_REST
        };
        assert_eq!(derive_status(facts), Status::Running);
    }

    #[test]
    fn charging_outranks_a_low_battery() {
        let charging = Rollup {
            charging: true,
            ..AT_REST
        };
        assert_eq!(derive_status(charging), Status::Charging);
        assert_eq!(
            derive_status(Rollup {
                low_battery: true,
                ..charging
            }),
            Status::Charging
        );
    }

    #[test]
    fn a_low_battery_off_the_charger_warns() {
        assert_eq!(
            derive_status(Rollup {
                low_battery: true,
                ..AT_REST
            }),
            Status::Warning
        );
        assert_eq!(derive_status(AT_REST), Status::Idle);
    }

    #[test]
    fn a_healthy_pack_leaves_the_latch_clear() {
        let mut latch = LowBatteryLatch::default();
        assert_eq!(
            latch.update(Some(80.0), Thresholds::default()),
            LatchChange::Held
        );
        assert!(!latch.is_engaged());
    }

    #[test]
    fn the_band_between_the_thresholds_holds_whatever_the_latch_had() {
        let mut latch = LowBatteryLatch::default();
        let thresholds = Thresholds::default();

        // Climbing into the band from above never latches
        assert_eq!(latch.update(Some(22.0), thresholds), LatchChange::Held);
        assert!(!latch.is_engaged());

        // Latch below 20, then 22 is inside the band again and must NOT clear it
        assert_eq!(
            latch.update(Some(19.0), thresholds),
            LatchChange::Engaged(19.0)
        );
        assert!(latch.is_engaged());
        assert_eq!(latch.update(Some(22.0), thresholds), LatchChange::Held);
        assert!(latch.is_engaged());

        // Only above 25 does it clear
        assert_eq!(
            latch.update(Some(26.0), thresholds),
            LatchChange::Cleared(26.0)
        );
        assert!(!latch.is_engaged());
    }

    #[test]
    fn a_missing_sample_is_not_a_flat_battery() {
        let mut latch = LowBatteryLatch::default();
        assert_eq!(
            latch.update(None, Thresholds::default()),
            LatchChange::NoUsableSample { sample: None }
        );
        assert!(!latch.is_engaged());
    }

    /// A corrupt BMS token publishes 0.0, which must not be read as an empty pack — and must not
    /// clear an already-latched warning either.
    #[test]
    fn a_zero_reading_moves_the_latch_in_neither_direction() {
        let mut latch = LowBatteryLatch::default();
        let thresholds = Thresholds::default();

        assert_eq!(
            latch.update(Some(0.0), thresholds),
            LatchChange::NoUsableSample { sample: Some(0.0) }
        );
        assert!(!latch.is_engaged());

        latch.update(Some(19.0), thresholds);
        assert!(latch.is_engaged());
        latch.update(Some(0.0), thresholds);
        assert!(latch.is_engaged());
    }

    #[test]
    fn a_band_is_accepted_as_supplied() {
        let thresholds = Thresholds::new(30.0, 40.0).unwrap();
        assert_eq!(thresholds.warn(), 30.0);
        assert_eq!(thresholds.clear(), 40.0);
    }

    /// Equal or inverted pairs are rejected as a pair, carrying what was supplied for the log.
    #[test]
    fn an_unusable_band_is_rejected() {
        assert_eq!(
            Thresholds::new(30.0, 30.0),
            Err(InvalidBand {
                warn: 30.0,
                clear: 30.0,
            })
        );
        assert_eq!(
            Thresholds::new(30.0, 20.0),
            Err(InvalidBand {
                warn: 30.0,
                clear: 20.0,
            })
        );
    }

    #[test]
    fn the_defaults_are_themselves_a_valid_band() {
        assert_eq!(
            Thresholds::new(DEFAULT_WARN_PERCENTAGE, DEFAULT_CLEAR_PERCENTAGE),
            Ok(Thresholds::default())
        );
    }

    #[test]
    fn an_invalid_band_names_both_values() {
        let text = InvalidBand {
            warn: 30.0,
            clear: 20.0,
        }
        .to_string();
        assert!(text.contains("20.0") && text.contains("30.0"), "{text}");
    }
}
