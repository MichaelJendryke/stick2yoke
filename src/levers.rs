//! The power lever and the propeller lever on the right stick.
//!
//! As with the yoke, the stick sets how fast a lever moves, not where it is: a small
//! push moves it slowly, a full push fast, and it stays where it is when the stick is
//! let go. The right stick alone moves the power lever. With R1 held it moves the
//! propeller lever.
//!
//! Two speeds are set: one for the lightest push, right outside the stick's rest zone,
//! and one for the full push. In between the speed follows a straight line.
//!
//! The lever positions are read from the sim. While the stick rests, a lever is where
//! the sim says it is, so changes made in the sim itself are taken over, and a push
//! carries on from there.

use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::control::Simulator;
use crate::rate::{Deflection, MAX_STEP, Settings};

/// How long the stick has to rest before a lever is taken to be where the sim reports
/// it. Long enough for the sim to report back what it was last sent.
const TAKE_OVER_AFTER: Duration = Duration::from_millis(250);

/// One of the two levers.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Lever {
    Power,
    Propeller,
}

/// Value for one of the sim's lever inputs, 0 to 16383.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimLeverValue(i32);

impl SimLeverValue {
    pub const FULL: i32 = 16383;

    pub fn get(self) -> i32 {
        self.0
    }
}

/// Position of a lever in its forward travel: 0.0 is fully back, 1.0 fully forward.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LeverPosition(f32);

impl LeverPosition {
    /// From percent as the sim reports it. Below zero, the reverse range, counts as
    /// fully back.
    pub fn from_percent(percent: f32) -> Self {
        if percent.is_nan() {
            return Self(0.0);
        }
        Self((percent / 100.0).clamp(0.0, 1.0))
    }

    pub fn percent(self) -> f32 {
        self.0 * 100.0
    }

    /// The position after moving at `rate` for `elapsed`, limited to the ends of the
    /// travel.
    #[must_use]
    pub fn moved(self, rate: LeverRate, elapsed: Duration) -> Self {
        Self((self.0 + rate.0 * elapsed.as_secs_f32()).clamp(0.0, 1.0))
    }

    pub fn sim_value(self) -> SimLeverValue {
        // The position is within 0.0..=1.0, so the product fits an i32.
        SimLeverValue((self.0 * SimLeverValue::FULL as f32).round() as i32)
    }
}

/// How fast a lever moves right now, signed: forward is positive. A share of its
/// travel per second.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LeverRate(f32);

impl LeverRate {
    pub const STOPPED: Self = Self(0.0);

    pub fn percent_per_second(self) -> f32 {
        self.0 * 100.0
    }

    /// Whether the lever is being pulled back.
    fn is_backward(self) -> bool {
        self.0 < 0.0
    }
}

/// A speed setting of the levers, as a share of their travel per second. Stored in
/// settings as percent per second.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(from = "f32", into = "f32")]
pub struct LeverSpeed(f32);

impl LeverSpeed {
    pub const MAX_PERCENT: f32 = 100.0;
    /// The speed at full stick cannot be set below this, or the levers would not move.
    pub const MIN_FULL_PERCENT: f32 = 5.0;
    /// Start value of the speed at full stick.
    pub const DEFAULT_PERCENT: f32 = 40.0;
    /// Start value of the speed at the lightest push: the speed starts from nothing.
    pub const NONE: Self = Self(0.0);

    pub fn from_percent_per_second(percent: f32) -> Self {
        if percent.is_nan() {
            return Self::default();
        }
        Self(percent.clamp(0.0, Self::MAX_PERCENT) / 100.0)
    }

    pub fn percent_per_second(self) -> f32 {
        self.0 * 100.0
    }
}

impl Default for LeverSpeed {
    fn default() -> Self {
        Self::from_percent_per_second(Self::DEFAULT_PERCENT)
    }
}

impl From<f32> for LeverSpeed {
    fn from(percent: f32) -> Self {
        Self::from_percent_per_second(percent)
    }
}

impl From<LeverSpeed> for f32 {
    fn from(speed: LeverSpeed) -> Self {
        speed.percent_per_second()
    }
}

/// Settings of the lever part, the same for both levers. All fields are plain
/// validated values, so they are public.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct LeverSettings {
    /// The right stick moves the levers. Starts off.
    pub enabled: bool,
    /// The speed at the lightest push, right outside the stick's rest zone.
    pub low_speed: LeverSpeed,
    /// The speed at full stick. Before 0.4.1 this was the only speed, called `speed`.
    #[serde(alias = "speed")]
    pub high_speed: LeverSpeed,
}

impl Default for LeverSettings {
    fn default() -> Self {
        Self {
            enabled: false,
            low_speed: LeverSpeed::NONE,
            high_speed: LeverSpeed::default(),
        }
    }
}

impl LeverSettings {
    /// How fast a lever moves for a push of the stick. `push` is the deflection
    /// outside the rest zone, -1.0 fully back to 1.0 fully forward.
    ///
    /// At rest the lever does not move. The lightest push moves it at the low speed,
    /// the full push at the high speed, and in between the speed follows a straight
    /// line. A low speed set above the high one counts as the high one.
    pub fn rate_at(&self, push: f32) -> LeverRate {
        if push == 0.0 || push.is_nan() {
            return LeverRate::STOPPED;
        }
        let size = push.abs().min(1.0);
        let high = self.high_speed.0;
        let low = self.low_speed.0.min(high);
        LeverRate(push.signum() * (low + (high - low) * size))
    }
}

/// What the controller says for the levers.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct LeverInput {
    push: Deflection,
    r1_held: bool,
}

impl LeverInput {
    pub const REST: Self = Self {
        push: Deflection::REST,
        r1_held: false,
    };

    /// `push`: the right stick forward (positive) or back (negative).
    pub fn new(push: Deflection, r1_held: bool) -> Self {
        Self { push, r1_held }
    }

    pub fn push(self) -> Deflection {
        self.push
    }

    pub fn r1_held(self) -> bool {
        self.r1_held
    }

    /// The lever the stick moves right now: the propeller lever with R1 held, the
    /// power lever otherwise.
    pub fn lever(self) -> Lever {
        if self.r1_held {
            Lever::Propeller
        } else {
            Lever::Power
        }
    }
}

/// Where the sim says the two levers are, in percent of their forward travel. The
/// power lever is below zero in its reverse range.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct LeverReadings {
    power: f32,
    propeller: f32,
}

impl LeverReadings {
    pub fn new(power_percent: f32, propeller_percent: f32) -> Self {
        let sane = |percent: f32| if percent.is_nan() { 0.0 } else { percent };
        Self {
            power: sane(power_percent),
            propeller: sane(propeller_percent),
        }
    }

    pub fn power_percent(self) -> f32 {
        self.power
    }

    pub fn propeller_percent(self) -> f32 {
        self.propeller
    }

    pub fn percent(self, lever: Lever) -> f32 {
        match lever {
            Lever::Power => self.power,
            Lever::Propeller => self.propeller,
        }
    }
}

/// What the lever part is doing, shown in the window.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum LeverStatus {
    /// The box is not ticked.
    #[default]
    Off,
    /// The sim does not say where the levers are or which view it shows, as in the menus.
    Waiting,
    /// The sim shows another view than the cockpit. The right stick is left alone.
    NotInCockpit,
    /// The sim does not accept the lever inputs. The text says why.
    Impossible(String),
    /// The right stick moves the levers.
    Active,
}

/// One lever as this program follows it.
#[derive(Debug, Default)]
struct Track {
    /// Where the lever is. `None` until taken from the sim.
    position: Option<LeverPosition>,
    /// The value the sim was last sent. `None` after a position was taken over, so the
    /// next value is always sent.
    last_sent: Option<SimLeverValue>,
    /// Since when the stick has not moved this lever.
    resting_since: Option<Instant>,
}

impl Track {
    /// The stick does not move this lever. Once it has rested for a moment, the lever
    /// is where the sim says it is.
    fn rest(&mut self, now: Instant, reported_percent: f32) {
        let since = *self.resting_since.get_or_insert(now);
        if now.saturating_duration_since(since) < TAKE_OVER_AFTER {
            return;
        }
        self.position = Some(LeverPosition::from_percent(reported_percent));
        self.last_sent = None;
    }

    /// The stick moves this lever at `rate`. Returns the value to send, if it changed.
    fn push(
        &mut self,
        rate: LeverRate,
        elapsed: Duration,
        reported_percent: f32,
    ) -> Option<SimLeverValue> {
        self.resting_since = None;
        // Below zero the power lever is in its reverse range, which belongs to
        // whatever the pilot uses for reverse. Pulling back is left alone there;
        // pushing forward brings the lever out.
        if reported_percent < 0.0 && rate.is_backward() {
            return None;
        }
        let start = self
            .position
            .unwrap_or_else(|| LeverPosition::from_percent(reported_percent));
        let position = start.moved(rate, elapsed.min(MAX_STEP));
        self.position = Some(position);

        let value = position.sim_value();
        if self.last_sent == Some(value) {
            return None;
        }
        self.last_sent = Some(value);
        Some(value)
    }
}

/// Both levers.
#[derive(Debug, Default)]
pub struct Levers {
    power: Track,
    propeller: Track,
}

impl Levers {
    /// One round: the lever the stick picks is moved, the other one rests.
    pub fn round(
        &mut self,
        now: Instant,
        settings: &Settings,
        input: LeverInput,
        elapsed: Duration,
        sim: &mut dyn Simulator,
    ) -> LeverStatus {
        if !settings.levers.enabled {
            self.forget();
            return LeverStatus::Off;
        }
        if let Some(reason) = sim.lever_trouble() {
            self.forget();
            return LeverStatus::Impossible(reason);
        }
        let (Some(reported), Some(in_cockpit)) = (sim.lever_readings(), sim.cockpit_view()) else {
            self.forget();
            return LeverStatus::Waiting;
        };
        if !in_cockpit {
            // In other views the right stick belongs to the sim's camera.
            self.forget();
            return LeverStatus::NotInCockpit;
        }

        let push = settings.dead_zone.apply(input.push()).value();
        for lever in [Lever::Power, Lever::Propeller] {
            let moved = lever == input.lever() && push != 0.0;
            let track = self.track(lever);
            if !moved {
                track.rest(now, reported.percent(lever));
                continue;
            }
            let to_send = track.push(
                settings.levers.rate_at(push),
                elapsed,
                reported.percent(lever),
            );
            if let Some(value) = to_send {
                // If sending fails the link to the sim is gone, and the next round
                // reports that there are no values.
                let _ = sim.send_lever(lever, value, now);
            }
        }
        LeverStatus::Active
    }

    fn track(&mut self, lever: Lever) -> &mut Track {
        match lever {
            Lever::Power => &mut self.power,
            Lever::Propeller => &mut self.propeller,
        }
    }

    fn forget(&mut self) {
        self.power = Track::default();
        self.propeller = Track::default();
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rate::{DeadZone, SimAxes};
    use crate::simlink::{SimLinkError, SimReadings, SimState};

    const TICK: Duration = Duration::from_millis(10);

    /// Equal within what the sim's 16383 steps and float sums allow, in percent.
    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 0.02
    }

    /// A sim that reports lever positions and notes what the levers are sent. Like the
    /// real one it reports back what it was sent.
    struct FakeSim {
        readings: Option<LeverReadings>,
        cockpit: Option<bool>,
        trouble: Option<String>,
        sent: Vec<(Lever, i32)>,
        /// The lowest power the aircraft lets the lever go to, as an aircraft that
        /// holds the lever at flight idle in the air.
        power_floor: f32,
    }

    impl FakeSim {
        fn with_levers(power: f32, propeller: f32) -> Self {
            Self {
                readings: Some(LeverReadings::new(power, propeller)),
                cockpit: Some(true),
                trouble: None,
                sent: Vec::new(),
                power_floor: 0.0,
            }
        }

        fn power(&self) -> f32 {
            self.readings
                .expect("the test sim reports levers")
                .power_percent()
        }

        fn propeller(&self) -> f32 {
            self.readings
                .expect("the test sim reports levers")
                .propeller_percent()
        }
    }

    impl Simulator for FakeSim {
        fn maintain(&mut self, _now: Instant) -> SimState {
            SimState::Connected { complaint: None }
        }

        fn send(&mut self, _axes: SimAxes, _now: Instant) -> Result<(), SimLinkError> {
            Ok(())
        }

        fn readings(&self) -> Option<SimReadings> {
            None
        }

        fn lever_readings(&self) -> Option<LeverReadings> {
            self.readings
        }

        fn cockpit_view(&self) -> Option<bool> {
            self.cockpit
        }

        fn lever_trouble(&self) -> Option<String> {
            self.trouble.clone()
        }

        fn send_lever(
            &mut self,
            lever: Lever,
            value: SimLeverValue,
            _now: Instant,
        ) -> Result<(), SimLinkError> {
            self.sent.push((lever, value.get()));
            let percent = value.get() as f32 / SimLeverValue::FULL as f32 * 100.0;
            let now = self.readings.expect("the test sim reports levers");
            self.readings = Some(match lever {
                Lever::Power => {
                    LeverReadings::new(percent.max(self.power_floor), now.propeller_percent())
                }
                Lever::Propeller => LeverReadings::new(now.power_percent(), percent),
            });
            Ok(())
        }
    }

    /// The lever part with a clock the test advances.
    struct Bench {
        levers: Levers,
        sim: FakeSim,
        settings: Settings,
        now: Instant,
    }

    impl Bench {
        fn new(power: f32, propeller: f32) -> Self {
            let mut settings = Settings::plain(50.0);
            settings.levers.enabled = true;
            settings.levers.low_speed = LeverSpeed::NONE;
            settings.levers.high_speed = LeverSpeed::from_percent_per_second(40.0);
            Self {
                levers: Levers::default(),
                sim: FakeSim::with_levers(power, propeller),
                settings,
                now: Instant::now(),
            }
        }

        /// Runs `rounds` rounds of 10 ms with the right stick at `push` and R1 held or not.
        fn run(&mut self, rounds: usize, push: f32, r1_held: bool) -> LeverStatus {
            let input = LeverInput::new(Deflection::new(push), r1_held);
            let mut status = LeverStatus::Off;
            for _ in 0..rounds {
                self.now += TICK;
                status = self
                    .levers
                    .round(self.now, &self.settings, input, TICK, &mut self.sim);
            }
            status
        }

        /// Lets the stick rest long enough for the sim's positions to be taken over.
        fn settle(&mut self) {
            self.run(30, 0.0, false);
        }
    }

    #[test]
    fn lever_positions_and_speeds_stay_in_their_ranges() {
        assert_eq!(LeverPosition::from_percent(140.0).percent(), 100.0);
        assert_eq!(LeverPosition::from_percent(-20.0).percent(), 0.0);
        assert_eq!(LeverPosition::from_percent(f32::NAN).percent(), 0.0);
        assert_eq!(
            LeverSpeed::from_percent_per_second(-3.0).percent_per_second(),
            0.0
        );
        assert_eq!(
            LeverSpeed::from_percent_per_second(900.0).percent_per_second(),
            100.0
        );
        assert_eq!(
            LeverSpeed::from_percent_per_second(f32::NAN),
            LeverSpeed::default()
        );
        assert!(close(LeverSpeed::default().percent_per_second(), 40.0));
        assert_eq!(LeverSpeed::NONE.percent_per_second(), 0.0);
    }

    /// Lever speeds for tests: `low` at the lightest push, `high` at full stick.
    fn speeds(low: f32, high: f32) -> LeverSettings {
        LeverSettings {
            enabled: true,
            low_speed: LeverSpeed::from_percent_per_second(low),
            high_speed: LeverSpeed::from_percent_per_second(high),
        }
    }

    #[test]
    fn the_start_values_keep_the_speed_starting_from_nothing() {
        let settings = LeverSettings::default();

        assert!(!settings.enabled);
        assert_eq!(settings.low_speed, LeverSpeed::NONE);
        assert!(close(settings.high_speed.percent_per_second(), 40.0));
        assert!(close(settings.rate_at(0.5).percent_per_second(), 20.0));
    }

    #[test]
    fn at_rest_a_lever_does_not_move_whatever_the_low_speed() {
        let settings = speeds(15.0, 40.0);

        assert_eq!(settings.rate_at(0.0), LeverRate::STOPPED);
        assert_eq!(settings.rate_at(f32::NAN), LeverRate::STOPPED);
    }

    #[test]
    fn the_lightest_push_moves_at_the_low_speed_and_the_full_push_at_the_high_speed() {
        let settings = speeds(10.0, 40.0);

        assert!(close(settings.rate_at(0.001).percent_per_second(), 10.03));
        assert!(close(settings.rate_at(1.0).percent_per_second(), 40.0));
        assert!(close(settings.rate_at(-0.001).percent_per_second(), -10.03));
        assert!(close(settings.rate_at(-1.0).percent_per_second(), -40.0));
    }

    #[test]
    fn between_the_two_speeds_the_speed_follows_a_straight_line() {
        let settings = speeds(10.0, 40.0);

        assert!(close(settings.rate_at(0.5).percent_per_second(), 25.0));
        assert!(close(settings.rate_at(0.25).percent_per_second(), 17.5));
        assert!(close(settings.rate_at(-0.75).percent_per_second(), -32.5));
        // Equal steps of the stick give equal steps of the speed.
        let step =
            settings.rate_at(0.4).percent_per_second() - settings.rate_at(0.2).percent_per_second();
        let next =
            settings.rate_at(0.6).percent_per_second() - settings.rate_at(0.4).percent_per_second();
        assert!(close(step, next));
    }

    #[test]
    fn a_low_speed_above_the_high_one_counts_as_the_high_one() {
        let settings = speeds(60.0, 40.0);

        assert!(close(settings.rate_at(0.001).percent_per_second(), 40.0));
        assert!(close(settings.rate_at(1.0).percent_per_second(), 40.0));
    }

    #[test]
    fn a_push_beyond_full_counts_as_full() {
        let settings = speeds(10.0, 40.0);

        assert!(close(settings.rate_at(3.0).percent_per_second(), 40.0));
    }

    #[test]
    fn a_lever_position_becomes_the_sims_value() {
        assert_eq!(LeverPosition::from_percent(0.0).sim_value().get(), 0);
        assert_eq!(LeverPosition::from_percent(100.0).sim_value().get(), 16383);
        assert_eq!(LeverPosition::from_percent(50.0).sim_value().get(), 8192);
    }

    #[test]
    fn a_lever_moves_at_its_rate_and_stops_at_its_ends() {
        let settings = speeds(0.0, 40.0);
        let start = LeverPosition::from_percent(50.0);

        let forward = start.moved(settings.rate_at(1.0), Duration::from_millis(500));
        let back = start.moved(settings.rate_at(-0.5), Duration::from_millis(500));
        let end = start.moved(settings.rate_at(1.0), Duration::from_secs(10));
        let other_end = start.moved(settings.rate_at(-1.0), Duration::from_secs(10));

        assert!(close(forward.percent(), 70.0));
        assert!(close(back.percent(), 40.0));
        assert_eq!(end.percent(), 100.0);
        assert_eq!(other_end.percent(), 0.0);
    }

    #[test]
    fn r1_picks_the_propeller_lever() {
        assert_eq!(
            LeverInput::new(Deflection::REST, false).lever(),
            Lever::Power
        );
        assert_eq!(
            LeverInput::new(Deflection::REST, true).lever(),
            Lever::Propeller
        );
        assert_eq!(LeverInput::REST.lever(), Lever::Power);
    }

    #[test]
    fn the_levers_part_starts_switched_off_and_sends_nothing() {
        let mut bench = Bench::new(60.0, 100.0);
        bench.settings.levers.enabled = false;

        let status = bench.run(100, 1.0, false);

        assert!(!LeverSettings::default().enabled);
        assert_eq!(status, LeverStatus::Off);
        assert!(bench.sim.sent.is_empty());
    }

    #[test]
    fn a_full_push_moves_the_power_lever_at_the_set_speed() {
        let mut bench = Bench::new(20.0, 100.0);
        bench.settle();

        let status = bench.run(100, 1.0, false);

        // One second at 40 % per second.
        assert_eq!(status, LeverStatus::Active);
        assert!(close(bench.sim.power(), 60.0));
        assert_eq!(bench.sim.propeller(), 100.0);
    }

    #[test]
    fn a_small_push_moves_the_lever_slowly() {
        let mut small = Bench::new(50.0, 100.0);
        let mut full = Bench::new(50.0, 100.0);
        small.settle();
        full.settle();

        small.run(50, -0.2, false);
        full.run(50, -1.0, false);

        let small_way = 50.0 - small.sim.power();
        let full_way = 50.0 - full.sim.power();
        assert!(small_way > 3.0 && small_way < 5.0);
        assert!(close(full_way, 20.0));
    }

    #[test]
    fn with_a_low_speed_set_the_lightest_push_already_moves_the_lever_at_it() {
        let mut bench = Bench::new(50.0, 100.0);
        bench.settings.dead_zone = DeadZone::from_percent(10.0);
        bench.settings.levers.low_speed = LeverSpeed::from_percent_per_second(10.0);
        bench.settle();

        // Just outside the rest zone, for one second.
        bench.run(100, 0.11, false);

        let way = bench.sim.power() - 50.0;
        assert!(way > 10.0 && way < 10.6);
    }

    #[test]
    fn with_a_low_speed_set_the_rest_zone_still_holds_the_lever() {
        let mut bench = Bench::new(50.0, 100.0);
        bench.settings.dead_zone = DeadZone::from_percent(10.0);
        bench.settings.levers.low_speed = LeverSpeed::from_percent_per_second(10.0);
        bench.settle();

        bench.run(100, 0.09, false);

        assert!(bench.sim.sent.is_empty());
        assert_eq!(bench.sim.power(), 50.0);
    }

    #[test]
    fn the_dead_zone_applies_to_the_right_stick() {
        let mut bench = Bench::new(50.0, 100.0);
        bench.settings.dead_zone = DeadZone::from_percent(10.0);
        bench.settle();

        bench.run(100, 0.08, false);

        assert!(bench.sim.sent.is_empty());
        assert_eq!(bench.sim.power(), 50.0);
    }

    #[test]
    fn the_lever_stays_when_the_stick_is_let_go() {
        let mut bench = Bench::new(50.0, 100.0);
        bench.settle();
        bench.run(50, 1.0, false);
        let reached = bench.sim.power();
        let sent = bench.sim.sent.len();

        bench.run(300, 0.0, false);

        assert!(close(reached, 70.0));
        assert_eq!(bench.sim.power(), reached);
        assert_eq!(bench.sim.sent.len(), sent);
    }

    #[test]
    fn with_r1_the_propeller_lever_moves_and_the_power_lever_stays() {
        let mut bench = Bench::new(60.0, 100.0);
        bench.settle();

        bench.run(50, -1.0, true);

        assert!(close(bench.sim.propeller(), 80.0));
        assert_eq!(bench.sim.power(), 60.0);
        assert!(
            bench
                .sim
                .sent
                .iter()
                .all(|(lever, _)| *lever == Lever::Propeller)
        );
    }

    #[test]
    fn the_first_push_carries_on_from_where_the_sim_has_the_lever() {
        // Pushed at once, before the stick ever rested.
        let mut bench = Bench::new(73.0, 100.0);

        bench.run(1, 1.0, false);

        let (_, first) = bench.sim.sent[0];
        let first_percent = first as f32 / 16383.0 * 100.0;
        assert!(first_percent > 73.0 && first_percent < 74.0);
    }

    #[test]
    fn a_change_made_in_the_sim_is_taken_over_while_the_stick_rests() {
        let mut bench = Bench::new(50.0, 100.0);
        bench.settle();
        bench.run(25, 1.0, false);
        // The pilot moves the lever with the sim's own buttons or the mouse.
        bench.sim.readings = Some(LeverReadings::new(30.0, 100.0));
        bench.settle();

        bench.run(25, 1.0, false);

        // A quarter second at 40 % per second from 30 %, not from 60 %.
        assert!(close(bench.sim.power(), 40.0));
    }

    #[test]
    fn a_quick_second_push_carries_on_from_the_programs_own_position() {
        let mut bench = Bench::new(50.0, 100.0);
        bench.settle();
        bench.run(25, 1.0, false);
        // The sim's report lags: it still shows an older position.
        bench.sim.readings = Some(LeverReadings::new(55.0, 100.0));

        // Only a short rest, then on.
        bench.run(5, 0.0, false);
        bench.run(25, 1.0, false);

        assert!(close(bench.sim.power(), 70.0));
    }

    #[test]
    fn an_aircraft_that_holds_the_lever_at_flight_idle_is_followed() {
        // As the Black Square TBM in the air: the lever does not go below 15 %.
        let mut bench = Bench::new(40.0, 100.0);
        bench.sim.power_floor = 15.0;
        bench.settle();

        // Pulled back fully and held: the aircraft stops the lever at 15 %.
        bench.run(200, -1.0, false);
        assert_eq!(bench.sim.power(), 15.0);

        // After a rest, pushing forward carries on from 15 %, with no dead travel.
        bench.settle();
        bench.run(25, 1.0, false);
        assert!(close(bench.sim.power(), 25.0));
    }

    #[test]
    fn the_reverse_range_is_left_alone_when_pulling_back() {
        let mut bench = Bench::new(-30.0, 100.0);
        bench.settle();

        bench.run(100, -1.0, false);

        assert!(bench.sim.sent.is_empty());
        assert_eq!(bench.sim.power(), -30.0);
    }

    #[test]
    fn pushing_forward_brings_the_lever_out_of_the_reverse_range() {
        let mut bench = Bench::new(-30.0, 100.0);
        bench.settle();

        bench.run(25, 1.0, false);

        assert!(close(bench.sim.power(), 10.0));
    }

    #[test]
    fn outside_the_cockpit_view_the_right_stick_is_left_alone() {
        let mut bench = Bench::new(50.0, 100.0);
        bench.settle();
        bench.sim.cockpit = Some(false);

        let status = bench.run(100, 1.0, false);

        assert_eq!(status, LeverStatus::NotInCockpit);
        assert!(bench.sim.sent.is_empty());
    }

    #[test]
    fn without_word_from_the_sim_nothing_is_sent() {
        let mut no_levers = Bench::new(50.0, 100.0);
        no_levers.sim.readings = None;
        let mut no_view = Bench::new(50.0, 100.0);
        no_view.sim.cockpit = None;

        let without_levers = no_levers.run(50, 1.0, false);
        let without_view = no_view.run(50, 1.0, false);

        assert_eq!(without_levers, LeverStatus::Waiting);
        assert_eq!(without_view, LeverStatus::Waiting);
        assert!(no_levers.sim.sent.is_empty());
        assert!(no_view.sim.sent.is_empty());
    }

    #[test]
    fn a_sim_that_refuses_the_lever_inputs_is_reported() {
        let mut bench = Bench::new(50.0, 100.0);
        bench.sim.trouble = Some("the sim did not accept the input THROTTLE_SET".to_owned());

        let status = bench.run(10, 1.0, false);

        assert_eq!(
            status,
            LeverStatus::Impossible("the sim did not accept the input THROTTLE_SET".to_owned())
        );
        assert!(bench.sim.sent.is_empty());
    }

    #[test]
    fn back_in_the_cockpit_the_lever_starts_from_the_sims_position_again() {
        let mut bench = Bench::new(50.0, 100.0);
        bench.settle();
        bench.run(25, 1.0, false);
        bench.sim.cockpit = Some(false);
        bench.run(10, 0.0, false);
        bench.sim.readings = Some(LeverReadings::new(20.0, 100.0));
        bench.sim.cockpit = Some(true);

        bench.run(25, 1.0, false);

        assert!(close(bench.sim.power(), 30.0));
    }

    #[test]
    fn lever_readings_hand_back_what_they_were_given() {
        let readings = LeverReadings::new(62.5, f32::NAN);

        assert_eq!(readings.power_percent(), 62.5);
        assert_eq!(readings.propeller_percent(), 0.0);
        assert_eq!(readings.percent(Lever::Power), 62.5);
        assert_eq!(readings.percent(Lever::Propeller), 0.0);
    }
}
