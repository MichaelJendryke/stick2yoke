//! The maths: stick deflection to turning speed to yoke position.
//!
//! Directions used everywhere in this program:
//! - roll: negative is left, positive is right
//! - pitch: negative is forward (push, nose down), positive is back (pull, nose up)

use std::time::Duration;

use serde::{Deserialize, Serialize};

/// Longest time one step accounts for. A stalled loop must not make the yoke jump.
pub const MAX_STEP: Duration = Duration::from_millis(50);

/// Deflection of one stick axis: -1.0 is fully left or forward, 1.0 fully right or back.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Deflection(f32);

impl Deflection {
    pub const REST: Self = Self(0.0);

    pub fn new(value: f32) -> Self {
        if value.is_nan() {
            return Self::REST;
        }
        Self(value.clamp(-1.0, 1.0))
    }

    /// From the controller's byte: 0 is fully left or forward, 255 fully right or back,
    /// 128 is rest.
    pub fn from_raw(raw: u8) -> Self {
        Self::new((f32::from(raw) - 128.0) / 127.0)
    }

    pub fn value(self) -> f32 {
        self.0
    }
}

/// State of the left stick in one controller report.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Stick {
    x: Deflection,
    y: Deflection,
    pressed: bool,
}

impl Stick {
    pub const REST: Self = Self {
        x: Deflection::REST,
        y: Deflection::REST,
        pressed: false,
    };

    pub fn new(x: Deflection, y: Deflection, pressed: bool) -> Self {
        Self { x, y, pressed }
    }

    /// Left (negative) to right (positive).
    pub fn x(self) -> Deflection {
        self.x
    }

    /// Forward (negative) to back (positive).
    pub fn y(self) -> Deflection {
        self.y
    }

    /// Whether the stick is pressed down (clicked).
    pub fn pressed(self) -> bool {
        self.pressed
    }
}

/// Share of the stick travel around the rest position that is ignored.
/// Stored in settings as percent.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(from = "f32", into = "f32")]
pub struct DeadZone(f32);

impl DeadZone {
    pub const MAX_PERCENT: f32 = 40.0;
    pub const DEFAULT_PERCENT: f32 = 10.0;

    pub fn from_percent(percent: f32) -> Self {
        if percent.is_nan() {
            return Self::default();
        }
        Self(percent.clamp(0.0, Self::MAX_PERCENT) / 100.0)
    }

    pub fn percent(self) -> f32 {
        self.0 * 100.0
    }

    /// Cuts the dead zone out and stretches the rest over the full range. The result
    /// starts at zero at the edge of the dead zone and still reaches 1 at full stick,
    /// so the turning speed has no jump.
    pub fn apply(self, deflection: Deflection) -> Deflection {
        let size = deflection.value().abs();
        if size <= self.0 {
            return Deflection::REST;
        }
        Deflection::new(deflection.value().signum() * (size - self.0) / (1.0 - self.0))
    }
}

impl Default for DeadZone {
    fn default() -> Self {
        Self::from_percent(Self::DEFAULT_PERCENT)
    }
}

impl From<f32> for DeadZone {
    fn from(percent: f32) -> Self {
        Self::from_percent(percent)
    }
}

impl From<DeadZone> for f32 {
    fn from(dead_zone: DeadZone) -> Self {
        dead_zone.percent()
    }
}

/// Turning speed of a yoke axis at full stick. 100 % per second takes the yoke from
/// neutral to its stop in one second. Stored in settings as percent per second.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(from = "f32", into = "f32")]
pub struct MaxSpeed(f32);

impl MaxSpeed {
    pub const MIN_PERCENT: f32 = 5.0;
    pub const MAX_PERCENT: f32 = 200.0;
    pub const DEFAULT_PERCENT: f32 = 50.0;

    pub fn from_percent_per_second(percent: f32) -> Self {
        if percent.is_nan() {
            return Self::default();
        }
        Self(percent.clamp(Self::MIN_PERCENT, Self::MAX_PERCENT) / 100.0)
    }

    pub fn percent_per_second(self) -> f32 {
        self.0 * 100.0
    }
}

impl Default for MaxSpeed {
    fn default() -> Self {
        Self::from_percent_per_second(Self::DEFAULT_PERCENT)
    }
}

impl From<f32> for MaxSpeed {
    fn from(percent: f32) -> Self {
        Self::from_percent_per_second(percent)
    }
}

impl From<MaxSpeed> for f32 {
    fn from(speed: MaxSpeed) -> Self {
        speed.percent_per_second()
    }
}

/// Turning speed of a yoke axis right now, signed, as a share of the way from neutral
/// to the stop per second.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct TurnSpeed(f32);

impl TurnSpeed {
    pub const STOPPED: Self = Self(0.0);

    pub fn percent_per_second(self) -> f32 {
        self.0 * 100.0
    }

    /// This speed as a share of `max`, -1.0 to 1.0. Used to draw the speed bar.
    pub fn share_of(self, max: MaxSpeed) -> f32 {
        (self.0 / max.0).clamp(-1.0, 1.0)
    }
}

/// Turning speed for one axis: the stick deflection outside the dead zone, times the
/// speed at full stick.
pub fn turn_speed(deflection: Deflection, dead_zone: DeadZone, max: MaxSpeed) -> TurnSpeed {
    TurnSpeed(dead_zone.apply(deflection).value() * max.0)
}

/// Value for one of the sim's axis inputs, -16383 to 16383.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimAxisValue(i32);

impl SimAxisValue {
    pub const FULL: i32 = 16383;
    pub const NEUTRAL: Self = Self(0);

    pub fn get(self) -> i32 {
        self.0
    }
}

/// The two values sent to the sim.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimAxes {
    ailerons: SimAxisValue,
    elevator: SimAxisValue,
}

impl SimAxes {
    pub const NEUTRAL: Self = Self {
        ailerons: SimAxisValue::NEUTRAL,
        elevator: SimAxisValue::NEUTRAL,
    };

    pub fn ailerons(self) -> SimAxisValue {
        self.ailerons
    }

    pub fn elevator(self) -> SimAxisValue {
        self.elevator
    }
}

/// Position of one yoke axis: -1.0 and 1.0 are the stops, 0.0 is neutral.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct AxisPosition(f32);

impl AxisPosition {
    pub const NEUTRAL: Self = Self(0.0);

    pub fn value(self) -> f32 {
        self.0
    }

    pub fn percent(self) -> f32 {
        self.0 * 100.0
    }

    /// The position after turning at `speed` for `elapsed`, limited to the stops.
    #[must_use]
    pub fn advance(self, speed: TurnSpeed, elapsed: Duration) -> Self {
        Self((self.0 + speed.0 * elapsed.as_secs_f32()).clamp(-1.0, 1.0))
    }

    /// The value for the sim. The sim's documented position values are negative for
    /// left and for elevator down, the same directions as in this program, so the
    /// value is sent as it is unless `reverse` is set.
    pub fn sim_value(self, reverse: bool) -> SimAxisValue {
        // The position is within -1.0..=1.0, so the product fits an i32.
        let value = (self.0 * SimAxisValue::FULL as f32).round() as i32;
        SimAxisValue(if reverse { -value } else { value })
    }
}

/// Settings of one yoke axis. Both fields are plain validated values, so they are public.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct AxisSettings {
    /// Turning speed at full stick.
    pub max_speed: MaxSpeed,
    /// Send the mirrored value to the sim.
    pub reverse: bool,
}

/// Everything the user can set in the window.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub roll: AxisSettings,
    pub pitch: AxisSettings,
    /// One dead zone for both stick axes.
    pub dead_zone: DeadZone,
}

#[cfg(test)]
impl Settings {
    /// Settings for tests: no dead zone, the same speed on both axes, nothing reversed.
    pub(crate) fn plain(speed_percent: f32) -> Self {
        let axis = AxisSettings {
            max_speed: MaxSpeed::from_percent_per_second(speed_percent),
            reverse: false,
        };
        Self {
            roll: axis,
            pitch: axis,
            dead_zone: DeadZone::from_percent(0.0),
        }
    }
}

/// Position of the yoke on both axes.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Yoke {
    roll: AxisPosition,
    pitch: AxisPosition,
}

impl Yoke {
    pub const NEUTRAL: Self = Self {
        roll: AxisPosition::NEUTRAL,
        pitch: AxisPosition::NEUTRAL,
    };

    pub fn roll(self) -> AxisPosition {
        self.roll
    }

    pub fn pitch(self) -> AxisPosition {
        self.pitch
    }

    pub fn sim_axes(self, settings: &Settings) -> SimAxes {
        SimAxes {
            ailerons: self.roll.sim_value(settings.roll.reverse),
            elevator: self.pitch.sim_value(settings.pitch.reverse),
        }
    }
}

/// Turning speed of both yoke axes.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Turn {
    roll: TurnSpeed,
    pitch: TurnSpeed,
}

impl Turn {
    pub fn roll(self) -> TurnSpeed {
        self.roll
    }

    pub fn pitch(self) -> TurnSpeed {
        self.pitch
    }
}

/// What one step of the [`YokeEngine`] did.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Step {
    turn: Turn,
    centred: bool,
}

impl Step {
    pub fn turn(self) -> Turn {
        self.turn
    }

    /// Whether the stick press put the yoke back to neutral in this step.
    pub fn centred(self) -> bool {
        self.centred
    }
}

/// Holds the yoke position and moves it by the stick.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct YokeEngine {
    yoke: Yoke,
    was_pressed: bool,
}

impl YokeEngine {
    pub fn yoke(&self) -> Yoke {
        self.yoke
    }

    /// Puts both axes to neutral.
    pub fn centre(&mut self) {
        self.yoke = Yoke::NEUTRAL;
    }

    /// One step: a new stick press centres the yoke, then the stick turns it for
    /// `elapsed` (at most [`MAX_STEP`]). Holding the press does not keep it centred.
    pub fn step(&mut self, stick: Stick, settings: &Settings, elapsed: Duration) -> Step {
        let centred = stick.pressed() && !self.was_pressed;
        self.was_pressed = stick.pressed();
        if centred {
            self.centre();
        }

        let elapsed = elapsed.min(MAX_STEP);
        let turn = Turn {
            roll: turn_speed(stick.x(), settings.dead_zone, settings.roll.max_speed),
            pitch: turn_speed(stick.y(), settings.dead_zone, settings.pitch.max_speed),
        };
        self.yoke = Yoke {
            roll: self.yoke.roll.advance(turn.roll, elapsed),
            pitch: self.yoke.pitch.advance(turn.pitch, elapsed),
        };
        Step { turn, centred }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    const TICK: Duration = Duration::from_millis(10);

    fn close(a: f32, b: f32) -> bool {
        (a - b).abs() < 1e-4
    }

    fn stick(x: f32, y: f32, pressed: bool) -> Stick {
        Stick::new(Deflection::new(x), Deflection::new(y), pressed)
    }

    #[test]
    fn raw_byte_maps_to_deflection() {
        assert_eq!(Deflection::from_raw(128), Deflection::REST);
        assert_eq!(Deflection::from_raw(255).value(), 1.0);
        assert_eq!(Deflection::from_raw(0).value(), -1.0);
        assert!(Deflection::from_raw(64).value() < 0.0);
    }

    #[test]
    fn deflection_is_limited_and_never_nan() {
        assert_eq!(Deflection::new(3.0).value(), 1.0);
        assert_eq!(Deflection::new(-3.0).value(), -1.0);
        assert_eq!(Deflection::new(f32::NAN), Deflection::REST);
    }

    #[test]
    fn dead_zone_of_zero_changes_nothing() {
        let dead_zone = DeadZone::from_percent(0.0);

        assert!(close(dead_zone.apply(Deflection::new(0.03)).value(), 0.03));
        assert!(close(dead_zone.apply(Deflection::new(-1.0)).value(), -1.0));
    }

    #[test]
    fn dead_zone_ignores_small_deflection_and_starts_at_zero() {
        let dead_zone = DeadZone::from_percent(10.0);

        assert_eq!(dead_zone.apply(Deflection::new(0.05)), Deflection::REST);
        assert_eq!(dead_zone.apply(Deflection::new(-0.1)), Deflection::REST);
        assert!(dead_zone.apply(Deflection::new(0.11)).value() < 0.02);
        assert!(close(dead_zone.apply(Deflection::new(0.55)).value(), 0.5));
        assert!(close(dead_zone.apply(Deflection::new(1.0)).value(), 1.0));
        assert!(close(dead_zone.apply(Deflection::new(-1.0)).value(), -1.0));
    }

    #[test]
    fn dead_zone_at_its_largest_still_reaches_full_speed() {
        let dead_zone = DeadZone::from_percent(40.0);

        assert_eq!(dead_zone.apply(Deflection::new(0.4)), Deflection::REST);
        assert!(close(dead_zone.apply(Deflection::new(0.7)).value(), 0.5));
        assert!(close(dead_zone.apply(Deflection::new(1.0)).value(), 1.0));
    }

    #[test]
    fn settings_values_are_limited_to_their_ranges() {
        assert!(close(DeadZone::from_percent(90.0).percent(), 40.0));
        assert!(close(DeadZone::from_percent(-5.0).percent(), 0.0));
        assert_eq!(DeadZone::from_percent(f32::NAN), DeadZone::default());
        assert!(close(
            MaxSpeed::from_percent_per_second(1.0).percent_per_second(),
            5.0
        ));
        assert!(close(
            MaxSpeed::from_percent_per_second(900.0).percent_per_second(),
            200.0
        ));
        assert_eq!(
            MaxSpeed::from_percent_per_second(f32::NAN),
            MaxSpeed::default()
        );
    }

    #[test]
    fn turn_speed_follows_deflection_and_setting() {
        let dead_zone = DeadZone::from_percent(0.0);
        let max = MaxSpeed::from_percent_per_second(80.0);

        assert!(close(
            turn_speed(Deflection::new(1.0), dead_zone, max).percent_per_second(),
            80.0
        ));
        assert!(close(
            turn_speed(Deflection::new(-0.5), dead_zone, max).percent_per_second(),
            -40.0
        ));
        assert_eq!(
            turn_speed(Deflection::REST, dead_zone, max),
            TurnSpeed::STOPPED
        );
    }

    #[test]
    fn turn_speed_as_share_of_the_setting() {
        let dead_zone = DeadZone::from_percent(0.0);
        let max = MaxSpeed::from_percent_per_second(80.0);

        let half_left = turn_speed(Deflection::new(-0.5), dead_zone, max);

        assert!(close(half_left.share_of(max), -0.5));
    }

    #[test]
    fn position_advances_and_stops_at_the_limit() {
        let speed = turn_speed(
            Deflection::new(1.0),
            DeadZone::from_percent(0.0),
            MaxSpeed::from_percent_per_second(100.0),
        );

        let half = AxisPosition::NEUTRAL.advance(speed, Duration::from_millis(500));
        let stop = half.advance(speed, Duration::from_secs(5));

        assert!(close(half.value(), 0.5));
        assert_eq!(stop.value(), 1.0);
    }

    #[test]
    fn sim_value_covers_the_full_range_and_reverses() {
        let speed = turn_speed(
            Deflection::new(1.0),
            DeadZone::from_percent(0.0),
            MaxSpeed::from_percent_per_second(100.0),
        );
        let right_stop = AxisPosition::NEUTRAL.advance(speed, Duration::from_secs(2));

        assert_eq!(
            AxisPosition::NEUTRAL.sim_value(false),
            SimAxisValue::NEUTRAL
        );
        assert_eq!(right_stop.sim_value(false).get(), 16383);
        assert_eq!(right_stop.sim_value(true).get(), -16383);
    }

    #[test]
    fn settings_numbers_convert_both_ways() {
        // Settings are stored as plain numbers through these two conversions.
        let dead_zone: f32 = DeadZone::from_percent(25.0).into();
        let speed: f32 = MaxSpeed::from_percent_per_second(120.0).into();

        assert!(close(dead_zone, 25.0));
        assert!(close(speed, 120.0));
        assert!(close(DeadZone::from(dead_zone).percent(), 25.0));
        assert!(close(MaxSpeed::from(speed).percent_per_second(), 120.0));
        // A stored number outside the range is brought back into it on loading.
        assert!(close(DeadZone::from(75.0).percent(), 40.0));
        assert!(close(MaxSpeed::from(0.0).percent_per_second(), 5.0));
    }

    #[test]
    fn default_settings_match_the_window_start_values() {
        let settings = Settings::default();

        assert!(close(settings.roll.max_speed.percent_per_second(), 50.0));
        assert!(close(settings.pitch.max_speed.percent_per_second(), 50.0));
        assert!(close(settings.dead_zone.percent(), 10.0));
        assert!(!settings.roll.reverse);
        assert!(!settings.pitch.reverse);
    }

    #[test]
    fn engine_holds_the_yoke_when_the_stick_rests() {
        let settings = Settings::default();
        let mut engine = YokeEngine::default();
        for _ in 0..50 {
            engine.step(stick(1.0, -1.0, false), &settings, TICK);
        }
        let held = engine.yoke();

        for _ in 0..500 {
            engine.step(Stick::REST, &settings, TICK);
        }

        assert_eq!(engine.yoke(), held);
        assert!(held.roll().value() > 0.0);
        assert!(held.pitch().value() < 0.0);
    }

    #[test]
    fn engine_turns_at_the_set_speed() {
        let settings = Settings::plain(50.0);
        let mut engine = YokeEngine::default();

        for _ in 0..100 {
            engine.step(stick(1.0, 0.0, false), &settings, TICK);
        }

        assert!((engine.yoke().roll().value() - 0.5).abs() < 1e-3);
        assert_eq!(engine.yoke().pitch(), AxisPosition::NEUTRAL);
    }

    #[test]
    fn engine_centres_on_a_new_press_only() {
        let settings = Settings::default();
        let mut engine = YokeEngine::default();
        for _ in 0..50 {
            engine.step(stick(1.0, 1.0, false), &settings, TICK);
        }

        let pressed = engine.step(stick(0.0, 0.0, true), &settings, TICK);
        assert!(pressed.centred());
        assert_eq!(engine.yoke(), Yoke::NEUTRAL);

        // Still held, now with the stick pushed: the yoke moves away again.
        let held = engine.step(stick(1.0, 0.0, true), &settings, TICK);
        assert!(!held.centred());
        assert!(engine.yoke().roll().value() > 0.0);
    }

    #[test]
    fn engine_limits_the_time_of_one_step() {
        let settings = Settings::plain(100.0);
        let mut engine = YokeEngine::default();

        engine.step(stick(1.0, 0.0, false), &settings, Duration::from_secs(10));

        assert!(close(engine.yoke().roll().value(), MAX_STEP.as_secs_f32()));
    }
}
