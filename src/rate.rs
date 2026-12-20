//! The maths: stick deflection to turning speed to yoke position.
//!
//! Directions used everywhere in this program:
//! - roll: negative is left, positive is right
//! - pitch: negative is forward (push, nose down), positive is back (pull, nose up)

use std::time::Duration;

use serde::{Deserialize, Serialize};

use crate::levers::LeverSettings;
use crate::look::MouseLookSettings;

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
    /// so a speed that starts from nothing has no jump.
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

/// Turning speed of a yoke axis at the lightest push of the stick, right outside the
/// dead zone. At nothing, the start value, the speed starts from nothing. Stored in
/// settings as percent per second.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(from = "f32", into = "f32")]
pub struct MinSpeed(f32);

impl MinSpeed {
    /// The speed starts from nothing.
    pub const NONE: Self = Self(0.0);

    pub fn from_percent_per_second(percent: f32) -> Self {
        if percent.is_nan() {
            return Self::NONE;
        }
        Self(percent.clamp(0.0, MaxSpeed::MAX_PERCENT) / 100.0)
    }

    pub fn percent_per_second(self) -> f32 {
        self.0 * 100.0
    }
}

impl From<f32> for MinSpeed {
    fn from(percent: f32) -> Self {
        Self::from_percent_per_second(percent)
    }
}

impl From<MinSpeed> for f32 {
    fn from(speed: MinSpeed) -> Self {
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

    /// The speed that took an axis from `from` to `to` in `elapsed`. This is what the
    /// yoke really did, with the pull of the air and the stops included.
    pub fn between(from: AxisPosition, to: AxisPosition, elapsed: Duration) -> Self {
        let seconds = elapsed.as_secs_f32();
        if seconds <= 0.0 {
            return Self::STOPPED;
        }
        Self((to.0 - from.0) / seconds)
    }
}

/// The speed for a push of the stick. The yoke axes and the levers share it.
///
/// `push` is the deflection outside the dead zone, -1.0 to 1.0. At rest the speed is
/// nothing. The lightest push gives `low`, the full push `high`, and in between the
/// speed follows a straight line. A `low` above `high` counts as `high`. The result
/// has the sign of the push.
pub fn speed_for_push(push: f32, low: f32, high: f32) -> f32 {
    if push == 0.0 || push.is_nan() {
        return 0.0;
    }
    let low = low.min(high);
    push.signum() * (low + (high - low) * push.abs().min(1.0))
}

/// Turning speed for one axis: nothing inside the dead zone, the axis' speed at light
/// push right outside it, its speed at full stick at full stick, and a straight line
/// in between.
pub fn turn_speed(deflection: Deflection, dead_zone: DeadZone, axis: &AxisSettings) -> TurnSpeed {
    TurnSpeed(speed_for_push(
        dead_zone.apply(deflection).value(),
        axis.min_speed.0,
        axis.max_speed.0,
    ))
}

/// Indicated airspeed in knots, as read from the sim.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Airspeed(f32);

impl Airspeed {
    /// Far above anything the sim reports. Keeps a broken reading from doing harm.
    const MAX_KNOTS: f32 = 2000.0;

    pub fn from_knots(knots: f32) -> Self {
        if knots.is_nan() {
            return Self(0.0);
        }
        Self(knots.clamp(0.0, Self::MAX_KNOTS))
    }

    pub fn knots(self) -> f32 {
        self.0
    }
}

/// How fast the deflection of a yoke axis shrinks under the pull of the air: the share
/// of the remaining deflection lost per second. Zero means the yoke stays where it is.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ReturnRate(f32);

impl ReturnRate {
    pub const NONE: Self = Self(0.0);

    pub fn per_second(self) -> f32 {
        self.0
    }
}

/// How strongly the air pushes the yoke back to neutral. The setting is given at
/// 150 knots: 100 % per second means a fully deflected yoke starts back at 100 % per
/// second there. Stored in settings as percent per second. Zero switches the return off.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(from = "f32", into = "f32")]
pub struct ReturnStrength(f32);

impl ReturnStrength {
    pub const MAX_PERCENT: f32 = 300.0;
    pub const DEFAULT_PERCENT: f32 = 100.0;
    /// The airspeed the setting is given at.
    pub const REFERENCE_KNOTS: f32 = 150.0;

    pub fn from_percent_per_second(percent: f32) -> Self {
        if percent.is_nan() {
            return Self::default();
        }
        Self(percent.clamp(0.0, Self::MAX_PERCENT) / 100.0)
    }

    pub fn percent_per_second(self) -> f32 {
        self.0 * 100.0
    }

    /// The return rate at `airspeed`. The load of the air on the control surfaces grows
    /// with the square of the airspeed, and so does the pull on the yoke: none standing
    /// still, four times as much at twice the speed.
    pub fn rate_at(self, airspeed: Airspeed) -> ReturnRate {
        let ratio = airspeed.knots() / Self::REFERENCE_KNOTS;
        ReturnRate(self.0 * ratio * ratio)
    }
}

impl Default for ReturnStrength {
    fn default() -> Self {
        Self::from_percent_per_second(Self::DEFAULT_PERCENT)
    }
}

impl From<f32> for ReturnStrength {
    fn from(percent: f32) -> Self {
        Self::from_percent_per_second(percent)
    }
}

impl From<ReturnStrength> for f32 {
    fn from(strength: ReturnStrength) -> Self {
        strength.percent_per_second()
    }
}

/// Strength of the controller rumble, off to full. Stored in settings as percent.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(from = "f32", into = "f32")]
pub struct RumbleStrength(f32);

impl RumbleStrength {
    pub const OFF: Self = Self(0.0);
    pub const DEFAULT_PERCENT: f32 = 50.0;

    pub fn from_percent(percent: f32) -> Self {
        if percent.is_nan() {
            return Self::default();
        }
        Self(percent.clamp(0.0, 100.0) / 100.0)
    }

    pub fn percent(self) -> f32 {
        self.0 * 100.0
    }

    /// The value for the controller's motors, 0 to 255.
    pub fn motor_value(self) -> u8 {
        // The strength is within 0.0..=1.0, so the product fits a u8.
        (self.0 * f32::from(u8::MAX)).round() as u8
    }
}

impl Default for RumbleStrength {
    fn default() -> Self {
        Self::from_percent(Self::DEFAULT_PERCENT)
    }
}

impl From<f32> for RumbleStrength {
    fn from(percent: f32) -> Self {
        Self::from_percent(percent)
    }
}

impl From<RumbleStrength> for f32 {
    fn from(strength: RumbleStrength) -> Self {
        strength.percent()
    }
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

    /// The position after `elapsed`, limited to the stops. The stick turns the axis at
    /// `speed` while the air pulls it back toward neutral at `back` times its
    /// deflection: `position' = speed - back x position`. This is solved exactly for
    /// the whole time, so it is right for any step length and never overshoots.
    /// Holding the stick, the two balance at `position = speed / back`.
    #[must_use]
    pub fn advance(self, speed: TurnSpeed, back: ReturnRate, elapsed: Duration) -> Self {
        let seconds = elapsed.as_secs_f32();
        let rate = back.0;
        // The share of the deflection that is left after `seconds`.
        let kept = (-rate * seconds).exp();
        // How long the stick speed counts for. Without return that is all of `seconds`.
        let reach = if rate > 0.0 {
            -(-rate * seconds).exp_m1() / rate
        } else {
            seconds
        };
        Self((self.0 * kept + speed.0 * reach).clamp(-1.0, 1.0))
    }

    /// The value for the sim. The sim's two axis inputs count the other way round
    /// than the positions in this program: a positive value turns the yoke left or
    /// pushes it forward. The documentation does not say so; it was found in flight.
    /// So the value is sent with its sign flipped, and as it is when `reverse` is set.
    pub fn sim_value(self, reverse: bool) -> SimAxisValue {
        // The position is within -1.0..=1.0, so the product fits an i32.
        let value = (self.0 * SimAxisValue::FULL as f32).round() as i32;
        SimAxisValue(if reverse { value } else { -value })
    }
}

/// Settings of one yoke axis. All fields are plain validated values, so they are public.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct AxisSettings {
    /// Turning speed at the lightest push of the stick. Starts at nothing.
    pub min_speed: MinSpeed,
    /// Turning speed at full stick.
    pub max_speed: MaxSpeed,
    /// Send the mirrored value to the sim.
    pub reverse: bool,
}

/// Everything the user can set in the window. A settings file that lacks a field,
/// such as one written by an older version, gets that field's start value.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Settings {
    pub roll: AxisSettings,
    pub pitch: AxisSettings,
    /// One dead zone for both stick axes.
    pub dead_zone: DeadZone,
    /// How strongly the air pushes the yoke back to neutral, for both axes.
    pub return_strength: ReturnStrength,
    /// Ignore the stick while the autopilot is on.
    pub autopilot_stand_aside: bool,
    /// Rumble of the controller at the stall warning.
    pub stall_rumble: RumbleStrength,
    /// The camera that follows the mouse.
    pub mouse_look: MouseLookSettings,
    /// The power and propeller levers on the right stick.
    pub levers: LeverSettings,
    /// Which layout of the settings this is. A file without it comes from a version
    /// before 0.3.1 and counts as layout 0. See [`Settings::brought_up_to_date`].
    #[serde(default)]
    pub layout: u32,
}

impl Settings {
    /// The layout this version writes. Layout 1 came with 0.3.1, when the built-in
    /// direction of roll and pitch was turned round.
    pub const LAYOUT: u32 = 1;

    /// Settings read from a file, changed so that they mean in this version what they
    /// meant in the version that wrote them.
    ///
    /// Before layout 1 the two yoke axes went to the sim the wrong way round, and
    /// Reverse had to be ticked for the right direction. Now the right direction is
    /// built in. Both flags are flipped once, so every axis keeps turning the way it
    /// did: a box that had to be ticked is now unticked.
    #[must_use]
    pub fn brought_up_to_date(mut self) -> Self {
        if self.layout < 1 {
            self.roll.reverse = !self.roll.reverse;
            self.pitch.reverse = !self.pitch.reverse;
        }
        self.layout = Self::LAYOUT;
        self
    }
}

impl Default for Settings {
    fn default() -> Self {
        Self {
            roll: AxisSettings::default(),
            pitch: AxisSettings::default(),
            dead_zone: DeadZone::default(),
            return_strength: ReturnStrength::default(),
            autopilot_stand_aside: true,
            stall_rumble: RumbleStrength::default(),
            mouse_look: MouseLookSettings::default(),
            levers: LeverSettings::default(),
            layout: Self::LAYOUT,
        }
    }
}

#[cfg(test)]
impl Settings {
    /// Settings for tests: no dead zone, the same speed on both axes, nothing reversed,
    /// no return. The rest as it starts.
    pub(crate) fn plain(speed_percent: f32) -> Self {
        let axis = AxisSettings {
            min_speed: MinSpeed::NONE,
            max_speed: MaxSpeed::from_percent_per_second(speed_percent),
            reverse: false,
        };
        Self {
            roll: axis,
            pitch: axis,
            dead_zone: DeadZone::from_percent(0.0),
            return_strength: ReturnStrength::from_percent_per_second(0.0),
            ..Self::default()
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
    /// The speed of both axes that took the yoke from `from` to `to` in `elapsed`.
    pub fn between(from: Yoke, to: Yoke, elapsed: Duration) -> Self {
        Self {
            roll: TurnSpeed::between(from.roll, to.roll, elapsed),
            pitch: TurnSpeed::between(from.pitch, to.pitch, elapsed),
        }
    }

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
    /// How fast the yoke really moved in this step.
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

    /// Holds the yoke at neutral and leaves the stick out, as while the autopilot
    /// flies. The press is still followed, so one held through this time is not taken
    /// for a new press afterwards.
    pub fn stand_aside(&mut self, stick: Stick) {
        self.was_pressed = stick.pressed();
        self.centre();
    }

    /// One step: a new stick press centres the yoke, then for `elapsed` (at most
    /// [`MAX_STEP`]) the stick turns it and the air pulls it back. Holding the press
    /// does not keep it centred. Without an airspeed there is no pull.
    pub fn step(
        &mut self,
        stick: Stick,
        settings: &Settings,
        airspeed: Option<Airspeed>,
        elapsed: Duration,
    ) -> Step {
        let centred = stick.pressed() && !self.was_pressed;
        self.was_pressed = stick.pressed();
        if centred {
            self.centre();
        }

        let elapsed = elapsed.min(MAX_STEP);
        let back = match airspeed {
            Some(airspeed) => settings.return_strength.rate_at(airspeed),
            None => ReturnRate::NONE,
        };
        let before = self.yoke;
        self.yoke = Yoke {
            roll: before.roll.advance(
                turn_speed(stick.x(), settings.dead_zone, &settings.roll),
                back,
                elapsed,
            ),
            pitch: before.pitch.advance(
                turn_speed(stick.y(), settings.dead_zone, &settings.pitch),
                back,
                elapsed,
            ),
        };
        Step {
            turn: Turn::between(before, self.yoke, elapsed),
            centred,
        }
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

    /// One yoke axis with this speed at full stick and none at the lightest push.
    fn axis(max_percent: f32) -> AxisSettings {
        axis_between(0.0, max_percent)
    }

    /// One yoke axis with both of its speeds set.
    fn axis_between(min_percent: f32, max_percent: f32) -> AxisSettings {
        AxisSettings {
            min_speed: MinSpeed::from_percent_per_second(min_percent),
            max_speed: MaxSpeed::from_percent_per_second(max_percent),
            reverse: false,
        }
    }

    #[test]
    fn turn_speed_follows_deflection_and_setting() {
        let dead_zone = DeadZone::from_percent(0.0);
        let axis = axis(80.0);

        assert!(close(
            turn_speed(Deflection::new(1.0), dead_zone, &axis).percent_per_second(),
            80.0
        ));
        assert!(close(
            turn_speed(Deflection::new(-0.5), dead_zone, &axis).percent_per_second(),
            -40.0
        ));
        assert_eq!(
            turn_speed(Deflection::REST, dead_zone, &axis),
            TurnSpeed::STOPPED
        );
    }

    #[test]
    fn turn_speed_as_share_of_the_setting() {
        let dead_zone = DeadZone::from_percent(0.0);
        let axis = axis(80.0);

        let half_left = turn_speed(Deflection::new(-0.5), dead_zone, &axis);

        assert!(close(half_left.share_of(axis.max_speed), -0.5));
    }

    #[test]
    fn the_speed_for_a_push_runs_in_a_straight_line_between_the_two_speeds() {
        assert_eq!(speed_for_push(0.0, 0.1, 0.4), 0.0);
        assert!(close(speed_for_push(0.001, 0.1, 0.4), 0.1003));
        assert!(close(speed_for_push(0.25, 0.1, 0.4), 0.175));
        assert!(close(speed_for_push(0.5, 0.1, 0.4), 0.25));
        assert!(close(speed_for_push(1.0, 0.1, 0.4), 0.4));
        assert!(close(speed_for_push(-0.5, 0.1, 0.4), -0.25));
        assert!(close(speed_for_push(-1.0, 0.1, 0.4), -0.4));
    }

    #[test]
    fn the_speed_for_a_push_takes_the_odd_cases() {
        // A low speed above the high one counts as the high one.
        assert!(close(speed_for_push(0.001, 0.6, 0.4), 0.4));
        // A push beyond full counts as full.
        assert!(close(speed_for_push(3.0, 0.1, 0.4), 0.4));
        // Something that is not a number counts as rest.
        assert_eq!(speed_for_push(f32::NAN, 0.1, 0.4), 0.0);
    }

    #[test]
    fn the_speed_at_light_push_is_limited_to_its_range() {
        assert_eq!(MinSpeed::default(), MinSpeed::NONE);
        assert_eq!(MinSpeed::from_percent_per_second(-5.0), MinSpeed::NONE);
        assert_eq!(MinSpeed::from_percent_per_second(f32::NAN), MinSpeed::NONE);
        assert!(close(
            MinSpeed::from_percent_per_second(900.0).percent_per_second(),
            200.0
        ));
        // Stored as a plain number through these two conversions.
        let stored: f32 = MinSpeed::from_percent_per_second(12.0).into();
        assert!(close(stored, 12.0));
        assert!(close(MinSpeed::from(stored).percent_per_second(), 12.0));
    }

    #[test]
    fn with_a_speed_at_light_push_an_axis_starts_at_it_right_outside_the_dead_zone() {
        let dead_zone = DeadZone::from_percent(10.0);
        let axis = axis_between(20.0, 80.0);

        let inside = turn_speed(Deflection::new(0.09), dead_zone, &axis);
        let just_outside = turn_speed(Deflection::new(0.101), dead_zone, &axis);
        // Half way between the edge of the dead zone and full stick.
        let half_way = turn_speed(Deflection::new(0.55), dead_zone, &axis);
        let full_back = turn_speed(Deflection::new(-1.0), dead_zone, &axis);

        assert_eq!(inside, TurnSpeed::STOPPED);
        assert!(just_outside.percent_per_second() > 20.0);
        assert!(just_outside.percent_per_second() < 20.2);
        assert!((half_way.percent_per_second() - 50.0).abs() < 1e-3);
        assert!(close(full_back.percent_per_second(), -80.0));
    }

    #[test]
    fn without_a_speed_at_light_push_an_axis_starts_from_nothing_as_before() {
        let dead_zone = DeadZone::from_percent(10.0);

        let just_outside = turn_speed(Deflection::new(0.101), dead_zone, &axis(80.0));

        assert!(just_outside.percent_per_second() > 0.0);
        assert!(just_outside.percent_per_second() < 0.2);
    }

    #[test]
    fn each_axis_has_its_own_speed_at_light_push() {
        let mut settings = Settings::plain(50.0);
        settings.dead_zone = DeadZone::from_percent(10.0);
        settings.roll.min_speed = MinSpeed::from_percent_per_second(20.0);
        let mut engine = YokeEngine::default();

        // One second with the stick just outside the dead zone on both axes.
        for _ in 0..100 {
            engine.step(stick(0.11, 0.11, false), &settings, None, TICK);
        }

        let yoke = engine.yoke();
        assert!(yoke.roll().percent() > 20.0 && yoke.roll().percent() < 21.0);
        assert!(yoke.pitch().percent().abs() < 1.0);
    }

    #[test]
    fn position_advances_and_stops_at_the_limit() {
        let speed = turn_speed(
            Deflection::new(1.0),
            DeadZone::from_percent(0.0),
            &axis(100.0),
        );

        let half =
            AxisPosition::NEUTRAL.advance(speed, ReturnRate::NONE, Duration::from_millis(500));
        let stop = half.advance(speed, ReturnRate::NONE, Duration::from_secs(5));

        assert!(close(half.value(), 0.5));
        assert_eq!(stop.value(), 1.0);
    }

    #[test]
    fn sim_value_covers_the_full_range_and_reverses() {
        let speed = turn_speed(
            Deflection::new(1.0),
            DeadZone::from_percent(0.0),
            &axis(100.0),
        );
        let right_stop =
            AxisPosition::NEUTRAL.advance(speed, ReturnRate::NONE, Duration::from_secs(2));

        assert_eq!(
            AxisPosition::NEUTRAL.sim_value(false),
            SimAxisValue::NEUTRAL
        );
        // The sim counts the other way round: right is negative there.
        assert_eq!(right_stop.sim_value(false).get(), -16383);
        assert_eq!(right_stop.sim_value(true).get(), 16383);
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
        assert_eq!(settings.roll.min_speed, MinSpeed::NONE);
        assert_eq!(settings.pitch.min_speed, MinSpeed::NONE);
        assert!(close(settings.dead_zone.percent(), 10.0));
        assert!(!settings.roll.reverse);
        assert!(!settings.pitch.reverse);
        assert!(close(settings.return_strength.percent_per_second(), 100.0));
        assert!(settings.autopilot_stand_aside);
        assert!(close(settings.stall_rumble.percent(), 50.0));
    }

    #[test]
    fn engine_holds_the_yoke_when_the_stick_rests() {
        let settings = Settings::default();
        let mut engine = YokeEngine::default();
        for _ in 0..50 {
            engine.step(stick(1.0, -1.0, false), &settings, None, TICK);
        }
        let held = engine.yoke();

        for _ in 0..500 {
            engine.step(Stick::REST, &settings, None, TICK);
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
            engine.step(stick(1.0, 0.0, false), &settings, None, TICK);
        }

        assert!((engine.yoke().roll().value() - 0.5).abs() < 1e-3);
        assert_eq!(engine.yoke().pitch(), AxisPosition::NEUTRAL);
    }

    #[test]
    fn engine_centres_on_a_new_press_only() {
        let settings = Settings::default();
        let mut engine = YokeEngine::default();
        for _ in 0..50 {
            engine.step(stick(1.0, 1.0, false), &settings, None, TICK);
        }

        let pressed = engine.step(stick(0.0, 0.0, true), &settings, None, TICK);
        assert!(pressed.centred());
        assert_eq!(engine.yoke(), Yoke::NEUTRAL);

        // Still held, now with the stick pushed: the yoke moves away again.
        let held = engine.step(stick(1.0, 0.0, true), &settings, None, TICK);
        assert!(!held.centred());
        assert!(engine.yoke().roll().value() > 0.0);
    }

    #[test]
    fn engine_limits_the_time_of_one_step() {
        let settings = Settings::plain(100.0);
        let mut engine = YokeEngine::default();

        engine.step(
            stick(1.0, 0.0, false),
            &settings,
            None,
            Duration::from_secs(10),
        );

        assert!(close(engine.yoke().roll().value(), MAX_STEP.as_secs_f32()));
    }

    /// A position, reached by turning at full speed from neutral.
    fn position(value: f32) -> AxisPosition {
        let full = turn_speed(
            Deflection::new(1.0),
            DeadZone::from_percent(0.0),
            &axis(100.0),
        );
        AxisPosition::NEUTRAL.advance(full, ReturnRate::NONE, Duration::from_secs_f32(value))
    }

    fn knots(value: f32) -> Option<Airspeed> {
        Some(Airspeed::from_knots(value))
    }

    #[test]
    fn airspeed_is_never_negative_or_nan() {
        assert_eq!(Airspeed::from_knots(-20.0).knots(), 0.0);
        assert_eq!(Airspeed::from_knots(f32::NAN).knots(), 0.0);
        assert_eq!(Airspeed::from_knots(142.0).knots(), 142.0);
        assert_eq!(Airspeed::from_knots(1.0e9).knots(), 2000.0);
    }

    #[test]
    fn return_grows_with_the_square_of_the_airspeed() {
        let strength = ReturnStrength::from_percent_per_second(100.0);

        assert!(close(
            strength.rate_at(Airspeed::from_knots(150.0)).per_second(),
            1.0
        ));
        assert!(close(
            strength.rate_at(Airspeed::from_knots(300.0)).per_second(),
            4.0
        ));
        assert!(close(
            strength.rate_at(Airspeed::from_knots(75.0)).per_second(),
            0.25
        ));
        assert_eq!(
            strength.rate_at(Airspeed::from_knots(0.0)),
            ReturnRate::NONE
        );
    }

    #[test]
    fn return_strength_of_zero_gives_no_return_at_any_airspeed() {
        let off = ReturnStrength::from_percent_per_second(0.0);

        assert_eq!(off.rate_at(Airspeed::from_knots(250.0)), ReturnRate::NONE);
    }

    #[test]
    fn a_free_yoke_comes_half_way_back_in_the_half_time() {
        let back =
            ReturnStrength::from_percent_per_second(100.0).rate_at(Airspeed::from_knots(150.0));
        let half_time = Duration::from_secs_f32(std::f32::consts::LN_2);

        let in_one_step = position(0.8).advance(TurnSpeed::STOPPED, back, half_time);
        let mut in_small_steps = position(0.8);
        for _ in 0..100 {
            in_small_steps = in_small_steps.advance(TurnSpeed::STOPPED, back, half_time / 100);
        }

        assert!(close(in_one_step.value(), 0.4));
        assert!((in_small_steps.value() - 0.4).abs() < 1e-3);
    }

    #[test]
    fn a_free_yoke_returns_from_either_side_and_never_overshoots() {
        let back =
            ReturnStrength::from_percent_per_second(300.0).rate_at(Airspeed::from_knots(400.0));

        let from_right = position(1.0).advance(TurnSpeed::STOPPED, back, Duration::from_secs(60));
        let short = position(0.5).advance(TurnSpeed::STOPPED, back, Duration::from_millis(10));

        assert!(from_right.value() >= 0.0);
        assert!(from_right.value() < 1e-6);
        assert!(short.value() > 0.0);
        assert!(short.value() < 0.5);
    }

    #[test]
    fn a_held_stick_and_the_air_balance() {
        let speed = turn_speed(
            Deflection::new(1.0),
            DeadZone::from_percent(0.0),
            &axis(50.0),
        );
        let back =
            ReturnStrength::from_percent_per_second(200.0).rate_at(Airspeed::from_knots(150.0));

        let mut held = AxisPosition::NEUTRAL;
        for _ in 0..1000 {
            held = held.advance(speed, back, TICK);
        }

        // 50 % per second against a pull of 2 per second: balance at 25 %.
        assert!((held.value() - 0.25).abs() < 1e-3);
    }

    #[test]
    fn a_balance_beyond_the_stop_ends_at_the_stop() {
        let speed = turn_speed(
            Deflection::new(-1.0),
            DeadZone::from_percent(0.0),
            &axis(50.0),
        );
        let back =
            ReturnStrength::from_percent_per_second(20.0).rate_at(Airspeed::from_knots(150.0));

        let mut held = AxisPosition::NEUTRAL;
        for _ in 0..2000 {
            held = held.advance(speed, back, TICK);
        }

        assert_eq!(held.value(), -1.0);
    }

    #[test]
    fn real_speed_is_the_way_covered_over_the_time() {
        let speed = TurnSpeed::between(position(0.2), position(0.5), Duration::from_millis(600));

        assert!(close(speed.percent_per_second(), 50.0));
        assert_eq!(
            TurnSpeed::between(position(0.2), position(0.5), Duration::ZERO),
            TurnSpeed::STOPPED
        );
    }

    #[test]
    fn engine_without_airspeed_does_not_return() {
        let settings = Settings::default();
        let mut engine = YokeEngine::default();
        for _ in 0..50 {
            engine.step(stick(1.0, 0.0, false), &settings, None, TICK);
        }
        let held = engine.yoke();

        for _ in 0..500 {
            engine.step(Stick::REST, &settings, None, TICK);
        }

        assert_eq!(engine.yoke(), held);
    }

    #[test]
    fn engine_with_return_switched_off_behaves_as_before_at_any_airspeed() {
        let settings = Settings::plain(50.0);
        let mut with_airspeed = YokeEngine::default();
        let mut without = YokeEngine::default();

        for _ in 0..100 {
            with_airspeed.step(stick(1.0, -0.5, false), &settings, knots(220.0), TICK);
            without.step(stick(1.0, -0.5, false), &settings, None, TICK);
        }
        for _ in 0..100 {
            with_airspeed.step(Stick::REST, &settings, knots(220.0), TICK);
            without.step(Stick::REST, &settings, None, TICK);
        }

        assert_eq!(with_airspeed.yoke(), without.yoke());
        assert!(with_airspeed.yoke().roll().value() > 0.4);
    }

    #[test]
    fn engine_returns_faster_at_higher_airspeed_and_not_standing_still() {
        let settings = Settings::default();
        let mut deflected = YokeEngine::default();
        for _ in 0..100 {
            deflected.step(stick(1.0, 1.0, false), &settings, None, TICK);
        }
        let start = deflected.yoke().roll().value();
        let (mut standing, mut slow, mut fast) = (deflected, deflected, deflected);

        for _ in 0..50 {
            standing.step(Stick::REST, &settings, knots(0.0), TICK);
            slow.step(Stick::REST, &settings, knots(90.0), TICK);
            fast.step(Stick::REST, &settings, knots(200.0), TICK);
        }

        assert_eq!(standing.yoke().roll().value(), start);
        assert!(slow.yoke().roll().value() < start);
        assert!(fast.yoke().roll().value() < slow.yoke().roll().value());
        assert!(fast.yoke().roll().value() > 0.0);
        assert_eq!(fast.yoke().roll(), fast.yoke().pitch());
    }

    #[test]
    fn engine_reports_the_real_speed_of_the_yoke() {
        let settings = Settings::default();
        let mut engine = YokeEngine::default();
        for _ in 0..100 {
            engine.step(stick(1.0, 0.0, false), &settings, None, TICK);
        }

        let returning = engine.step(Stick::REST, &settings, knots(150.0), TICK);
        let mut resting = YokeEngine::default();
        let at_rest = resting.step(Stick::REST, &settings, knots(150.0), TICK);

        assert!(returning.turn().roll().percent_per_second() < 0.0);
        assert_eq!(returning.turn().pitch(), TurnSpeed::STOPPED);
        assert_eq!(at_rest.turn(), Turn::default());
    }

    #[test]
    fn standing_aside_centres_the_yoke_and_follows_the_press() {
        let settings = Settings::default();
        let mut engine = YokeEngine::default();
        for _ in 0..50 {
            engine.step(stick(1.0, 1.0, false), &settings, None, TICK);
        }

        engine.stand_aside(stick(1.0, 0.0, true));
        assert_eq!(engine.yoke(), Yoke::NEUTRAL);

        // The press was held all along, so it is not a new one now.
        let after = engine.step(stick(0.0, 0.0, true), &settings, None, TICK);
        assert!(!after.centred());
    }

    #[test]
    fn rumble_strength_maps_to_the_motor_range() {
        assert_eq!(RumbleStrength::OFF.motor_value(), 0);
        assert_eq!(RumbleStrength::from_percent(0.0), RumbleStrength::OFF);
        assert_eq!(RumbleStrength::from_percent(100.0).motor_value(), 255);
        assert_eq!(RumbleStrength::from_percent(50.0).motor_value(), 128);
        assert_eq!(RumbleStrength::from_percent(400.0).motor_value(), 255);
        assert_eq!(RumbleStrength::from_percent(-3.0).motor_value(), 0);
        assert_eq!(
            RumbleStrength::from_percent(f32::NAN),
            RumbleStrength::default()
        );
    }

    #[test]
    fn a_settings_file_of_the_first_version_gets_the_new_start_values() {
        // What version 0.1 stored: it knew nothing of the return, the autopilot or the rumble.
        let stored = "(roll:(max_speed:80.0,reverse:true),pitch:(max_speed:50.0,reverse:false),dead_zone:15.0)";

        let settings: Settings = ron::from_str(stored).expect("a 0.1 settings file must load");

        assert!(close(settings.roll.max_speed.percent_per_second(), 80.0));
        assert!(settings.roll.reverse);
        assert!(close(settings.dead_zone.percent(), 15.0));
        assert_eq!(settings.return_strength, ReturnStrength::default());
        assert!(settings.autopilot_stand_aside);
        assert_eq!(settings.stall_rumble, RumbleStrength::default());
        assert_eq!(settings.mouse_look, MouseLookSettings::default());
    }

    #[test]
    fn a_settings_file_of_the_second_version_gets_the_mouse_part_switched_off() {
        // What version 0.2 stored: it knew nothing of the camera that follows the mouse.
        let stored = "(roll:(max_speed:50.0,reverse:false),pitch:(max_speed:60.0,reverse:true),\
            dead_zone:8.0,return_strength:150.0,autopilot_stand_aside:false,stall_rumble:70.0)";

        let settings: Settings = ron::from_str(stored).expect("a 0.2 settings file must load");

        assert!(close(settings.pitch.max_speed.percent_per_second(), 60.0));
        assert!(close(settings.return_strength.percent_per_second(), 150.0));
        assert!(!settings.autopilot_stand_aside);
        assert!(!settings.mouse_look.enabled);
        assert_eq!(settings.mouse_look, MouseLookSettings::default());
        // No layout number in the file: it counts as the old layout.
        assert_eq!(settings.layout, 0);
        // And it knew nothing of the levers: that part is off.
        assert_eq!(settings.levers, LeverSettings::default());
        assert!(!settings.levers.enabled);
    }

    #[test]
    fn a_settings_file_of_the_third_version_gets_the_lever_part_switched_off() {
        // What 0.3.1 stored.
        let stored = "(roll:(max_speed:50.0,reverse:false),pitch:(max_speed:50.0,reverse:false),\
            dead_zone:10.0,return_strength:100.0,autopilot_stand_aside:true,stall_rumble:50.0,\
            mouse_look:(enabled:false,sensitivity:100.0,reverse_horizontal:false,\
            reverse_vertical:false),layout:1)";

        let settings: Settings = ron::from_str(stored).expect("a 0.3 settings file must load");

        assert_eq!(settings.layout, Settings::LAYOUT);
        assert!(!settings.levers.enabled);
        assert!(close(settings.levers.high_speed.percent_per_second(), 40.0));
        assert_eq!(settings.brought_up_to_date(), settings);
    }

    #[test]
    fn settings_from_before_the_speed_at_light_push_load_with_none() {
        // What 0.5.0 stored for the two axes.
        let stored = "(roll:(max_speed:80.0,reverse:true),pitch:(max_speed:60.0,reverse:false),\
                      dead_zone:15.0,layout:1)";

        let settings: Settings = ron::from_str(stored).expect("a 0.5.0 settings file must load");

        assert_eq!(settings.roll.min_speed, MinSpeed::NONE);
        assert_eq!(settings.pitch.min_speed, MinSpeed::NONE);
        assert!(close(settings.roll.max_speed.percent_per_second(), 80.0));
        assert!(close(settings.pitch.max_speed.percent_per_second(), 60.0));
        assert!(settings.roll.reverse);
    }

    #[test]
    fn the_speeds_at_light_push_survive_being_stored_and_loaded() {
        let mut settings = Settings::default();
        settings.roll.min_speed = MinSpeed::from_percent_per_second(12.0);
        settings.pitch.min_speed = MinSpeed::from_percent_per_second(7.0);

        let stored = ron::ser::to_string(&settings).expect("settings must be storable");
        let loaded: Settings = ron::from_str(&stored).expect("stored settings must load");

        assert!(close(loaded.roll.min_speed.percent_per_second(), 12.0));
        assert!(close(loaded.pitch.min_speed.percent_per_second(), 7.0));
    }

    #[test]
    fn the_single_lever_speed_of_0_4_0_becomes_the_speed_at_full_stick() {
        // What 0.4.0 stored for the levers: one speed, called `speed`.
        let stored = "(dead_zone:10.0,levers:(enabled:true,speed:65.0),layout:1)";

        let settings: Settings = ron::from_str(stored).expect("a 0.4.0 settings file must load");

        assert!(settings.levers.enabled);
        assert!(close(settings.levers.high_speed.percent_per_second(), 65.0));
        // The speed at the lightest push is new and starts from nothing, as before.
        assert!(close(settings.levers.low_speed.percent_per_second(), 0.0));
    }

    #[test]
    fn both_lever_speeds_survive_being_stored_and_loaded() {
        let mut settings = Settings::default();
        settings.levers.enabled = true;
        settings.levers.low_speed = crate::levers::LeverSpeed::from_percent_per_second(8.0);
        settings.levers.high_speed = crate::levers::LeverSpeed::from_percent_per_second(55.0);

        let stored = ron::ser::to_string(&settings).expect("settings must be storable");
        let loaded: Settings = ron::from_str(&stored).expect("stored settings must load");

        assert_eq!(loaded.levers, settings.levers);
    }

    #[test]
    fn old_settings_keep_their_direction_when_the_built_in_one_is_turned_round() {
        // Stored by 0.2 with Reverse ticked on both axes, as the right direction needed.
        let stored = "(roll:(max_speed:50.0,reverse:true),pitch:(max_speed:50.0,reverse:true),\
            dead_zone:10.0,return_strength:100.0,autopilot_stand_aside:true,stall_rumble:50.0)";
        let old: Settings = ron::from_str(stored).expect("a 0.2 settings file must load");
        let right_and_back = Yoke {
            roll: AxisPosition(0.5),
            pitch: AxisPosition(0.25),
        };

        let now = old.brought_up_to_date();

        // The boxes are unticked now, and the sim gets what it got before: before,
        // "reversed" meant the position with its sign flipped.
        assert!(!now.roll.reverse);
        assert!(!now.pitch.reverse);
        assert_eq!(now.layout, Settings::LAYOUT);
        let sent = right_and_back.sim_axes(&now);
        assert_eq!(sent.ailerons().get(), -8192);
        assert_eq!(sent.elevator().get(), -4096);
    }

    #[test]
    fn old_settings_with_one_box_ticked_keep_both_axes_as_they_were() {
        let stored = "(roll:(max_speed:50.0,reverse:true),pitch:(max_speed:50.0,reverse:false),\
            dead_zone:10.0)";
        let old: Settings = ron::from_str(stored).expect("a 0.1 settings file must load");

        let now = old.brought_up_to_date();

        assert!(!now.roll.reverse);
        assert!(now.pitch.reverse);
    }

    #[test]
    fn settings_of_this_version_are_left_as_they_are() {
        let mut settings = Settings::default();
        settings.roll.reverse = true;
        let stored = ron::ser::to_string(&settings).expect("settings must be storable");

        let loaded: Settings = ron::from_str(&stored).expect("stored settings must load");
        let now = loaded.brought_up_to_date();

        assert_eq!(loaded.layout, Settings::LAYOUT);
        assert_eq!(now, settings);
        // Bringing up to date twice changes nothing more.
        assert_eq!(now.brought_up_to_date(), settings);
    }

    #[test]
    fn untouched_start_settings_send_the_right_direction() {
        let settings = Settings::default();
        let right_and_forward = Yoke {
            roll: AxisPosition(1.0),
            pitch: AxisPosition(-1.0),
        };

        let sent = right_and_forward.sim_axes(&settings);

        // Found in flight: for the sim, right is negative and forward is positive.
        assert!(!settings.roll.reverse && !settings.pitch.reverse);
        assert_eq!(sent.ailerons().get(), -16383);
        assert_eq!(sent.elevator().get(), 16383);
    }

    #[test]
    fn settings_survive_being_stored_and_loaded() {
        let mut settings = Settings::plain(120.0);
        settings.pitch.reverse = true;
        settings.return_strength = ReturnStrength::from_percent_per_second(250.0);
        settings.autopilot_stand_aside = false;
        settings.stall_rumble = RumbleStrength::from_percent(80.0);
        settings.mouse_look.enabled = true;
        settings.mouse_look.sensitivity = crate::look::Sensitivity::from_percent(180.0);
        settings.mouse_look.reverse_vertical = true;

        let stored = ron::ser::to_string(&settings).expect("settings must be storable");
        let loaded: Settings = ron::from_str(&stored).expect("stored settings must load");
        assert_eq!(loaded.mouse_look, settings.mouse_look);

        assert!(close(loaded.roll.max_speed.percent_per_second(), 120.0));
        assert!(loaded.pitch.reverse);
        assert!(close(loaded.return_strength.percent_per_second(), 250.0));
        assert!(!loaded.autopilot_stand_aside);
        assert!(close(loaded.stall_rumble.percent(), 80.0));
        assert!(close(loaded.dead_zone.percent(), 0.0));
    }
}
