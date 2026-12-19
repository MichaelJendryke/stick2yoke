//! The camera that follows the mouse. Experimental.
//!
//! The cursor is held at the centre of the sim's window and can always click. Moving
//! the mouse turns the camera at the pilot's eye point by exactly as much as it takes
//! to bring what the cursor moved to into the middle.
//!
//! This rests on the sim's camera interface for add-ons, which its makers mark as
//! beta. The part is off until its box is ticked and the mouse wheel is clicked in
//! the sim's window, and it never touches the yoke part.
//!
//! Directions here: `right` is degrees to the right of straight ahead, `up` is degrees
//! above it, both relative to the aircraft.

use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};

use crate::control::Simulator;
use crate::mouse::{Pointer, SimWindow};

/// Size of the block of camera settings the sim takes (`SIMCONNECT_DATA_CAMERA`).
pub const CAMERA_BLOCK_SIZE: usize = 84;
/// Which parts of the block count: position, look-at point and field of view
/// (`SIMCONNECT_CAMERA_DATA_MASK`: 1, 4 and 8).
pub const CAMERA_BLOCK_PARTS: u32 = 0x01 | 0x04 | 0x08;

// Where the members sit in the block. It is packed: no gaps between members.
const POSITION_AT: usize = 0;
const POSITION_REFERENCE_AT: usize = 24;
const LOOK_AT_AT: usize = 32;
const LOOK_AT_REFERENCE_AT: usize = 68;
const FIELD_OF_VIEW_AT: usize = 76;
/// `SIMCONNECT_POSITION_REFERENTIAL_EYEPOINT`: measured from the pilot's eye point.
const REFERENCE_EYE_POINT: u32 = 3;
/// How far ahead the look-at point is put, in metres. Only its direction matters.
const LOOK_AT_DISTANCE: f64 = 10.0;

/// How long the sim may take to hand the camera over.
const HANDOVER_LIMIT: Duration = Duration::from_secs(3);
/// How long to wait for the sim to say where its own camera sits.
const SEAT_WAIT: Duration = Duration::from_millis(500);

/// How much the camera turns for a mouse movement. 100 % brings what was under the
/// cursor exactly to the middle. Stored in settings as percent.
#[derive(Debug, Clone, Copy, PartialEq, Serialize, Deserialize)]
#[serde(from = "f32", into = "f32")]
pub struct Sensitivity(f32);

impl Sensitivity {
    pub const MIN_PERCENT: f32 = 25.0;
    pub const MAX_PERCENT: f32 = 300.0;
    pub const DEFAULT_PERCENT: f32 = 100.0;

    pub fn from_percent(percent: f32) -> Self {
        if percent.is_nan() {
            return Self::default();
        }
        Self(percent.clamp(Self::MIN_PERCENT, Self::MAX_PERCENT) / 100.0)
    }

    pub fn percent(self) -> f32 {
        self.0 * 100.0
    }
}

impl Default for Sensitivity {
    fn default() -> Self {
        Self::from_percent(Self::DEFAULT_PERCENT)
    }
}

impl From<f32> for Sensitivity {
    fn from(percent: f32) -> Self {
        Self::from_percent(percent)
    }
}

impl From<Sensitivity> for f32 {
    fn from(sensitivity: Sensitivity) -> Self {
        sensitivity.percent()
    }
}

/// Settings of the mouse part. All fields are plain validated values, so they are public.
#[derive(Debug, Clone, Copy, PartialEq, Default, Serialize, Deserialize)]
#[serde(default)]
pub struct MouseLookSettings {
    /// The camera may follow the mouse. Starts off.
    pub enabled: bool,
    pub sensitivity: Sensitivity,
    /// Turn the other way for left and right.
    pub reverse_horizontal: bool,
    /// Turn the other way for up and down.
    pub reverse_vertical: bool,
}

/// How far the cursor is from the centre of the window, in pixels, as on the screen:
/// to the right and downwards.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CursorOffset {
    right: f64,
    down: f64,
}

impl CursorOffset {
    pub fn new(right: f64, down: f64) -> Self {
        Self { right, down }
    }

    pub fn between(centre: (i32, i32), cursor: (i32, i32)) -> Self {
        Self {
            right: f64::from(cursor.0) - f64::from(centre.0),
            down: f64::from(cursor.1) - f64::from(centre.1),
        }
    }

    pub fn is_zero(self) -> bool {
        self.right == 0.0 && self.down == 0.0
    }

    #[must_use]
    pub fn scaled(self, sensitivity: Sensitivity) -> Self {
        Self {
            right: self.right * f64::from(sensitivity.0),
            down: self.down * f64::from(sensitivity.0),
        }
    }
}

/// Turns pixels on the screen into angles: the distance, in pixels, at which the
/// window sits in front of the eye for its field of view.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Lens {
    distance: f64,
}

impl Lens {
    /// `field_of_view` in radians across the width of the window, `window_width` in
    /// pixels. `None` when either makes no sense.
    pub fn new(field_of_view: f64, window_width: i32) -> Option<Self> {
        let usable = field_of_view.is_finite()
            && field_of_view > 0.0
            && field_of_view < std::f64::consts::PI
            && window_width > 0;
        if !usable {
            return None;
        }
        Some(Self {
            distance: f64::from(window_width) / 2.0 / (field_of_view / 2.0).tan(),
        })
    }
}

/// Where the view points, relative to the aircraft.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct ViewDirection {
    right: f64,
    up: f64,
}

impl ViewDirection {
    pub const AHEAD: Self = Self {
        right: 0.0,
        up: 0.0,
    };
    /// The view stops this many degrees short of straight up and straight down.
    pub const UP_LIMIT: f64 = 85.0;

    pub fn new(right_degrees: f64, up_degrees: f64) -> Self {
        if right_degrees.is_nan() || up_degrees.is_nan() {
            return Self::AHEAD;
        }
        // Keep left/right within one full turn, -180 to 180.
        let right = (right_degrees + 180.0).rem_euclid(360.0) - 180.0;
        Self {
            right,
            up: up_degrees.clamp(-Self::UP_LIMIT, Self::UP_LIMIT),
        }
    }

    pub fn right_degrees(self) -> f64 {
        self.right
    }

    pub fn up_degrees(self) -> f64 {
        self.up
    }

    /// The three unit vectors of the view, each as (right, up, forward) of the
    /// aircraft: where the view points, what is to its right, what is above it.
    fn axes(self) -> ([f64; 3], [f64; 3], [f64; 3]) {
        let (sin_right, cos_right) = self.right.to_radians().sin_cos();
        let (sin_up, cos_up) = self.up.to_radians().sin_cos();
        let ahead = [sin_right * cos_up, sin_up, cos_right * cos_up];
        let to_the_right = [cos_right, 0.0, -sin_right];
        let above = [-sin_right * sin_up, cos_up, -cos_right * sin_up];
        (ahead, to_the_right, above)
    }

    /// The direction after turning to where the cursor points. This is the exact
    /// geometry of the picture on the screen, so the point under the cursor ends up in
    /// the middle, for small and for large movements.
    #[must_use]
    pub fn turned_to(self, offset: CursorOffset, lens: Lens) -> Self {
        let (ahead, to_the_right, above) = self.axes();
        // The cursor's direction: the screen sits `lens.distance` ahead, the cursor
        // `offset.right` to the right and `offset.down` below the middle.
        let aim: [f64; 3] = std::array::from_fn(|axis| {
            lens.distance * ahead[axis] + offset.right * to_the_right[axis]
                - offset.down * above[axis]
        });
        let right = aim[0].atan2(aim[2]).to_degrees();
        let up = aim[1].atan2(aim[0].hypot(aim[2])).to_degrees();
        Self::new(right, up)
    }
}

/// Where the camera sits and how wide it sees. Taken from the sim's own camera when
/// the mode is switched on, so the seat position and the zoom stay as they were.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct CameraSeat {
    /// Offset from the pilot's eye point in metres, in the sim's axes.
    position: [f64; 3],
    /// In radians.
    field_of_view: f64,
}

impl CameraSeat {
    /// What is used when the sim does not answer: the eye point itself and a field of
    /// view as in the sim's own examples.
    pub const AT_EYE_POINT: Self = Self {
        position: [0.0; 3],
        field_of_view: Self::DEFAULT_FIELD_OF_VIEW,
    };
    const DEFAULT_FIELD_OF_VIEW: f64 = 0.8;
    /// Further than this from the eye point the sim's camera is not the pilot's view
    /// (an outside view, for one), and the eye point is used.
    const MAX_DISTANCE: f64 = 2.0;
    const MIN_FIELD_OF_VIEW: f64 = 0.1;
    const MAX_FIELD_OF_VIEW: f64 = 2.5;

    pub fn new(position: [f64; 3], field_of_view: f64) -> Self {
        let distance = position.iter().map(|part| part * part).sum::<f64>().sqrt();
        let position = if distance.is_finite() && distance <= Self::MAX_DISTANCE {
            position
        } else {
            [0.0; 3]
        };
        let sensible = field_of_view.is_finite()
            && (Self::MIN_FIELD_OF_VIEW..=Self::MAX_FIELD_OF_VIEW).contains(&field_of_view);
        Self {
            position,
            field_of_view: if sensible {
                field_of_view
            } else {
                Self::DEFAULT_FIELD_OF_VIEW
            },
        }
    }

    pub fn position(self) -> [f64; 3] {
        self.position
    }

    pub fn field_of_view(self) -> f64 {
        self.field_of_view
    }

    /// Reads the seat from a block of camera settings as the sim sends it.
    pub fn from_block(block: &[u8]) -> Option<Self> {
        if block.len() < CAMERA_BLOCK_SIZE {
            return None;
        }
        let number = |at: usize| -> Option<f64> {
            let field = block.get(at..at + 8)?;
            Some(f64::from_le_bytes(field.try_into().ok()?))
        };
        Some(Self::new(
            [
                number(POSITION_AT)?,
                number(POSITION_AT + 8)?,
                number(POSITION_AT + 16)?,
            ],
            number(FIELD_OF_VIEW_AT)?,
        ))
    }
}

/// The block of camera settings for the sim (`SIMCONNECT_DATA_CAMERA`: packed, all
/// numbers little-endian): the camera at `seat`, looking at a point ahead in
/// `direction`. Position and look-at point are both measured from the pilot's eye
/// point. The view is given as a point to look at, not as angles, because the sim's
/// angles do not follow their documented order.
pub fn camera_block(
    seat: CameraSeat,
    direction: ViewDirection,
    settings: &MouseLookSettings,
) -> [u8; CAMERA_BLOCK_SIZE] {
    let (ahead, _, _) = direction.axes();
    // In the sim's axes x points to the left of the aircraft, y up, z forward.
    let mut aim = [-ahead[0], ahead[1], ahead[2]];
    if settings.reverse_horizontal {
        aim[0] = -aim[0];
    }
    if settings.reverse_vertical {
        aim[1] = -aim[1];
    }
    let position = seat.position();
    let look_at: [f64; 3] =
        std::array::from_fn(|axis| position[axis] + LOOK_AT_DISTANCE * aim[axis]);

    let mut block = [0u8; CAMERA_BLOCK_SIZE];
    let mut put = |at: usize, bytes: &[u8]| block[at..at + bytes.len()].copy_from_slice(bytes);
    for axis in 0..3 {
        put(POSITION_AT + axis * 8, &position[axis].to_le_bytes());
        put(LOOK_AT_AT + axis * 8, &look_at[axis].to_le_bytes());
    }
    put(POSITION_REFERENCE_AT, &REFERENCE_EYE_POINT.to_le_bytes());
    put(LOOK_AT_REFERENCE_AT, &REFERENCE_EYE_POINT.to_le_bytes());
    put(FIELD_OF_VIEW_AT, &seat.field_of_view().to_le_bytes());
    // The object numbers (the user's aircraft is 0) and the three angles stay zero.
    block
}

/// How the sim's add-on camera stands, as far as this program knows.
#[derive(Debug, Clone, PartialEq)]
pub enum CameraLink {
    /// The camera cannot be used at all. The text says why.
    Unavailable(String),
    /// The sim refused the last request for the camera. The text says why. Asking
    /// again clears it.
    Refused(String),
    /// Nobody has it, or the sim has not answered yet.
    Free,
    /// This program has it. `sim_controlled`: the sim itself moves it right now, as
    /// in the menus and while paused.
    Ours { sim_controlled: bool },
    /// Another add-on has it.
    Other,
    /// Add-on cameras are switched off in the sim.
    SwitchedOff,
}

impl CameraLink {
    /// Whether this program has the camera.
    pub fn is_ours(&self) -> bool {
        match self {
            CameraLink::Unavailable(_) => false,
            CameraLink::Refused(_) => false,
            CameraLink::Free => false,
            CameraLink::Ours { sim_controlled: _ } => true,
            CameraLink::Other => false,
            CameraLink::SwitchedOff => false,
        }
    }
}

/// What the mouse part is doing, shown in the window.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum LookStatus {
    /// The box is not ticked.
    #[default]
    Off,
    /// Ticked, waiting for the click of the mouse wheel.
    Ready,
    /// The camera is asked for and not handed over yet.
    Starting,
    Following,
    /// The sim's window is not the one in front. The cursor is left alone.
    PausedWindow,
    /// The sim moves the camera itself. The cursor is left alone.
    PausedSim,
    /// It cannot work, or the last try failed. The text says why.
    Impossible(String),
}

/// The mouse part: switched by a click of the mouse wheel, it takes the sim's add-on
/// camera, holds the cursor in the middle and turns the view to where the mouse moves.
#[derive(Debug, Default)]
pub struct MouseLook {
    /// When the wheel click switched the mode on. `None`: it is off.
    since: Option<Instant>,
    direction: ViewDirection,
    seat: Option<CameraSeat>,
    /// The cursor has been put in the middle since following began or resumed.
    cursor_centred: bool,
    /// What the sim's camera was last set to.
    placed: Option<[u8; CAMERA_BLOCK_SIZE]>,
    wheel_was_pressed: bool,
    /// Why the last try ended, shown until the next press.
    failure: Option<String>,
}

impl MouseLook {
    /// One round. A new click of the mouse wheel in the sim's window switches the mode.
    pub fn round(
        &mut self,
        now: Instant,
        settings: &MouseLookSettings,
        sim: &mut dyn Simulator,
        pointer: &mut dyn Pointer,
    ) -> LookStatus {
        if !settings.enabled {
            self.switch_off(sim);
            self.failure = None;
            self.wheel_was_pressed = false;
            return LookStatus::Off;
        }
        // A wheel click only counts while the sim's window is in front, so a click in
        // another program does not switch the mode.
        let window = pointer.sim_window_in_front();
        let wheel_pressed = window.is_some() && pointer.wheel_pressed();
        let pressed = wheel_pressed && !self.wheel_was_pressed;
        self.wheel_was_pressed = wheel_pressed;

        if let CameraLink::Unavailable(reason) = sim.camera_link() {
            // The camera cannot be reached, so there is nothing to hand back.
            self.forget();
            return LookStatus::Impossible(reason);
        }
        if pressed {
            match self.since {
                Some(_) => self.switch_off(sim),
                None => {
                    self.forget();
                    self.failure = None;
                    sim.start_camera();
                    self.since = Some(now);
                }
            }
        }
        let Some(since) = self.since else {
            return match &self.failure {
                Some(reason) => LookStatus::Impossible(reason.clone()),
                None => LookStatus::Ready,
            };
        };

        // Read after a press was handled, so a fresh request is not judged by the
        // answer to an older one.
        match sim.camera_link() {
            CameraLink::Unavailable(reason) => LookStatus::Impossible(reason),
            CameraLink::Refused(reason) => self.fail(sim, &reason),
            CameraLink::Free => {
                if now.saturating_duration_since(since) > HANDOVER_LIMIT {
                    self.fail(sim, "the sim did not hand over the camera")
                } else {
                    LookStatus::Starting
                }
            }
            CameraLink::Ours {
                sim_controlled: true,
            } => {
                self.pause();
                LookStatus::PausedSim
            }
            CameraLink::Ours {
                sim_controlled: false,
            } => self.follow(now, settings, sim, pointer, window),
            CameraLink::Other => self.fail(sim, "another add-on has the camera"),
            CameraLink::SwitchedOff => self.fail(
                sim,
                "add-on cameras are switched off in the sim (Camera, Add-ons)",
            ),
        }
    }

    /// Hands the camera back if this part has it. For when the program closes.
    pub fn shut_down(&mut self, sim: &mut dyn Simulator) {
        self.switch_off(sim);
    }

    fn follow(
        &mut self,
        now: Instant,
        settings: &MouseLookSettings,
        sim: &mut dyn Simulator,
        pointer: &mut dyn Pointer,
        window: Option<SimWindow>,
    ) -> LookStatus {
        let Some(window) = window else {
            self.pause();
            return LookStatus::PausedWindow;
        };
        // How long the mode has been switched on.
        let waited = self
            .since
            .map_or(Duration::MAX, |since| now.saturating_duration_since(since));
        let seat = match (self.seat, sim.camera_seat()) {
            (Some(seat), _) => seat,
            (None, Some(seat)) => *self.seat.insert(seat),
            (None, None) if waited < SEAT_WAIT => {
                return LookStatus::Starting;
            }
            (None, None) => *self.seat.insert(CameraSeat::AT_EYE_POINT),
        };

        if !self.cursor_centred {
            // The first round, or back from a pause: put the cursor in the middle
            // without turning the view.
            pointer.move_cursor(window.centre());
            self.cursor_centred = true;
        } else if let Some(cursor) = pointer.cursor() {
            let offset = CursorOffset::between(window.centre(), cursor);
            if !offset.is_zero() {
                if let Some(lens) = Lens::new(seat.field_of_view(), window.width()) {
                    self.direction = self
                        .direction
                        .turned_to(offset.scaled(settings.sensitivity), lens);
                }
                pointer.move_cursor(window.centre());
            }
        }

        let block = camera_block(seat, self.direction, settings);
        if self.placed != Some(block) {
            sim.place_camera(&block);
            self.placed = Some(block);
        }
        LookStatus::Following
    }

    /// Leaves the cursor alone until following resumes. The view is set again then,
    /// since the sim may have moved the camera meanwhile.
    fn pause(&mut self) {
        self.cursor_centred = false;
        self.placed = None;
    }

    fn fail(&mut self, sim: &mut dyn Simulator, reason: &str) -> LookStatus {
        self.switch_off(sim);
        self.failure = Some(reason.to_owned());
        LookStatus::Impossible(reason.to_owned())
    }

    fn switch_off(&mut self, sim: &mut dyn Simulator) {
        if self.since.is_some() {
            sim.stop_camera();
        }
        self.forget();
    }

    fn forget(&mut self) {
        self.since = None;
        self.direction = ViewDirection::AHEAD;
        self.seat = None;
        self.cursor_centred = false;
        self.placed = None;
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::control::Simulator;
    use crate::rate::SimAxes;
    use crate::simlink::{SimLinkError, SimReadings, SimState};

    fn close(a: f64, b: f64) -> bool {
        (a - b).abs() < 1e-9
    }

    /// A window 1000 pixels wide seen with 90 degrees: the screen sits 500 pixels ahead.
    fn lens() -> Lens {
        Lens::new(std::f64::consts::FRAC_PI_2, 1000).expect("a sensible lens")
    }

    fn number_at(block: &[u8], at: usize) -> f64 {
        f64::from_le_bytes(block[at..at + 8].try_into().expect("eight bytes"))
    }

    fn reference_at(block: &[u8], at: usize) -> u32 {
        u32::from_le_bytes(block[at..at + 4].try_into().expect("four bytes"))
    }

    #[test]
    fn sensitivity_is_limited_to_its_range() {
        assert_eq!(Sensitivity::from_percent(5.0).percent(), 25.0);
        assert_eq!(Sensitivity::from_percent(900.0).percent(), 300.0);
        assert_eq!(Sensitivity::from_percent(f32::NAN), Sensitivity::default());
        assert_eq!(Sensitivity::default().percent(), 100.0);
    }

    #[test]
    fn the_mouse_part_starts_switched_off() {
        let settings = MouseLookSettings::default();

        assert!(!settings.enabled);
        assert!(!settings.reverse_horizontal);
        assert!(!settings.reverse_vertical);
    }

    #[test]
    fn a_lens_needs_a_sensible_field_of_view_and_window() {
        assert!(Lens::new(0.8, 1920).is_some());
        assert!(Lens::new(0.0, 1920).is_none());
        assert!(Lens::new(4.0, 1920).is_none());
        assert!(Lens::new(f64::NAN, 1920).is_none());
        assert!(Lens::new(0.8, 0).is_none());
    }

    #[test]
    fn a_cursor_in_the_middle_turns_nothing() {
        let start = ViewDirection::new(30.0, -10.0);

        let turned = start.turned_to(CursorOffset::new(0.0, 0.0), lens());

        assert!(close(turned.right_degrees(), 30.0));
        assert!(close(turned.up_degrees(), -10.0));
    }

    #[test]
    fn the_view_turns_exactly_to_where_the_cursor_points() {
        // 500 pixels to the right with the screen 500 pixels ahead: 45 degrees.
        let right = ViewDirection::AHEAD.turned_to(CursorOffset::new(500.0, 0.0), lens());
        let left = ViewDirection::AHEAD.turned_to(CursorOffset::new(-500.0, 0.0), lens());
        // On the screen "down" is positive, so a cursor above the middle looks up.
        let up = ViewDirection::AHEAD.turned_to(CursorOffset::new(0.0, -500.0), lens());
        let down = ViewDirection::AHEAD.turned_to(CursorOffset::new(0.0, 500.0), lens());

        assert!(close(right.right_degrees(), 45.0) && close(right.up_degrees(), 0.0));
        assert!(close(left.right_degrees(), -45.0));
        assert!(close(up.up_degrees(), 45.0) && close(up.right_degrees(), 0.0));
        assert!(close(down.up_degrees(), -45.0));
    }

    #[test]
    fn many_small_movements_add_up_like_one_large_one() {
        // 45 degrees in one go, or in steps that each cover one degree.
        let one_degree = 500.0 * 1.0_f64.to_radians().tan();
        let mut stepped = ViewDirection::AHEAD;
        for _ in 0..45 {
            stepped = stepped.turned_to(CursorOffset::new(one_degree, 0.0), lens());
        }

        assert!((stepped.right_degrees() - 45.0).abs() < 1e-6);
        assert!(close(stepped.up_degrees(), 0.0));
    }

    #[test]
    fn turning_starts_from_where_the_view_already_points() {
        let looking_right = ViewDirection::new(90.0, 0.0);

        let further = looking_right.turned_to(CursorOffset::new(500.0, 0.0), lens());
        let up = looking_right.turned_to(CursorOffset::new(0.0, -500.0), lens());

        assert!(close(further.right_degrees(), 135.0));
        assert!(close(up.right_degrees(), 90.0) && close(up.up_degrees(), 45.0));
    }

    #[test]
    fn the_view_stops_short_of_straight_up_and_wraps_around_behind() {
        let mut view = ViewDirection::AHEAD;
        for _ in 0..10 {
            view = view.turned_to(CursorOffset::new(0.0, -500.0), lens());
        }
        let behind = ViewDirection::new(200.0, 0.0);

        assert_eq!(view.up_degrees(), ViewDirection::UP_LIMIT);
        assert!(close(behind.right_degrees(), -160.0));
        assert_eq!(ViewDirection::new(f64::NAN, 0.0), ViewDirection::AHEAD);
    }

    #[test]
    fn sensitivity_scales_the_cursor_movement() {
        let offset = CursorOffset::between((960, 540), (1010, 520));

        let doubled = offset.scaled(Sensitivity::from_percent(200.0));

        assert_eq!(offset, CursorOffset::new(50.0, -20.0));
        assert_eq!(doubled, CursorOffset::new(100.0, -40.0));
        assert!(CursorOffset::between((5, 5), (5, 5)).is_zero());
    }

    #[test]
    fn a_seat_far_from_the_eye_point_or_with_a_broken_lens_is_put_right() {
        let outside = CameraSeat::new([0.0, 5.0, -30.0], 0.9);
        let broken = CameraSeat::new([f64::NAN, 0.0, 0.0], f64::INFINITY);
        let fine = CameraSeat::new([0.05, -0.1, 0.02], 0.6);

        assert_eq!(outside.position(), [0.0; 3]);
        assert_eq!(outside.field_of_view(), 0.9);
        assert_eq!(broken, CameraSeat::AT_EYE_POINT);
        assert_eq!(fine.position(), [0.05, -0.1, 0.02]);
        assert_eq!(fine.field_of_view(), 0.6);
    }

    #[test]
    fn the_camera_block_is_laid_out_as_the_sim_expects() {
        let seat = CameraSeat::new([0.1, 0.2, 0.3], 0.7);

        let block = camera_block(seat, ViewDirection::AHEAD, &MouseLookSettings::default());

        assert_eq!(block.len(), 84);
        // Position, then its reference and object number.
        assert_eq!(number_at(&block, 0), 0.1);
        assert_eq!(number_at(&block, 8), 0.2);
        assert_eq!(number_at(&block, 16), 0.3);
        assert_eq!(reference_at(&block, 24), 3);
        assert_eq!(reference_at(&block, 28), 0);
        // Look-at point: ten metres straight ahead of the position.
        assert!(close(number_at(&block, 32), 0.1));
        assert!(close(number_at(&block, 40), 0.2));
        assert!(close(number_at(&block, 48), 10.3));
        // The three angles are not used.
        assert!(block[56..68].iter().all(|byte| *byte == 0));
        assert_eq!(reference_at(&block, 68), 3);
        assert_eq!(reference_at(&block, 72), 0);
        assert_eq!(number_at(&block, 76), 0.7);
        assert_eq!(CAMERA_BLOCK_PARTS, 13);
    }

    #[test]
    fn looking_right_puts_the_look_at_point_at_negative_x() {
        // In the sim's axes x points to the left of the aircraft.
        let settings = MouseLookSettings::default();

        let right = camera_block(
            CameraSeat::AT_EYE_POINT,
            ViewDirection::new(90.0, 0.0),
            &settings,
        );
        let up = camera_block(
            CameraSeat::AT_EYE_POINT,
            ViewDirection::new(0.0, 45.0),
            &settings,
        );

        assert!(close(number_at(&right, 32), -10.0));
        assert!(number_at(&right, 48).abs() < 1e-9);
        assert!(number_at(&up, 40) > 7.0 && number_at(&up, 48) > 7.0);
    }

    #[test]
    fn the_reverse_boxes_mirror_the_look_at_point() {
        let direction = ViewDirection::new(30.0, 20.0);
        let plain = camera_block(
            CameraSeat::AT_EYE_POINT,
            direction,
            &MouseLookSettings::default(),
        );
        let reversed = camera_block(
            CameraSeat::AT_EYE_POINT,
            direction,
            &MouseLookSettings {
                reverse_horizontal: true,
                reverse_vertical: true,
                ..MouseLookSettings::default()
            },
        );

        assert!(close(number_at(&reversed, 32), -number_at(&plain, 32)));
        assert!(close(number_at(&reversed, 40), -number_at(&plain, 40)));
        assert!(close(number_at(&reversed, 48), number_at(&plain, 48)));
    }

    #[test]
    fn a_seat_is_read_back_from_a_camera_block() {
        let seat = CameraSeat::new([0.04, -0.02, 0.1], 0.65);
        let block = camera_block(seat, ViewDirection::AHEAD, &MouseLookSettings::default());

        assert_eq!(CameraSeat::from_block(&block), Some(seat));
        assert_eq!(CameraSeat::from_block(&block[..83]), None);
    }

    /// A sim whose camera the test steers, noting what the mouse part asks of it.
    struct FakeCamera {
        link: CameraLink,
        seat: Option<CameraSeat>,
        started: usize,
        stopped: usize,
        placed: Vec<[u8; CAMERA_BLOCK_SIZE]>,
    }

    impl FakeCamera {
        fn with(link: CameraLink) -> Self {
            Self {
                link,
                seat: Some(CameraSeat::AT_EYE_POINT),
                started: 0,
                stopped: 0,
                placed: Vec::new(),
            }
        }
    }

    impl Simulator for FakeCamera {
        fn maintain(&mut self, _now: Instant) -> SimState {
            SimState::Connected { complaint: None }
        }

        fn send(&mut self, _axes: SimAxes, _now: Instant) -> Result<(), SimLinkError> {
            Ok(())
        }

        fn readings(&self) -> Option<SimReadings> {
            None
        }

        fn camera_link(&self) -> CameraLink {
            self.link.clone()
        }

        fn camera_seat(&self) -> Option<CameraSeat> {
            self.seat
        }

        fn start_camera(&mut self) {
            self.started += 1;
        }

        fn place_camera(&mut self, block: &[u8; CAMERA_BLOCK_SIZE]) {
            self.placed.push(*block);
        }

        fn stop_camera(&mut self) {
            self.stopped += 1;
        }
    }

    /// A screen with the sim's window in front or not, and a cursor the test moves.
    struct FakePointer {
        window: Option<SimWindow>,
        cursor: (i32, i32),
        moves: Vec<(i32, i32)>,
        wheel: bool,
    }

    impl FakePointer {
        fn with_sim_in_front() -> Self {
            Self {
                window: SimWindow::new((960, 540), 1920),
                cursor: (300, 200),
                moves: Vec::new(),
                wheel: false,
            }
        }

        /// The same pointer with the mouse wheel held down or let go.
        fn pressing(&mut self, wheel: bool) -> &mut Self {
            self.wheel = wheel;
            self
        }
    }

    impl Pointer for FakePointer {
        fn sim_window_in_front(&mut self) -> Option<SimWindow> {
            self.window
        }

        fn cursor(&mut self) -> Option<(i32, i32)> {
            Some(self.cursor)
        }

        fn move_cursor(&mut self, to: (i32, i32)) {
            self.cursor = to;
            self.moves.push(to);
        }

        fn wheel_pressed(&mut self) -> bool {
            self.wheel
        }
    }

    const OURS: CameraLink = CameraLink::Ours {
        sim_controlled: false,
    };

    fn ticked() -> MouseLookSettings {
        MouseLookSettings {
            enabled: true,
            ..MouseLookSettings::default()
        }
    }

    /// A mouse part that has been switched on with a wheel click, the camera handed
    /// over, and the cursor put in the middle.
    fn following() -> (MouseLook, FakeCamera, FakePointer, Instant) {
        let mut look = MouseLook::default();
        let mut sim = FakeCamera::with(CameraLink::Free);
        let mut pointer = FakePointer::with_sim_in_front();
        let now = Instant::now();
        look.round(now, &ticked(), &mut sim, pointer.pressing(true));
        sim.link = OURS;
        let status = look.round(now, &ticked(), &mut sim, pointer.pressing(true));
        assert_eq!(status, LookStatus::Following);
        (look, sim, pointer, now)
    }

    #[test]
    fn nothing_happens_while_the_box_is_not_ticked() {
        let mut look = MouseLook::default();
        let mut sim = FakeCamera::with(CameraLink::Free);
        let mut pointer = FakePointer::with_sim_in_front();

        let status = look.round(
            Instant::now(),
            &MouseLookSettings::default(),
            &mut sim,
            pointer.pressing(true),
        );

        assert_eq!(status, LookStatus::Off);
        assert_eq!(sim.started, 0);
        assert!(pointer.moves.is_empty());
    }

    #[test]
    fn ticked_it_waits_for_the_wheel_click_and_leaves_the_cursor_alone() {
        let mut look = MouseLook::default();
        let mut sim = FakeCamera::with(CameraLink::Free);
        let mut pointer = FakePointer::with_sim_in_front();

        let status = look.round(Instant::now(), &ticked(), &mut sim, pointer.pressing(false));

        assert_eq!(status, LookStatus::Ready);
        assert_eq!(sim.started, 0);
        assert!(pointer.moves.is_empty());
    }

    #[test]
    fn a_wheel_click_asks_for_the_camera_once() {
        let mut look = MouseLook::default();
        let mut sim = FakeCamera::with(CameraLink::Free);
        let mut pointer = FakePointer::with_sim_in_front();
        let now = Instant::now();

        let pressed = look.round(now, &ticked(), &mut sim, pointer.pressing(true));
        // Still held in the next rounds: not a new press.
        let held = look.round(now, &ticked(), &mut sim, pointer.pressing(true));

        assert_eq!(pressed, LookStatus::Starting);
        assert_eq!(held, LookStatus::Starting);
        assert_eq!(sim.started, 1);
        assert!(pointer.moves.is_empty());
    }

    #[test]
    fn a_wheel_click_in_another_window_does_not_switch_the_mode() {
        let mut look = MouseLook::default();
        let mut sim = FakeCamera::with(CameraLink::Free);
        let mut pointer = FakePointer::with_sim_in_front();
        pointer.window = None;

        let status = look.round(Instant::now(), &ticked(), &mut sim, pointer.pressing(true));

        assert_eq!(status, LookStatus::Ready);
        assert_eq!(sim.started, 0);
    }

    #[test]
    fn a_wheel_click_in_another_window_does_not_switch_the_mode_off_either() {
        let (mut look, mut sim, mut pointer, now) = following();
        look.round(now, &ticked(), &mut sim, pointer.pressing(false));
        pointer.window = None;

        let status = look.round(now, &ticked(), &mut sim, pointer.pressing(true));

        assert_eq!(status, LookStatus::PausedWindow);
        assert_eq!(sim.stopped, 0);
    }

    #[test]
    fn once_the_camera_is_ours_the_cursor_goes_to_the_middle_without_turning() {
        let (_look, sim, pointer, _now) = following();

        assert_eq!(pointer.moves, vec![(960, 540)]);
        assert_eq!(sim.placed.len(), 1);
        assert_eq!(
            sim.placed[0],
            camera_block(CameraSeat::AT_EYE_POINT, ViewDirection::AHEAD, &ticked())
        );
    }

    #[test]
    fn moving_the_mouse_turns_the_camera_and_puts_the_cursor_back() {
        let (mut look, mut sim, mut pointer, now) = following();
        pointer.cursor = (1060, 540);

        let status = look.round(now, &ticked(), &mut sim, pointer.pressing(false));

        assert_eq!(status, LookStatus::Following);
        assert_eq!(pointer.cursor, (960, 540));
        assert_eq!(sim.placed.len(), 2);
        // The cursor went to the right, so the look-at point moved to negative x.
        assert!(number_at(&sim.placed[1], 32) < 0.0);
    }

    #[test]
    fn a_resting_mouse_sends_nothing_new() {
        let (mut look, mut sim, mut pointer, now) = following();

        for _ in 0..50 {
            look.round(now, &ticked(), &mut sim, pointer.pressing(false));
        }

        assert_eq!(sim.placed.len(), 1);
        assert_eq!(pointer.moves.len(), 1);
    }

    #[test]
    fn a_faster_mouse_turns_the_camera_further() {
        let (mut slow, mut slow_sim, mut slow_pointer, now) = following();
        let (mut fast, mut fast_sim, mut fast_pointer, _) = following();
        slow_pointer.cursor = (970, 540);
        fast_pointer.cursor = (1160, 540);

        slow.round(now, &ticked(), &mut slow_sim, slow_pointer.pressing(false));
        fast.round(now, &ticked(), &mut fast_sim, fast_pointer.pressing(false));

        let slow_x = number_at(&slow_sim.placed[1], 32);
        let fast_x = number_at(&fast_sim.placed[1], 32);
        assert!(slow_x < 0.0);
        assert!(fast_x < slow_x * 10.0);
    }

    #[test]
    fn it_pauses_when_the_sims_window_is_not_in_front_and_resumes() {
        let (mut look, mut sim, mut pointer, now) = following();
        pointer.window = None;
        pointer.cursor = (100, 100);

        let paused = look.round(now, &ticked(), &mut sim, pointer.pressing(false));
        let moves_while_paused = pointer.moves.len();
        pointer.window = SimWindow::new((960, 540), 1920);
        let resumed = look.round(now, &ticked(), &mut sim, pointer.pressing(false));

        assert_eq!(paused, LookStatus::PausedWindow);
        assert_eq!(moves_while_paused, 1);
        assert_eq!(resumed, LookStatus::Following);
        // Back in front: the cursor is centred again, and the view did not jump.
        assert_eq!(pointer.cursor, (960, 540));
        assert_eq!(
            sim.placed.last(),
            Some(&camera_block(
                CameraSeat::AT_EYE_POINT,
                ViewDirection::AHEAD,
                &ticked()
            ))
        );
    }

    #[test]
    fn it_pauses_while_the_sim_moves_the_camera_itself() {
        let (mut look, mut sim, mut pointer, now) = following();
        sim.link = CameraLink::Ours {
            sim_controlled: true,
        };
        pointer.cursor = (100, 100);

        let status = look.round(now, &ticked(), &mut sim, pointer.pressing(false));

        assert_eq!(status, LookStatus::PausedSim);
        assert_eq!(pointer.cursor, (100, 100));
        assert_eq!(sim.stopped, 0);
    }

    #[test]
    fn a_second_wheel_click_hands_the_camera_back() {
        let (mut look, mut sim, mut pointer, now) = following();
        look.round(now, &ticked(), &mut sim, pointer.pressing(false));

        let status = look.round(now, &ticked(), &mut sim, pointer.pressing(true));
        pointer.cursor = (400, 300);
        look.round(now, &ticked(), &mut sim, pointer.pressing(true));

        assert_eq!(status, LookStatus::Ready);
        assert_eq!(sim.stopped, 1);
        assert_eq!(pointer.cursor, (400, 300));
    }

    #[test]
    fn unticking_the_box_hands_the_camera_back() {
        let (mut look, mut sim, mut pointer, now) = following();

        let status = look.round(
            now,
            &MouseLookSettings::default(),
            &mut sim,
            pointer.pressing(false),
        );

        assert_eq!(status, LookStatus::Off);
        assert_eq!(sim.stopped, 1);
    }

    #[test]
    fn closing_the_program_hands_the_camera_back_only_if_it_was_taken() {
        let (mut look, mut sim, _pointer, _now) = following();
        let mut idle = MouseLook::default();
        let mut idle_sim = FakeCamera::with(CameraLink::Free);

        look.shut_down(&mut sim);
        idle.shut_down(&mut idle_sim);

        assert_eq!(sim.stopped, 1);
        assert_eq!(idle_sim.stopped, 0);
    }

    #[test]
    fn a_missing_camera_interface_is_reported_and_nothing_is_asked() {
        let mut look = MouseLook::default();
        let mut sim = FakeCamera::with(CameraLink::Unavailable(
            "the developer kit is too old".to_owned(),
        ));
        let mut pointer = FakePointer::with_sim_in_front();

        let status = look.round(Instant::now(), &ticked(), &mut sim, pointer.pressing(true));

        assert_eq!(
            status,
            LookStatus::Impossible("the developer kit is too old".to_owned())
        );
        assert_eq!(sim.started, 0);
        assert!(pointer.moves.is_empty());
    }

    #[test]
    fn a_sim_that_never_hands_over_the_camera_ends_the_try() {
        let mut look = MouseLook::default();
        let mut sim = FakeCamera::with(CameraLink::Free);
        let mut pointer = FakePointer::with_sim_in_front();
        let start = Instant::now();
        look.round(start, &ticked(), &mut sim, pointer.pressing(true));

        let waiting = look.round(
            start + Duration::from_secs(1),
            &ticked(),
            &mut sim,
            pointer.pressing(false),
        );
        let given_up = look.round(
            start + Duration::from_secs(4),
            &ticked(),
            &mut sim,
            pointer.pressing(false),
        );
        let afterwards = look.round(
            start + Duration::from_secs(5),
            &ticked(),
            &mut sim,
            pointer.pressing(false),
        );

        assert_eq!(waiting, LookStatus::Starting);
        assert!(matches!(given_up, LookStatus::Impossible(_)));
        // The reason stays on show until the next press.
        assert_eq!(afterwards, given_up);
        assert_eq!(sim.stopped, 1);
    }

    #[test]
    fn a_camera_taken_by_another_add_on_or_switched_off_ends_the_try() {
        for link in [CameraLink::Other, CameraLink::SwitchedOff] {
            let mut look = MouseLook::default();
            let mut sim = FakeCamera::with(CameraLink::Free);
            let mut pointer = FakePointer::with_sim_in_front();
            let now = Instant::now();
            look.round(now, &ticked(), &mut sim, pointer.pressing(true));
            sim.link = link;

            let status = look.round(now, &ticked(), &mut sim, pointer.pressing(false));

            assert!(matches!(status, LookStatus::Impossible(_)));
            assert_eq!(sim.stopped, 1);
            assert!(pointer.moves.is_empty());
        }
    }

    #[test]
    fn a_refusal_ends_the_try_and_the_next_press_asks_again() {
        let mut look = MouseLook::default();
        let mut sim = FakeCamera::with(CameraLink::Free);
        let mut pointer = FakePointer::with_sim_in_front();
        let now = Instant::now();
        look.round(now, &ticked(), &mut sim, pointer.pressing(true));
        sim.link = CameraLink::Refused("the sim refused the camera (error 46)".to_owned());

        let refused = look.round(now, &ticked(), &mut sim, pointer.pressing(false));
        // The sim link drops its refusal when asked again.
        sim.link = CameraLink::Free;
        let again = look.round(now, &ticked(), &mut sim, pointer.pressing(true));

        assert_eq!(
            refused,
            LookStatus::Impossible("the sim refused the camera (error 46)".to_owned())
        );
        assert_eq!(again, LookStatus::Starting);
        assert_eq!(sim.started, 2);
        assert_eq!(sim.stopped, 1);
    }

    #[test]
    fn only_a_camera_of_this_program_counts_as_ours() {
        assert!(OURS.is_ours());
        assert!(
            CameraLink::Ours {
                sim_controlled: true
            }
            .is_ours()
        );
        assert!(!CameraLink::Free.is_ours());
        assert!(!CameraLink::Other.is_ours());
        assert!(!CameraLink::SwitchedOff.is_ours());
        assert!(!CameraLink::Unavailable(String::new()).is_ours());
        assert!(!CameraLink::Refused(String::new()).is_ours());
    }

    #[test]
    fn it_waits_a_moment_for_the_sims_own_camera_then_uses_the_eye_point() {
        let mut look = MouseLook::default();
        let mut sim = FakeCamera::with(CameraLink::Free);
        sim.seat = None;
        let mut pointer = FakePointer::with_sim_in_front();
        let start = Instant::now();
        look.round(start, &ticked(), &mut sim, pointer.pressing(true));
        sim.link = OURS;

        let early = look.round(
            start + Duration::from_millis(100),
            &ticked(),
            &mut sim,
            pointer.pressing(false),
        );
        let moves_while_waiting = pointer.moves.len();
        let late = look.round(
            start + Duration::from_millis(600),
            &ticked(),
            &mut sim,
            pointer.pressing(false),
        );

        assert_eq!(early, LookStatus::Starting);
        assert_eq!(moves_while_waiting, 0);
        assert_eq!(late, LookStatus::Following);
        assert_eq!(sim.placed.len(), 1);
    }

    #[test]
    fn the_seat_of_the_sims_own_camera_is_kept() {
        let seat = CameraSeat::new([0.03, 0.08, -0.05], 0.55);
        let mut look = MouseLook::default();
        let mut sim = FakeCamera::with(CameraLink::Free);
        sim.seat = Some(seat);
        let mut pointer = FakePointer::with_sim_in_front();
        let now = Instant::now();
        look.round(now, &ticked(), &mut sim, pointer.pressing(true));
        sim.link = OURS;

        look.round(now, &ticked(), &mut sim, pointer.pressing(false));

        assert_eq!(CameraSeat::from_block(&sim.placed[0]), Some(seat));
    }
}
