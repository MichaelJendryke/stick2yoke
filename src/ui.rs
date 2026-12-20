//! The window: status of controller and sim, the settings, and a live view of the
//! turning speed and the yoke position.
//!
//! The window only shows what the loop reports and edits the settings. It does not
//! move the yoke itself.

use std::ops::RangeInclusive;
use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui;

use crate::control::{ControllerState, Shared, Status};
use crate::dualsense::Link;
use crate::levers::{LeverReadings, LeverSettings, LeverSpeed, LeverStatus};
use crate::look::{LookStatus, MouseLookSettings, Sensitivity};
use crate::rate::{
    AxisSettings, DeadZone, MaxSpeed, MinSpeed, ReturnStrength, RumbleStrength, Settings,
    TurnSpeed, Yoke,
};
use crate::simlink::{SimReadings, SimState};
use crate::trim::{TrimPosition, TrimReadings};

/// Name of the program: window title and name of the folder the settings are kept in.
pub const APP_NAME: &str = "stick2yoke";

/// Time between two redraws, so the live view moves without any input.
const REFRESH: Duration = Duration::from_millis(33);
/// The loop reports 100 times a second. Silence for this long means it has stopped.
const LOOP_STOPPED_AFTER: Duration = Duration::from_secs(1);

const BAR_SIZE: egui::Vec2 = egui::vec2(150.0, 16.0);
/// Width of the column with the row names, the same in every block so the sliders line up.
const NAME_COLUMN: f32 = 130.0;
const YOKE_BOX_SIDE: f32 = 150.0;
const YOKE_DOT_RADIUS: f32 = 6.0;

const GOOD: egui::Color32 = egui::Color32::from_rgb(90, 190, 110);

const SPEED_HINT: &str = "The lightest push of the stick, right outside its dead zone, gives \
the first speed, the full push the second. In between the speed follows a straight line.";

const RETURN_HINT: &str = "How fast the air pushes the yoke back to neutral when the stick is \
let go. It grows with the square of the airspeed: none standing still, four times as much at \
twice the speed. 0 switches it off.";

pub struct App {
    shared: Arc<Shared>,
    settings: Settings,
}

impl App {
    /// Loads the settings of the last run, if any, brings them up to date if an
    /// older version wrote them, and hands them to the loop.
    pub fn new(context: &eframe::CreationContext<'_>, shared: Arc<Shared>) -> Self {
        let settings = context
            .storage
            .and_then(|storage| eframe::get_value::<Settings>(storage, eframe::APP_KEY))
            .map(Settings::brought_up_to_date)
            .unwrap_or_default();
        shared.set_settings(settings);
        Self { shared, settings }
    }
}

impl eframe::App for App {
    fn ui(&mut self, ui: &mut egui::Ui, _frame: &mut eframe::Frame) {
        let status = self.shared.status();
        let loop_stopped = self.shared.status_age(Instant::now()) > LOOP_STOPPED_AFTER;
        let before = self.settings;

        draw(ui, &status, &mut self.settings, loop_stopped);

        if self.settings != before {
            self.shared.set_settings(self.settings);
        }
        ui.ctx().request_repaint_after(REFRESH);
    }

    fn save(&mut self, storage: &mut dyn eframe::Storage) {
        eframe::set_value(storage, eframe::APP_KEY, &self.settings);
    }
}

/// Draws the whole content of the window: the status, the settings and the live view.
/// The content scrolls when the window is smaller than it.
pub fn draw(ui: &mut egui::Ui, status: &Status, settings: &mut Settings, loop_stopped: bool) {
    egui::CentralPanel::default().show(ui, |ui| {
        egui::ScrollArea::vertical()
            .auto_shrink([false, false])
            .show(ui, |ui| {
                // Sliders as wide as the speed bars below them.
                ui.spacing_mut().slider_width = BAR_SIZE.x;

                status_rows(ui, status, loop_stopped);
                ui.separator();
                trim_view(ui, status.trim());
                ui.separator();
                axis_controls(
                    ui,
                    "Roll",
                    &mut settings.roll,
                    status.turn().roll(),
                    &ROLL_WORDS,
                );
                ui.separator();
                axis_controls(
                    ui,
                    "Pitch",
                    &mut settings.pitch,
                    status.turn().pitch(),
                    &PITCH_WORDS,
                );
                ui.separator();
                feel_controls(ui, settings);
                ui.separator();
                lever_controls(ui, &mut settings.levers, status.lever_readings());
                ui.separator();
                mouse_controls(ui, &mut settings.mouse_look);
                ui.separator();
                yoke_view(ui, status.yoke());
            });
    });
}

/// A two-column block of settings: row name, then its control.
fn settings_grid(id: &str) -> egui::Grid {
    egui::Grid::new(id)
        .num_columns(2)
        .min_col_width(NAME_COLUMN)
}

/// The two words for the negative and the positive direction of an axis.
struct DirectionWords {
    negative: &'static str,
    positive: &'static str,
}

const ROLL_WORDS: DirectionWords = DirectionWords {
    negative: "left",
    positive: "right",
};
const PITCH_WORDS: DirectionWords = DirectionWords {
    negative: "forward",
    positive: "back",
};

/// The elevator trim.
const ELEVATOR_TRIM_WORDS: DirectionWords = DirectionWords {
    negative: "nose down",
    positive: "nose up",
};
/// The aileron and the rudder trim.
const SIDE_TRIM_WORDS: DirectionWords = DirectionWords {
    negative: "left",
    positive: "right",
};

/// A signed percentage as words: `-12.3` becomes "12 % per second left".
fn signed_text(percent: f32, unit: &str, words: &DirectionWords) -> String {
    let rounded = percent.round();
    if rounded < 0.0 {
        format!("{:.0} {unit} {}", -rounded, words.negative)
    } else if rounded > 0.0 {
        format!("{rounded:.0} {unit} {}", words.positive)
    } else {
        format!("0 {unit}")
    }
}

/// How a status line is coloured.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
enum Tone {
    /// All is well.
    Good,
    /// Something needs attention.
    Warn,
    /// Plain information.
    Plain,
}

fn controller_text(state: &ControllerState) -> (String, Tone) {
    match state {
        ControllerState::Missing => ("not found".to_owned(), Tone::Warn),
        ControllerState::Blocked(reason) => {
            (format!("found, but not usable: {reason}"), Tone::Warn)
        }
        ControllerState::Connected(Some(Link::Cable)) => {
            ("connected by cable".to_owned(), Tone::Good)
        }
        ControllerState::Connected(Some(Link::Bluetooth)) => {
            ("connected by Bluetooth".to_owned(), Tone::Good)
        }
        ControllerState::Connected(None) => ("connected".to_owned(), Tone::Good),
    }
}

fn sim_text(state: &SimState) -> (String, Tone) {
    match state {
        SimState::WindowsOnly => (
            "this build cannot reach the sim (Windows only)".to_owned(),
            Tone::Warn,
        ),
        SimState::LibraryMissing => (
            "SimConnect.dll not found. Install the sim's developer kit, or put the file next to this program."
                .to_owned(),
            Tone::Warn,
        ),
        SimState::Waiting(reason) => (format!("waiting for the sim: {reason}"), Tone::Warn),
        SimState::Connected { complaint: None } => ("connected".to_owned(), Tone::Good),
        SimState::Connected {
            complaint: Some(number),
        } => (
            format!("connected, but the sim reported error {number}"),
            Tone::Warn,
        ),
    }
}

fn airspeed_text(flight: Option<SimReadings>) -> (String, Tone) {
    match flight {
        Some(flight) => (
            format!("{:.0} knots", flight.airspeed().knots()),
            Tone::Plain,
        ),
        None => ("not known".to_owned(), Tone::Plain),
    }
}

fn autopilot_text(flight: Option<SimReadings>, standing_aside: bool) -> (String, Tone) {
    match flight {
        None => ("not known".to_owned(), Tone::Plain),
        Some(flight) if !flight.autopilot_on() => ("off".to_owned(), Tone::Plain),
        Some(_) if standing_aside => ("on, the stick is ignored".to_owned(), Tone::Warn),
        Some(_) => ("on".to_owned(), Tone::Plain),
    }
}

fn look_text(look: &LookStatus) -> (String, Tone) {
    match look {
        LookStatus::Off => ("off".to_owned(), Tone::Plain),
        LookStatus::Ready => ("ready, click the mouse wheel".to_owned(), Tone::Plain),
        LookStatus::Starting => ("asking the sim for the camera".to_owned(), Tone::Plain),
        LookStatus::Following => ("following the mouse".to_owned(), Tone::Good),
        LookStatus::PausedWindow => (
            "paused: the sim's window is not in front".to_owned(),
            Tone::Plain,
        ),
        LookStatus::PausedSim => ("paused: the sim has the camera".to_owned(), Tone::Plain),
        LookStatus::Impossible(reason) => (format!("not possible: {reason}"), Tone::Warn),
    }
}

fn lever_text(levers: &LeverStatus) -> (String, Tone) {
    match levers {
        LeverStatus::Off => ("off".to_owned(), Tone::Plain),
        LeverStatus::Waiting => ("waiting for the sim".to_owned(), Tone::Plain),
        LeverStatus::NotInCockpit => ("only in the cockpit view".to_owned(), Tone::Plain),
        LeverStatus::Impossible(reason) => (format!("not possible: {reason}"), Tone::Warn),
        LeverStatus::Active => ("on the right stick".to_owned(), Tone::Good),
    }
}

/// A lever position as the sim reports it, in whole percent.
fn lever_percent_text(percent: Option<f32>) -> String {
    match percent {
        Some(percent) => format!("{percent:.0} %"),
        None => "not known".to_owned(),
    }
}

/// A trim position as words, in whole percent of its travel.
fn trim_text(position: Option<TrimPosition>, words: &DirectionWords) -> String {
    match position {
        Some(position) => signed_text(position.percent(), "%", words),
        None => "not known".to_owned(),
    }
}

fn status_row(ui: &mut egui::Ui, name: &str, (text, tone): (String, Tone)) {
    ui.horizontal_wrapped(|ui| {
        ui.label(format!("{name}:"));
        match tone {
            Tone::Good => ui.colored_label(GOOD, text),
            Tone::Warn => ui.colored_label(ui.visuals().warn_fg_color, text),
            Tone::Plain => ui.label(text),
        };
    });
}

fn status_rows(ui: &mut egui::Ui, status: &Status, loop_stopped: bool) {
    status_row(ui, "Controller", controller_text(status.controller()));
    status_row(ui, "Simulator", sim_text(status.sim()));
    status_row(ui, "Airspeed", airspeed_text(status.flight()));
    status_row(
        ui,
        "Autopilot",
        autopilot_text(status.flight(), status.standing_aside()),
    );
    status_row(ui, "Levers", lever_text(status.levers()));
    status_row(ui, "Camera", look_text(status.look()));
    if loop_stopped {
        ui.colored_label(
            ui.visuals().error_fg_color,
            "The program has stopped reading the controller. Please restart it.",
        );
    }
}

/// Where the three trims are, as the sim reports them: a bar and words for each. The
/// bar fills from its middle, to the right for nose up and for right.
fn trim_view(ui: &mut egui::Ui, trim: Option<TrimReadings>) {
    ui.strong("Trim");
    let rows = [
        (
            "Elevator",
            trim.map(TrimReadings::elevator),
            &ELEVATOR_TRIM_WORDS,
        ),
        ("Aileron", trim.map(TrimReadings::aileron), &SIDE_TRIM_WORDS),
        ("Rudder", trim.map(TrimReadings::rudder), &SIDE_TRIM_WORDS),
    ];
    settings_grid("trim").show(ui, |ui| {
        for (name, position, words) in rows {
            ui.label(name);
            ui.horizontal(|ui| {
                centred_bar(ui, position.map_or(0.0, TrimPosition::share));
                ui.label(trim_text(position, words));
            });
            ui.end_row();
        }
    });
}

fn axis_controls(
    ui: &mut egui::Ui,
    title: &str,
    axis: &mut AxisSettings,
    turn: TurnSpeed,
    words: &DirectionWords,
) {
    ui.strong(title);
    settings_grid(title).show(ui, |ui| {
        let mut light = axis.min_speed.percent_per_second();
        let mut full = axis.max_speed.percent_per_second();
        let full_range = MaxSpeed::MIN_PERCENT..=MaxSpeed::MAX_PERCENT;
        if speed_sliders(ui, &mut light, &mut full, full_range) {
            axis.min_speed = MinSpeed::from_percent_per_second(light);
            axis.max_speed = MaxSpeed::from_percent_per_second(full);
        }

        ui.label("Direction");
        ui.checkbox(&mut axis.reverse, "Reverse");
        ui.end_row();

        ui.label("Turning now");
        ui.horizontal(|ui| {
            centred_bar(ui, turn.share_of(axis.max_speed));
            ui.label(signed_text(
                turn.percent_per_second(),
                "% per second",
                words,
            ));
        });
        ui.end_row();
    });
}

/// The two speed rows of a yoke axis or of the levers, in percent per second: the speed
/// at the lightest push and the speed at full stick. Moving one slider past the other
/// takes the other along, so the first is never above the second. `full_range` is the
/// range of the speed at full stick. Returns whether a slider was moved.
fn speed_sliders(
    ui: &mut egui::Ui,
    light: &mut f32,
    full: &mut f32,
    full_range: RangeInclusive<f32>,
) -> bool {
    let mut moved = false;

    ui.label("Speed at light push").on_hover_text(SPEED_HINT);
    let slider = egui::Slider::new(light, 0.0..=*full_range.end())
        .fixed_decimals(0)
        .suffix(" % per second");
    if ui.add(slider).on_hover_text(SPEED_HINT).changed() {
        *full = full.max(*light);
        moved = true;
    }
    ui.end_row();

    ui.label("Speed at full stick").on_hover_text(SPEED_HINT);
    let slider = egui::Slider::new(full, full_range)
        .fixed_decimals(0)
        .suffix(" % per second");
    if ui.add(slider).on_hover_text(SPEED_HINT).changed() {
        *light = light.min(*full);
        moved = true;
    }
    ui.end_row();

    moved
}

/// The settings that are not per axis: dead zone, return, autopilot, rumble.
fn feel_controls(ui: &mut egui::Ui, settings: &mut Settings) {
    settings_grid("feel").show(ui, |ui| {
        ui.label("Dead zone");
        let mut dead_zone = settings.dead_zone.percent();
        let slider = egui::Slider::new(&mut dead_zone, 0.0..=DeadZone::MAX_PERCENT)
            .fixed_decimals(0)
            .suffix(" % of stick travel");
        if ui.add(slider).changed() {
            settings.dead_zone = DeadZone::from_percent(dead_zone);
        }
        ui.end_row();

        ui.label(format!(
            "Return at {:.0} knots",
            ReturnStrength::REFERENCE_KNOTS
        ))
        .on_hover_text(RETURN_HINT);
        let mut back = settings.return_strength.percent_per_second();
        let slider = egui::Slider::new(&mut back, 0.0..=ReturnStrength::MAX_PERCENT)
            .fixed_decimals(0)
            .suffix(" % per second");
        if ui.add(slider).on_hover_text(RETURN_HINT).changed() {
            settings.return_strength = ReturnStrength::from_percent_per_second(back);
        }
        ui.end_row();

        ui.label("Autopilot");
        ui.checkbox(
            &mut settings.autopilot_stand_aside,
            "Ignore the stick while it is on",
        );
        ui.end_row();

        ui.label("Stall rumble");
        ui.horizontal(|ui| {
            let mut rumble = settings.stall_rumble.percent();
            let slider = egui::Slider::new(&mut rumble, 0.0..=100.0)
                .fixed_decimals(0)
                .suffix(" %");
            if ui.add(slider).changed() {
                settings.stall_rumble = RumbleStrength::from_percent(rumble);
            }
            ui.weak("by cable only");
        });
        ui.end_row();
    });
}

/// The levers on the right stick: on or off, how fast they move, and where the sim
/// says they are.
fn lever_controls(ui: &mut egui::Ui, levers: &mut LeverSettings, reported: Option<LeverReadings>) {
    ui.strong("Levers");
    settings_grid("levers").show(ui, |ui| {
        ui.label("Right stick");
        ui.checkbox(
            &mut levers.enabled,
            "Moves the power lever, with R1 the propeller lever",
        );
        ui.end_row();

        let mut light = levers.low_speed.percent_per_second();
        let mut full = levers.high_speed.percent_per_second();
        let full_range = LeverSpeed::MIN_FULL_PERCENT..=LeverSpeed::MAX_PERCENT;
        if speed_sliders(ui, &mut light, &mut full, full_range) {
            levers.low_speed = LeverSpeed::from_percent_per_second(light);
            levers.high_speed = LeverSpeed::from_percent_per_second(full);
        }

        ui.label("Power");
        ui.label(lever_percent_text(
            reported.map(LeverReadings::power_percent),
        ));
        ui.end_row();

        ui.label("Propeller");
        ui.label(lever_percent_text(
            reported.map(LeverReadings::propeller_percent),
        ));
        ui.end_row();
    });
}

/// The camera that follows the mouse: on or off, how much it turns, which way.
fn mouse_controls(ui: &mut egui::Ui, mouse_look: &mut MouseLookSettings) {
    ui.strong("Mouse (experimental)");
    settings_grid("mouse").show(ui, |ui| {
        ui.label("Camera");
        ui.checkbox(
            &mut mouse_look.enabled,
            "Follows the mouse (wheel click switches)",
        );
        ui.end_row();

        ui.label("Sensitivity");
        let mut percent = mouse_look.sensitivity.percent();
        let slider = egui::Slider::new(
            &mut percent,
            Sensitivity::MIN_PERCENT..=Sensitivity::MAX_PERCENT,
        )
        .fixed_decimals(0)
        .suffix(" %");
        if ui.add(slider).changed() {
            mouse_look.sensitivity = Sensitivity::from_percent(percent);
        }
        ui.end_row();

        ui.label("Direction");
        ui.horizontal(|ui| {
            ui.checkbox(&mut mouse_look.reverse_horizontal, "Reverse left/right");
            ui.checkbox(&mut mouse_look.reverse_vertical, "Reverse up/down");
        });
        ui.end_row();
    });
}

/// A bar that fills from its middle: to the left for negative, to the right for
/// positive. `share` is -1.0 to 1.0, and 1.0 fills one half.
fn centred_bar(ui: &mut egui::Ui, share: f32) {
    let (rect, _response) = ui.allocate_exact_size(BAR_SIZE, egui::Sense::hover());
    let painter = ui.painter_at(rect);
    let visuals = ui.visuals();

    painter.rect_filled(rect, 2.0, visuals.extreme_bg_color);
    let middle = rect.center().x;
    let reach = middle + share.clamp(-1.0, 1.0) * rect.width() / 2.0;
    let fill = egui::Rect::from_min_max(
        egui::pos2(middle.min(reach), rect.top()),
        egui::pos2(middle.max(reach), rect.bottom()),
    );
    painter.rect_filled(fill, 0.0, visuals.selection.bg_fill);
    painter.line_segment(
        [rect.center_top(), rect.center_bottom()],
        visuals.widgets.noninteractive.fg_stroke,
    );
}

/// The yoke position as a dot in a box: right is roll right, up is pitch forward.
fn yoke_view(ui: &mut egui::Ui, yoke: Yoke) {
    ui.strong("Yoke position");
    ui.horizontal(|ui| {
        let (rect, _response) = ui.allocate_exact_size(
            egui::vec2(YOKE_BOX_SIDE, YOKE_BOX_SIDE),
            egui::Sense::hover(),
        );
        let painter = ui.painter_at(rect);
        let visuals = ui.visuals();
        let line = visuals.widgets.noninteractive.bg_stroke;

        painter.rect_filled(rect, 4.0, visuals.extreme_bg_color);
        painter.rect_stroke(rect, 4.0, line, egui::StrokeKind::Inside);
        painter.line_segment([rect.center_top(), rect.center_bottom()], line);
        painter.line_segment([rect.left_center(), rect.right_center()], line);

        let reach = YOKE_BOX_SIDE / 2.0 - YOKE_DOT_RADIUS - 2.0;
        let dot =
            rect.center() + egui::vec2(yoke.roll().value() * reach, yoke.pitch().value() * reach);
        painter.circle_filled(dot, YOKE_DOT_RADIUS, visuals.strong_text_color());

        ui.vertical(|ui| {
            ui.label(format!(
                "Roll: {}",
                signed_text(yoke.roll().percent(), "%", &ROLL_WORDS)
            ));
            ui.label(format!(
                "Pitch: {}",
                signed_text(yoke.pitch().percent(), "%", &PITCH_WORDS)
            ));
            ui.add_space(8.0);
            ui.label("Press the left stick to centre the yoke.");
        });
    });
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::rate::Airspeed;

    fn flight(knots: f32, autopilot_on: bool) -> Option<SimReadings> {
        Some(SimReadings::new(
            Airspeed::from_knots(knots),
            autopilot_on,
            false,
            false,
        ))
    }

    #[test]
    fn signed_text_names_the_direction() {
        assert_eq!(
            signed_text(-12.3, "% per second", &ROLL_WORDS),
            "12 % per second left"
        );
        assert_eq!(signed_text(34.0, "%", &ROLL_WORDS), "34 % right");
        assert_eq!(signed_text(-5.0, "%", &PITCH_WORDS), "5 % forward");
        assert_eq!(signed_text(80.6, "%", &PITCH_WORDS), "81 % back");
    }

    fn trim(share: f32) -> Option<TrimPosition> {
        TrimPosition::from_share(share)
    }

    #[test]
    fn a_trim_is_shown_in_whole_percent_with_its_direction() {
        assert_eq!(trim_text(trim(0.123), &ELEVATOR_TRIM_WORDS), "12 % nose up");
        assert_eq!(
            trim_text(trim(-0.4), &ELEVATOR_TRIM_WORDS),
            "40 % nose down"
        );
        assert_eq!(trim_text(trim(0.03), &SIDE_TRIM_WORDS), "3 % right");
        assert_eq!(trim_text(trim(-1.0), &SIDE_TRIM_WORDS), "100 % left");
    }

    #[test]
    fn a_trim_at_rest_is_plain_zero_and_a_missing_one_is_not_known() {
        assert_eq!(trim_text(trim(0.0), &ELEVATOR_TRIM_WORDS), "0 %");
        assert_eq!(trim_text(trim(-0.004), &SIDE_TRIM_WORDS), "0 %");
        assert_eq!(trim_text(None, &ELEVATOR_TRIM_WORDS), "not known");
        assert_eq!(trim_text(None, &SIDE_TRIM_WORDS), "not known");
    }

    #[test]
    fn signed_text_shows_plain_zero_near_rest() {
        assert_eq!(signed_text(0.0, "%", &ROLL_WORDS), "0 %");
        assert_eq!(signed_text(-0.4, "%", &ROLL_WORDS), "0 %");
        assert_eq!(
            signed_text(0.4, "% per second", &PITCH_WORDS),
            "0 % per second"
        );
    }

    #[test]
    fn controller_states_have_their_own_text() {
        assert_eq!(
            controller_text(&ControllerState::Missing),
            ("not found".to_owned(), Tone::Warn)
        );
        assert_eq!(
            controller_text(&ControllerState::Connected(None)),
            ("connected".to_owned(), Tone::Good)
        );
        assert_eq!(
            controller_text(&ControllerState::Connected(Some(Link::Cable))),
            ("connected by cable".to_owned(), Tone::Good)
        );
        assert_eq!(
            controller_text(&ControllerState::Connected(Some(Link::Bluetooth))),
            ("connected by Bluetooth".to_owned(), Tone::Good)
        );
        let (text, tone) = controller_text(&ControllerState::Blocked("access denied".to_owned()));
        assert!(text.contains("access denied"));
        assert_eq!(tone, Tone::Warn);
    }

    #[test]
    fn sim_states_have_their_own_text() {
        assert_eq!(
            sim_text(&SimState::Connected { complaint: None }),
            ("connected".to_owned(), Tone::Good)
        );
        let (complaint, tone) = sim_text(&SimState::Connected { complaint: Some(7) });
        assert!(complaint.contains('7'));
        assert_eq!(tone, Tone::Warn);
        let (waiting, _) = sim_text(&SimState::Waiting("code 0x80004005".to_owned()));
        assert!(waiting.contains("0x80004005"));
        assert!(
            sim_text(&SimState::LibraryMissing)
                .0
                .contains("SimConnect.dll")
        );
        assert!(sim_text(&SimState::WindowsOnly).0.contains("Windows"));
    }

    #[test]
    fn every_state_of_the_mouse_part_has_its_own_text() {
        assert_eq!(look_text(&LookStatus::Off), ("off".to_owned(), Tone::Plain));
        assert!(look_text(&LookStatus::Ready).0.contains("mouse wheel"));
        assert_eq!(look_text(&LookStatus::Ready).1, Tone::Plain);
        assert_eq!(look_text(&LookStatus::Starting).1, Tone::Plain);
        assert_eq!(
            look_text(&LookStatus::Following),
            ("following the mouse".to_owned(), Tone::Good)
        );
        assert!(look_text(&LookStatus::PausedWindow).0.contains("window"));
        assert!(
            look_text(&LookStatus::PausedSim)
                .0
                .contains("sim has the camera")
        );
        let (text, tone) = look_text(&LookStatus::Impossible("too old".to_owned()));
        assert!(text.contains("too old"));
        assert_eq!(tone, Tone::Warn);
    }

    #[test]
    fn every_state_of_the_lever_part_has_its_own_text() {
        assert_eq!(
            lever_text(&LeverStatus::Off),
            ("off".to_owned(), Tone::Plain)
        );
        assert!(lever_text(&LeverStatus::Waiting).0.contains("waiting"));
        assert!(lever_text(&LeverStatus::NotInCockpit).0.contains("cockpit"));
        assert_eq!(lever_text(&LeverStatus::Active).1, Tone::Good);
        let (text, tone) = lever_text(&LeverStatus::Impossible("refused".to_owned()));
        assert!(text.contains("refused"));
        assert_eq!(tone, Tone::Warn);
    }

    #[test]
    fn lever_positions_are_shown_in_whole_percent_or_as_not_known() {
        assert_eq!(lever_percent_text(Some(61.6)), "62 %");
        assert_eq!(lever_percent_text(Some(-30.0)), "-30 %");
        assert_eq!(lever_percent_text(None), "not known");
    }

    #[test]
    fn airspeed_is_shown_in_whole_knots_or_as_not_known() {
        assert_eq!(
            airspeed_text(flight(141.6, false)),
            ("142 knots".to_owned(), Tone::Plain)
        );
        assert_eq!(airspeed_text(None), ("not known".to_owned(), Tone::Plain));
    }

    #[test]
    fn autopilot_line_says_when_the_stick_is_ignored() {
        assert_eq!(
            autopilot_text(None, false),
            ("not known".to_owned(), Tone::Plain)
        );
        assert_eq!(
            autopilot_text(flight(120.0, false), false),
            ("off".to_owned(), Tone::Plain)
        );
        assert_eq!(
            autopilot_text(flight(120.0, true), true),
            ("on, the stick is ignored".to_owned(), Tone::Warn)
        );
        // Autopilot on, but the setting to stand aside is switched off.
        assert_eq!(
            autopilot_text(flight(120.0, true), false),
            ("on".to_owned(), Tone::Plain)
        );
    }
}
