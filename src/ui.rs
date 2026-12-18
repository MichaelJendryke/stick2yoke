//! The window: status of controller and sim, the settings, and a live view of the
//! turning speed and the yoke position.
//!
//! The window only shows what the loop reports and edits the settings. It does not
//! move the yoke itself.

use std::sync::Arc;
use std::time::{Duration, Instant};

use eframe::egui;

use crate::control::{ControllerState, Shared, Status};
use crate::rate::{AxisSettings, DeadZone, MaxSpeed, Settings, TurnSpeed, Yoke};
use crate::simlink::SimState;

/// Name of the program: window title and name of the folder the settings are kept in.
pub const APP_NAME: &str = "stick2yoke";

/// Time between two redraws, so the live view moves without any input.
const REFRESH: Duration = Duration::from_millis(33);
/// The loop reports 100 times a second. Silence for this long means it has stopped.
const LOOP_STOPPED_AFTER: Duration = Duration::from_secs(1);

const BAR_SIZE: egui::Vec2 = egui::vec2(150.0, 16.0);
/// Width of the column with the row names, the same in every block so the sliders line up.
const NAME_COLUMN: f32 = 110.0;
const YOKE_BOX_SIDE: f32 = 150.0;
const YOKE_DOT_RADIUS: f32 = 6.0;

const GOOD: egui::Color32 = egui::Color32::from_rgb(90, 190, 110);

pub struct App {
    shared: Arc<Shared>,
    settings: Settings,
}

impl App {
    /// Loads the settings of the last run, if any, and hands them to the loop.
    pub fn new(context: &eframe::CreationContext<'_>, shared: Arc<Shared>) -> Self {
        let settings = context
            .storage
            .and_then(|storage| eframe::get_value::<Settings>(storage, eframe::APP_KEY))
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
pub fn draw(ui: &mut egui::Ui, status: &Status, settings: &mut Settings, loop_stopped: bool) {
    egui::CentralPanel::default().show(ui, |ui| {
        // Sliders as wide as the speed bars below them.
        ui.spacing_mut().slider_width = BAR_SIZE.x;

        status_rows(ui, status, loop_stopped);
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
        dead_zone_control(ui, &mut settings.dead_zone);
        ui.separator();
        yoke_view(ui, status.yoke());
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

fn controller_text(state: &ControllerState) -> (String, bool) {
    match state {
        ControllerState::Missing => ("not found".to_owned(), false),
        ControllerState::Blocked(reason) => (format!("found, but not usable: {reason}"), false),
        ControllerState::Connected => ("connected".to_owned(), true),
    }
}

fn sim_text(state: &SimState) -> (String, bool) {
    match state {
        SimState::WindowsOnly => ("this build cannot reach the sim (Windows only)".to_owned(), false),
        SimState::LibraryMissing => (
            "SimConnect.dll not found. Install the sim's developer kit, or put the file next to this program."
                .to_owned(),
            false,
        ),
        SimState::Waiting(reason) => (format!("waiting for the sim: {reason}"), false),
        SimState::Connected { complaint: None } => ("connected".to_owned(), true),
        SimState::Connected {
            complaint: Some(number),
        } => (
            format!("connected, but the sim reported error {number}"),
            false,
        ),
    }
}

fn status_row(ui: &mut egui::Ui, name: &str, (text, good): (String, bool)) {
    ui.horizontal_wrapped(|ui| {
        ui.label(format!("{name}:"));
        let colour = if good {
            GOOD
        } else {
            ui.visuals().warn_fg_color
        };
        ui.colored_label(colour, text);
    });
}

fn status_rows(ui: &mut egui::Ui, status: &Status, loop_stopped: bool) {
    status_row(ui, "Controller", controller_text(status.controller()));
    status_row(ui, "Simulator", sim_text(status.sim()));
    if loop_stopped {
        ui.colored_label(
            ui.visuals().error_fg_color,
            "The program has stopped reading the controller. Please restart it.",
        );
    }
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
        ui.label("Speed at full stick");
        let mut percent = axis.max_speed.percent_per_second();
        let slider = egui::Slider::new(&mut percent, MaxSpeed::MIN_PERCENT..=MaxSpeed::MAX_PERCENT)
            .fixed_decimals(0)
            .suffix(" % per second");
        if ui.add(slider).changed() {
            axis.max_speed = MaxSpeed::from_percent_per_second(percent);
        }
        ui.end_row();

        ui.label("Direction");
        ui.checkbox(&mut axis.reverse, "Reverse");
        ui.end_row();

        ui.label("Turning now");
        ui.horizontal(|ui| {
            speed_bar(ui, turn.share_of(axis.max_speed));
            ui.label(signed_text(
                turn.percent_per_second(),
                "% per second",
                words,
            ));
        });
        ui.end_row();
    });
}

fn dead_zone_control(ui: &mut egui::Ui, dead_zone: &mut DeadZone) {
    settings_grid("dead zone").show(ui, |ui| {
        ui.label("Dead zone");
        let mut percent = dead_zone.percent();
        let slider = egui::Slider::new(&mut percent, 0.0..=DeadZone::MAX_PERCENT)
            .fixed_decimals(0)
            .suffix(" % of stick travel");
        if ui.add(slider).changed() {
            *dead_zone = DeadZone::from_percent(percent);
        }
        ui.end_row();
    });
}

/// A bar that fills from its middle: to the left for negative, to the right for
/// positive. `share` is -1.0 to 1.0, full stick fills one half.
fn speed_bar(ui: &mut egui::Ui, share: f32) {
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
            ("not found".to_owned(), false)
        );
        assert_eq!(
            controller_text(&ControllerState::Connected),
            ("connected".to_owned(), true)
        );
        let (text, good) = controller_text(&ControllerState::Blocked("access denied".to_owned()));
        assert!(text.contains("access denied"));
        assert!(!good);
    }

    #[test]
    fn sim_states_have_their_own_text() {
        assert_eq!(
            sim_text(&SimState::Connected { complaint: None }),
            ("connected".to_owned(), true)
        );
        let (complaint, good) = sim_text(&SimState::Connected { complaint: Some(7) });
        assert!(complaint.contains('7'));
        assert!(!good);
        let (waiting, _) = sim_text(&SimState::Waiting("code 0x80004005".to_owned()));
        assert!(waiting.contains("0x80004005"));
        assert!(
            sim_text(&SimState::LibraryMissing)
                .0
                .contains("SimConnect.dll")
        );
        assert!(sim_text(&SimState::WindowsOnly).0.contains("Windows"));
    }
}
