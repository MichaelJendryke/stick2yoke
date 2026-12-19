//! The PS5 controller (DualSense and DualSense Edge): find it, read it, decode its reports.
//!
//! The controller is read directly, next to the sim, which keeps reading it too.
//! By cable it can also be made to rumble. Report layouts as in the Linux kernel
//! driver (`hid-playstation.c`) and in SDL (`SDL_hidapi_ps5.c`).

use std::time::{Duration, Instant};

use hidapi::{HidApi, HidDevice, HidError};

use crate::control::{ControllerPoll, StickSource};
use crate::levers::LeverInput;
use crate::rate::{Deflection, RumbleStrength, Stick};

const SONY_VENDOR_ID: u16 = 0x054C;
const DUALSENSE_PRODUCT_ID: u16 = 0x0CE6;
const DUALSENSE_EDGE_PRODUCT_ID: u16 = 0x0DF2;

/// Report number of the cable report and of the short Bluetooth report.
const REPORT_STANDARD: u8 = 0x01;
/// Report number of the full Bluetooth report.
const REPORT_BLUETOOTH_FULL: u8 = 0x31;
/// A standard report of one of these lengths is the short Bluetooth one (10 bytes,
/// or 78 when Windows pads it). Any other length is the full cable report.
const SHORT_REPORT_LENGTHS: [usize; 2] = [10, 78];
/// Bit of the left stick press in its button byte.
const STICK_PRESS_BIT: u8 = 0x40;
/// Bit of R1 in the same byte.
const R1_BIT: u8 = 0x02;
/// The right stick's two bytes follow the left stick's two: its forward/back byte
/// sits this many bytes after the left stick's.
const RIGHT_STICK_AFTER_LEFT: usize = 2;

/// How long to wait before looking for the controller again.
const RETRY: Duration = Duration::from_secs(1);
/// Most reports read in one poll. Far above what arrives in one round of the loop.
const MAX_REPORTS_PER_POLL: usize = 256;
/// Longest report (Bluetooth, 78 bytes) fits with room to spare.
const BUFFER_SIZE: usize = 128;

/// Report number of the cable report that sets rumble, lights and triggers.
const RUMBLE_REPORT: u8 = 0x02;
/// Length of that report, report number included.
const RUMBLE_REPORT_SIZE: usize = 63;
/// Byte 1 says which parts of the report count. These two bits are "rumble the old
/// way" and "use the motors for rumble". No other bit is set, so lights and triggers
/// stay as they are. Both controller models accept the old way.
const RUMBLE_FLAGS: u8 = 0x01 | 0x02;
/// Bytes of the right and the left motor strength.
const RUMBLE_RIGHT_AT: usize = 3;
const RUMBLE_LEFT_AT: usize = 4;
/// A rumble that is on is written again this often, in case the controller lets it
/// run out.
const RUMBLE_REFRESH: Duration = Duration::from_millis(500);

/// How the controller sends its state.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum ReportKind {
    /// Full report: by cable, or by Bluetooth once another program has asked for it.
    /// It carries motion sensor data, so it arrives all the time, also when nothing
    /// is touched.
    Full,
    /// Short Bluetooth report, the kind Windows itself understands.
    Short,
}

/// How the controller is connected. The report it sends tells.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub enum Link {
    Cable,
    Bluetooth,
}

/// One decoded controller report.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Report {
    stick: Stick,
    kind: ReportKind,
    link: Link,
    levers: LeverInput,
}

impl Report {
    pub fn new(stick: Stick, kind: ReportKind, link: Link) -> Self {
        Self {
            stick,
            kind,
            link,
            levers: LeverInput::REST,
        }
    }

    /// The same report with what the right stick and R1 say for the levers.
    #[must_use]
    pub fn with_levers(mut self, levers: LeverInput) -> Self {
        self.levers = levers;
        self
    }

    /// What the right stick and R1 say for the levers.
    pub fn levers(self) -> LeverInput {
        self.levers
    }

    pub fn stick(self) -> Stick {
        self.stick
    }

    pub fn kind(self) -> ReportKind {
        self.kind
    }

    pub fn link(self) -> Link {
        self.link
    }
}

#[derive(Debug, Clone, Copy, PartialEq, Eq, thiserror::Error)]
pub enum ReportError {
    #[error("the report is empty")]
    Empty,
    #[error("report number {0:#04x} is not a controller state report")]
    UnknownReport(u8),
    #[error("report number {number:#04x} is too short: {length} bytes")]
    TooShort { number: u8, length: usize },
}

/// Where the left stick sits in a report. Byte 0 is the report number.
struct Layout {
    x: usize,
    y: usize,
    buttons: usize,
    kind: ReportKind,
    link: Link,
}

const CABLE_FULL: Layout = Layout {
    x: 1,
    y: 2,
    buttons: 9,
    kind: ReportKind::Full,
    link: Link::Cable,
};
const BLUETOOTH_FULL: Layout = Layout {
    x: 2,
    y: 3,
    buttons: 10,
    kind: ReportKind::Full,
    link: Link::Bluetooth,
};
const BLUETOOTH_SHORT: Layout = Layout {
    x: 1,
    y: 2,
    buttons: 6,
    kind: ReportKind::Short,
    link: Link::Bluetooth,
};

/// Decodes the left stick from one raw report, report number first.
pub fn parse_report(data: &[u8]) -> Result<Report, ReportError> {
    let number = *data.first().ok_or(ReportError::Empty)?;
    let layout = match number {
        REPORT_STANDARD if SHORT_REPORT_LENGTHS.contains(&data.len()) => BLUETOOTH_SHORT,
        REPORT_STANDARD => CABLE_FULL,
        REPORT_BLUETOOTH_FULL => BLUETOOTH_FULL,
        other => return Err(ReportError::UnknownReport(other)),
    };
    let too_short = ReportError::TooShort {
        number,
        length: data.len(),
    };
    let x = *data.get(layout.x).ok_or(too_short)?;
    let y = *data.get(layout.y).ok_or(too_short)?;
    let buttons = *data.get(layout.buttons).ok_or(too_short)?;
    let right_y = *data
        .get(layout.y + RIGHT_STICK_AFTER_LEFT)
        .ok_or(too_short)?;

    let stick = Stick::new(
        Deflection::from_raw(x),
        Deflection::from_raw(y),
        buttons & STICK_PRESS_BIT != 0,
    );
    // The byte counts from fully forward (0) to fully back (255). For the levers
    // forward is the positive direction.
    let forward = Deflection::new(-Deflection::from_raw(right_y).value());
    let levers = LeverInput::new(forward, buttons & R1_BIT != 0);
    Ok(Report::new(stick, layout.kind, layout.link).with_levers(levers))
}

/// The cable report that sets the rumble of both motors and nothing else.
fn rumble_report(strength: RumbleStrength) -> [u8; RUMBLE_REPORT_SIZE] {
    let mut report = [0u8; RUMBLE_REPORT_SIZE];
    report[0] = RUMBLE_REPORT;
    report[1] = RUMBLE_FLAGS;
    report[RUMBLE_RIGHT_AT] = strength.motor_value();
    report[RUMBLE_LEFT_AT] = strength.motor_value();
    report
}

/// The rumble last written to the controller, and when.
#[derive(Debug, Clone, Copy, PartialEq)]
struct RumbleWritten {
    strength: RumbleStrength,
    at: Instant,
}

/// Whether the wanted rumble has to be written now: when it differs from what the
/// controller has, and again every [`RUMBLE_REFRESH`] while it is on.
fn rumble_write_due(wanted: RumbleStrength, written: Option<RumbleWritten>, now: Instant) -> bool {
    let on = wanted.motor_value() != 0;
    match written {
        // Nothing written yet: the controller is quiet, so only "on" needs writing.
        None => on,
        Some(written) => {
            written.strength.motor_value() != wanted.motor_value()
                || (on && now.saturating_duration_since(written.at) >= RUMBLE_REFRESH)
        }
    }
}

#[derive(Debug, thiserror::Error)]
pub enum DualSenseError {
    #[error("the system's controller interface is not available: {0}")]
    Interface(#[source] HidError),
    #[error("no PS5 controller found")]
    NotFound,
    #[error("the PS5 controller could not be opened: {0}")]
    Open(#[source] HidError),
}

fn is_dualsense(vendor_id: u16, product_id: u16) -> bool {
    vendor_id == SONY_VENDOR_ID
        && (product_id == DUALSENSE_PRODUCT_ID || product_id == DUALSENSE_EDGE_PRODUCT_ID)
}

/// Reads every report that has arrived and returns the newest stick state, or `None`
/// when nothing arrived.
fn read_newest(device: &HidDevice, buffer: &mut [u8]) -> Result<Option<Report>, HidError> {
    let mut newest = None;
    for _ in 0..MAX_REPORTS_PER_POLL {
        // A wait time of 0 returns at once when no report is waiting.
        let length = device.read_timeout(buffer, 0)?;
        if length == 0 {
            break;
        }
        // Reports of other kinds are skipped, they carry no stick state.
        if let Some(report) = buffer
            .get(..length)
            .and_then(|data| parse_report(data).ok())
        {
            newest = Some(report);
        }
    }
    Ok(newest)
}

/// The real controller as a [`StickSource`]. Looks for the controller again every
/// second while none is connected.
pub struct DualSenseSource {
    interface: Option<HidApi>,
    device: Option<HidDevice>,
    next_attempt: Instant,
    /// Why the controller was found but could not be used, if that is the case.
    blocked: Option<String>,
    buffer: [u8; BUFFER_SIZE],
    /// How the controller is connected, known from its first report on.
    link: Option<Link>,
    rumble_written: Option<RumbleWritten>,
    /// Set when writing the rumble failed. No more tries until the controller is
    /// connected again.
    rumble_failed: bool,
}

impl DualSenseSource {
    pub fn new(now: Instant) -> Self {
        Self {
            interface: None,
            device: None,
            next_attempt: now,
            blocked: None,
            buffer: [0; BUFFER_SIZE],
            link: None,
            rumble_written: None,
            rumble_failed: false,
        }
    }

    /// Forgets the controller and everything known about it.
    fn let_go(&mut self, now: Instant) {
        self.device = None;
        self.next_attempt = now + RETRY;
        self.blocked = None;
        self.link = None;
        self.rumble_written = None;
        self.rumble_failed = false;
    }

    fn open(&mut self) -> Result<HidDevice, DualSenseError> {
        let interface = match self.interface.as_mut() {
            Some(interface) => {
                // Look again, at Sony devices only.
                interface
                    .reset_devices()
                    .map_err(DualSenseError::Interface)?;
                interface
                    .add_devices(SONY_VENDOR_ID, 0)
                    .map_err(DualSenseError::Interface)?;
                interface
            }
            // Creating the interface lists the connected devices once.
            None => self
                .interface
                .insert(HidApi::new().map_err(DualSenseError::Interface)?),
        };
        let info = interface
            .device_list()
            .find(|info| is_dualsense(info.vendor_id(), info.product_id()))
            .ok_or(DualSenseError::NotFound)?;
        info.open_device(interface).map_err(DualSenseError::Open)
    }

    fn absent(&self) -> ControllerPoll {
        match &self.blocked {
            Some(reason) => ControllerPoll::Blocked(reason.clone()),
            None => ControllerPoll::Missing,
        }
    }
}

impl StickSource for DualSenseSource {
    fn poll(&mut self, now: Instant) -> ControllerPoll {
        if self.device.is_none() {
            if now < self.next_attempt {
                return self.absent();
            }
            self.next_attempt = now + RETRY;
            match self.open() {
                Ok(device) => {
                    self.device = Some(device);
                    self.blocked = None;
                }
                Err(DualSenseError::NotFound) => {
                    self.blocked = None;
                    return self.absent();
                }
                Err(error @ DualSenseError::Interface(_)) => {
                    self.blocked = Some(error.to_string());
                    return self.absent();
                }
                Err(error @ DualSenseError::Open(_)) => {
                    self.blocked = Some(error.to_string());
                    return self.absent();
                }
            }
        }
        let Some(device) = self.device.as_ref() else {
            return self.absent();
        };

        match read_newest(device, &mut self.buffer) {
            Ok(Some(report)) => {
                self.link = Some(report.link());
                ControllerPoll::Report(report)
            }
            Ok(None) => ControllerPoll::Idle,
            Err(_) => {
                // The usual cause is that the controller was unplugged or switched off.
                // The next attempt to open it tells whether it is gone or blocked.
                self.let_go(now);
                ControllerPoll::Missing
            }
        }
    }

    fn rumble(&mut self, strength: RumbleStrength, now: Instant) {
        let Some(device) = self.device.as_ref() else {
            return;
        };
        match self.link {
            Some(Link::Cable) => {}
            // Writing to the controller over Bluetooth could change how it reports,
            // and the sim reads it too. So there is no rumble there.
            Some(Link::Bluetooth) => return,
            None => return,
        }
        if self.rumble_failed || !rumble_write_due(strength, self.rumble_written, now) {
            return;
        }
        match device.write(&rumble_report(strength)) {
            Ok(_) => self.rumble_written = Some(RumbleWritten { strength, at: now }),
            Err(_) => self.rumble_failed = true,
        }
    }
}

impl Drop for DualSenseSource {
    /// A rumble that is on would run on after the program has closed, so it is
    /// switched off here.
    fn drop(&mut self) {
        let (Some(device), Some(written)) = (self.device.as_ref(), self.rumble_written) else {
            return;
        };
        if written.strength.motor_value() != 0 {
            // If this fails the controller is gone or unreachable, and nothing more
            // can be done from here.
            let _ = device.write(&rumble_report(RumbleStrength::OFF));
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// A raw report of `length` bytes with the stick at rest.
    fn raw(number: u8, length: usize, layout: &Layout) -> Vec<u8> {
        let mut data = vec![0u8; length];
        data[0] = number;
        data[layout.x] = 128;
        data[layout.y] = 128;
        data[layout.y + RIGHT_STICK_AFTER_LEFT] = 128;
        data
    }

    #[test]
    fn decodes_the_cable_report() {
        let mut data = raw(REPORT_STANDARD, 64, &CABLE_FULL);
        data[1] = 255;
        data[2] = 0;

        let report = parse_report(&data).expect("a 64 byte cable report is valid");

        assert_eq!(report.kind(), ReportKind::Full);
        assert_eq!(report.stick().x().value(), 1.0);
        assert_eq!(report.stick().y().value(), -1.0);
        assert!(!report.stick().pressed());
    }

    #[test]
    fn decodes_the_stick_press_in_the_cable_report() {
        let mut data = raw(REPORT_STANDARD, 64, &CABLE_FULL);
        data[9] = STICK_PRESS_BIT;

        let report = parse_report(&data).expect("a 64 byte cable report is valid");

        assert!(report.stick().pressed());
        assert_eq!(report.stick().x(), Deflection::REST);
    }

    #[test]
    fn other_buttons_are_not_a_stick_press() {
        let mut data = raw(REPORT_STANDARD, 64, &CABLE_FULL);
        data[9] = !STICK_PRESS_BIT;
        data[8] = 0xFF;
        data[10] = 0xFF;

        let report = parse_report(&data).expect("a 64 byte cable report is valid");

        assert!(!report.stick().pressed());
    }

    #[test]
    fn decodes_the_full_bluetooth_report() {
        let mut data = raw(REPORT_BLUETOOTH_FULL, 78, &BLUETOOTH_FULL);
        data[2] = 0;
        data[3] = 255;
        data[10] = STICK_PRESS_BIT;

        let report = parse_report(&data).expect("a 78 byte Bluetooth report is valid");

        assert_eq!(report.kind(), ReportKind::Full);
        assert_eq!(report.stick().x().value(), -1.0);
        assert_eq!(report.stick().y().value(), 1.0);
        assert!(report.stick().pressed());
    }

    #[test]
    fn decodes_the_short_bluetooth_report() {
        let mut data = raw(REPORT_STANDARD, 10, &BLUETOOTH_SHORT);
        data[1] = 255;
        data[6] = STICK_PRESS_BIT;

        let report = parse_report(&data).expect("a 10 byte short report is valid");

        assert_eq!(report.kind(), ReportKind::Short);
        assert_eq!(report.stick().x().value(), 1.0);
        assert_eq!(report.stick().y(), Deflection::REST);
        assert!(report.stick().pressed());
    }

    #[test]
    fn a_padded_short_report_is_still_the_short_one() {
        let mut data = raw(REPORT_STANDARD, 78, &BLUETOOTH_SHORT);
        data[6] = STICK_PRESS_BIT;
        // In the full cable layout this byte would be the press. Here it is not.
        data[9] = 0;

        let report = parse_report(&data).expect("a padded short report is valid");

        assert_eq!(report.kind(), ReportKind::Short);
        assert!(report.stick().pressed());
    }

    #[test]
    fn rejects_what_is_not_a_state_report() {
        assert_eq!(parse_report(&[]), Err(ReportError::Empty));
        assert_eq!(
            parse_report(&[0x05, 1, 2, 3]),
            Err(ReportError::UnknownReport(0x05))
        );
        assert_eq!(
            parse_report(&[REPORT_STANDARD, 128, 128]),
            Err(ReportError::TooShort {
                number: REPORT_STANDARD,
                length: 3
            })
        );
        assert_eq!(
            parse_report(&[REPORT_BLUETOOTH_FULL, 0, 128, 128]),
            Err(ReportError::TooShort {
                number: REPORT_BLUETOOTH_FULL,
                length: 4
            })
        );
    }

    #[test]
    fn recognises_both_controller_models_only() {
        assert!(is_dualsense(0x054C, 0x0CE6));
        assert!(is_dualsense(0x054C, 0x0DF2));
        assert!(!is_dualsense(0x054C, 0x09CC));
        assert!(!is_dualsense(0x045E, 0x0CE6));
    }

    #[test]
    fn decodes_the_right_stick_and_r1_in_every_report_kind() {
        // The right stick's forward/back byte: cable 4, Bluetooth full 5, short 4.
        // R1 shares the byte of the left stick press: cable 9, Bluetooth full 10, short 6.
        let mut cable = raw(REPORT_STANDARD, 64, &CABLE_FULL);
        cable[4] = 0;
        cable[9] = R1_BIT;
        let mut bluetooth_full = raw(REPORT_BLUETOOTH_FULL, 78, &BLUETOOTH_FULL);
        bluetooth_full[5] = 0;
        bluetooth_full[10] = R1_BIT;
        let mut bluetooth_short = raw(REPORT_STANDARD, 10, &BLUETOOTH_SHORT);
        bluetooth_short[4] = 0;
        bluetooth_short[6] = R1_BIT;

        for data in [&cable, &bluetooth_full, &bluetooth_short] {
            let report = parse_report(data).expect("a valid report");
            // Byte 0 is the stick fully forward.
            assert_eq!(report.levers().push().value(), 1.0);
            assert!(report.levers().r1_held());
            assert!(!report.stick().pressed());
            assert_eq!(report.stick().y(), Deflection::REST);
        }
    }

    #[test]
    fn the_right_stick_pulled_back_is_negative_and_at_rest_zero() {
        let mut back = raw(REPORT_STANDARD, 64, &CABLE_FULL);
        back[4] = 255;
        let mut rest = raw(REPORT_STANDARD, 64, &CABLE_FULL);
        rest[4] = 128;
        // The left stick press is not R1.
        rest[9] = STICK_PRESS_BIT;

        let back = parse_report(&back).expect("a 64 byte cable report is valid");
        let rest = parse_report(&rest).expect("a 64 byte cable report is valid");

        assert_eq!(back.levers().push().value(), -1.0);
        assert!(!back.levers().r1_held());
        assert_eq!(rest.levers().push(), Deflection::REST);
        assert!(!rest.levers().r1_held());
        assert!(rest.stick().pressed());
    }

    #[test]
    fn the_report_tells_cable_from_bluetooth() {
        let cable = raw(REPORT_STANDARD, 64, &CABLE_FULL);
        let bluetooth_full = raw(REPORT_BLUETOOTH_FULL, 78, &BLUETOOTH_FULL);
        let bluetooth_short = raw(REPORT_STANDARD, 10, &BLUETOOTH_SHORT);
        let bluetooth_padded = raw(REPORT_STANDARD, 78, &BLUETOOTH_SHORT);

        let link = |data: &[u8]| parse_report(data).map(Report::link);

        assert_eq!(link(&cable), Ok(Link::Cable));
        assert_eq!(link(&bluetooth_full), Ok(Link::Bluetooth));
        assert_eq!(link(&bluetooth_short), Ok(Link::Bluetooth));
        assert_eq!(link(&bluetooth_padded), Ok(Link::Bluetooth));
    }

    #[test]
    fn the_rumble_report_sets_both_motors_and_nothing_else() {
        let report = rumble_report(RumbleStrength::from_percent(50.0));

        assert_eq!(report.len(), 63);
        assert_eq!(report[0], 0x02);
        assert_eq!(report[1], 0x03);
        assert_eq!(report[3], 128);
        assert_eq!(report[4], 128);
        let others = report
            .iter()
            .enumerate()
            .filter(|(index, _)| ![0, 1, 3, 4].contains(index))
            .all(|(_, byte)| *byte == 0);
        assert!(others);
    }

    #[test]
    fn the_rumble_stop_report_has_both_motors_at_zero() {
        let report = rumble_report(RumbleStrength::OFF);

        assert_eq!(report[1], 0x03);
        assert_eq!(report[3], 0);
        assert_eq!(report[4], 0);
    }

    #[test]
    fn rumble_is_written_when_it_changes() {
        let now = Instant::now();
        let half = RumbleStrength::from_percent(50.0);
        let full = RumbleStrength::from_percent(100.0);
        let written_half = Some(RumbleWritten {
            strength: half,
            at: now,
        });

        // A quiet controller needs no "off".
        assert!(!rumble_write_due(RumbleStrength::OFF, None, now));
        assert!(rumble_write_due(half, None, now));
        assert!(!rumble_write_due(half, written_half, now));
        assert!(rumble_write_due(full, written_half, now));
        assert!(rumble_write_due(RumbleStrength::OFF, written_half, now));
    }

    #[test]
    fn rumble_that_is_on_is_written_again_after_a_while() {
        let start = Instant::now();
        let half = RumbleStrength::from_percent(50.0);
        let written_half = Some(RumbleWritten {
            strength: half,
            at: start,
        });
        let written_off = Some(RumbleWritten {
            strength: RumbleStrength::OFF,
            at: start,
        });

        assert!(!rumble_write_due(
            half,
            written_half,
            start + Duration::from_millis(400)
        ));
        assert!(rumble_write_due(half, written_half, start + RUMBLE_REFRESH));
        // A rumble that is off stays off without being written again.
        assert!(!rumble_write_due(
            RumbleStrength::OFF,
            written_off,
            start + Duration::from_secs(60)
        ));
    }
}
