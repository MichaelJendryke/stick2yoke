//! The PS5 controller (DualSense and DualSense Edge): find it, read it, decode its reports.
//!
//! The controller is read directly, next to the sim, which keeps reading it too.
//! Report layout as in the Linux kernel driver (`hid-playstation.c`) and in SDL
//! (`SDL_hidapi_ps5.c`).

use std::time::{Duration, Instant};

use hidapi::{HidApi, HidDevice, HidError};

use crate::control::{ControllerPoll, StickSource};
use crate::rate::{Deflection, Stick};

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

/// How long to wait before looking for the controller again.
const RETRY: Duration = Duration::from_secs(1);
/// Most reports read in one poll. Far above what arrives in one round of the loop.
const MAX_REPORTS_PER_POLL: usize = 256;
/// Longest report (Bluetooth, 78 bytes) fits with room to spare.
const BUFFER_SIZE: usize = 128;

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

/// One decoded controller report.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct Report {
    stick: Stick,
    kind: ReportKind,
}

impl Report {
    pub fn new(stick: Stick, kind: ReportKind) -> Self {
        Self { stick, kind }
    }

    pub fn stick(self) -> Stick {
        self.stick
    }

    pub fn kind(self) -> ReportKind {
        self.kind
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
}

const CABLE_FULL: Layout = Layout {
    x: 1,
    y: 2,
    buttons: 9,
    kind: ReportKind::Full,
};
const BLUETOOTH_FULL: Layout = Layout {
    x: 2,
    y: 3,
    buttons: 10,
    kind: ReportKind::Full,
};
const BLUETOOTH_SHORT: Layout = Layout {
    x: 1,
    y: 2,
    buttons: 6,
    kind: ReportKind::Short,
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

    let stick = Stick::new(
        Deflection::from_raw(x),
        Deflection::from_raw(y),
        buttons & STICK_PRESS_BIT != 0,
    );
    Ok(Report::new(stick, layout.kind))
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
}

impl DualSenseSource {
    pub fn new(now: Instant) -> Self {
        Self {
            interface: None,
            device: None,
            next_attempt: now,
            blocked: None,
            buffer: [0; BUFFER_SIZE],
        }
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
            Ok(Some(report)) => ControllerPoll::Report(report),
            Ok(None) => ControllerPoll::Idle,
            Err(_) => {
                // The usual cause is that the controller was unplugged or switched off.
                // The next attempt to open it tells whether it is gone or blocked.
                self.device = None;
                self.next_attempt = now + RETRY;
                self.blocked = None;
                ControllerPoll::Missing
            }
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
}
