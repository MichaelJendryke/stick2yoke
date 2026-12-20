//! Where the three trims are, as the sim reports them.
//!
//! Display only: this program reads the trims and never moves them.

/// Where a trim is: a share of its travel from -1.0 to 1.0, with 0.0 as no trim.
///
/// For the elevator trim, positive is nose up. For the aileron and the rudder trim,
/// positive is to the right.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrimPosition(f32);

impl TrimPosition {
    /// From the share of travel the sim reports, limited to the ends of the travel.
    /// Something that is not a number gives nothing to show.
    pub fn from_share(share: f32) -> Option<Self> {
        if share.is_nan() {
            return None;
        }
        Some(Self(share.clamp(-1.0, 1.0)))
    }

    pub fn share(self) -> f32 {
        self.0
    }

    pub fn percent(self) -> f32 {
        self.0 * 100.0
    }
}

/// Where the elevator, the aileron and the rudder trim are.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct TrimReadings {
    elevator: TrimPosition,
    aileron: TrimPosition,
    rudder: TrimPosition,
}

impl TrimReadings {
    pub fn new(elevator: TrimPosition, aileron: TrimPosition, rudder: TrimPosition) -> Self {
        Self {
            elevator,
            aileron,
            rudder,
        }
    }

    pub fn elevator(self) -> TrimPosition {
        self.elevator
    }

    pub fn aileron(self) -> TrimPosition {
        self.aileron
    }

    pub fn rudder(self) -> TrimPosition {
        self.rudder
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn position(share: f32) -> TrimPosition {
        TrimPosition::from_share(share).expect("a number is a trim position")
    }

    #[test]
    fn a_trim_position_keeps_its_sign_and_is_shown_in_percent() {
        assert_eq!(position(0.25).share(), 0.25);
        assert_eq!(position(0.25).percent(), 25.0);
        assert_eq!(position(-0.5).percent(), -50.0);
        assert_eq!(position(0.0).percent(), 0.0);
    }

    #[test]
    fn a_trim_position_stays_within_the_travel() {
        assert_eq!(position(1.7).share(), 1.0);
        assert_eq!(position(-3.0).share(), -1.0);
        assert_eq!(position(f32::INFINITY).share(), 1.0);
    }

    #[test]
    fn something_that_is_not_a_number_is_no_trim_position() {
        assert_eq!(TrimPosition::from_share(f32::NAN), None);
    }

    #[test]
    fn the_readings_keep_the_three_trims_apart() {
        let readings = TrimReadings::new(position(0.1), position(-0.2), position(0.3));

        assert_eq!(readings.elevator(), position(0.1));
        assert_eq!(readings.aileron(), position(-0.2));
        assert_eq!(readings.rudder(), position(0.3));
    }
}
