//! stick2yoke: the left stick of a PS5 controller sets the turning speed of the yoke
//! in Microsoft Flight Simulator 2024, instead of its position.
//!
//! - [`rate`]: the maths, from stick deflection to yoke position
//! - [`dualsense`]: reading the PS5 controller
//! - [`simlink`]: sending the yoke position to the simulator
//! - [`levers`]: the power and propeller levers on the right stick
//! - [`trim`]: where the three trims are, for the window
//! - [`look`] and [`mouse`]: the camera that follows the mouse (experimental)
//! - [`control`]: the background loop that ties them together
//! - [`ui`]: the window

pub mod control;
pub mod dualsense;
pub mod levers;
pub mod look;
pub mod mouse;
pub mod rate;
pub mod simlink;
pub mod trim;
pub mod ui;
