//! The cursor and the sim's window on the screen, for the camera that follows the mouse.
//!
//! On Windows these are plain calls into the system. Elsewhere, and in tests, a
//! stand-in is used.

/// The sim's window titles start with this.
#[cfg(any(windows, test))]
const SIM_WINDOW_TITLE: &str = "Microsoft Flight Simulator";

/// The sim's window on the screen: the middle of its inner area and that area's
/// width, in pixels of the screen.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct SimWindow {
    centre: (i32, i32),
    width: i32,
}

impl SimWindow {
    /// `None` for a window with no width, as when it is minimised.
    pub fn new(centre: (i32, i32), width: i32) -> Option<Self> {
        if width <= 0 {
            return None;
        }
        Some(Self { centre, width })
    }

    pub fn centre(self) -> (i32, i32) {
        self.centre
    }

    pub fn width(self) -> i32 {
        self.width
    }
}

/// The cursor and the window in front.
pub trait Pointer {
    /// The sim's window, if it is the window in front right now.
    fn sim_window_in_front(&mut self) -> Option<SimWindow>;

    /// Where the cursor is on the screen.
    fn cursor(&mut self) -> Option<(i32, i32)>;

    /// Puts the cursor at a place on the screen.
    fn move_cursor(&mut self, to: (i32, i32));

    /// Whether the mouse wheel is pressed down right now (the middle button).
    fn wheel_pressed(&mut self) -> bool;
}

#[cfg(any(windows, test))]
fn is_sim_title(title: &str) -> bool {
    title.starts_with(SIM_WINDOW_TITLE)
}

#[cfg(windows)]
pub use windows::SystemPointer;

#[cfg(not(windows))]
pub use other::SystemPointer;

#[cfg(windows)]
mod windows {
    use windows_sys::Win32::Foundation::{POINT, RECT};
    use windows_sys::Win32::Graphics::Gdi::ClientToScreen;
    use windows_sys::Win32::UI::Input::KeyboardAndMouse::{GetAsyncKeyState, VK_MBUTTON};
    use windows_sys::Win32::UI::WindowsAndMessaging::{
        GetClientRect, GetCursorPos, GetForegroundWindow, GetWindowTextW, SetCursorPos,
    };

    use super::{Pointer, SimWindow, is_sim_title};

    /// Longest window title that is read. The sim's title is far shorter.
    const TITLE_LENGTH: usize = 128;

    /// The real cursor and windows.
    #[derive(Debug, Default)]
    pub struct SystemPointer;

    impl Pointer for SystemPointer {
        fn sim_window_in_front(&mut self) -> Option<SimWindow> {
            // SAFETY: takes no arguments and returns a window handle or null.
            let window = unsafe { GetForegroundWindow() };
            if window.is_null() {
                return None;
            }

            let mut title = [0u16; TITLE_LENGTH];
            // SAFETY: the buffer is valid for `TITLE_LENGTH` characters, and that
            // length is what is passed. The handle is only looked up by the system.
            let length = unsafe { GetWindowTextW(window, title.as_mut_ptr(), TITLE_LENGTH as i32) };
            let length = usize::try_from(length).ok()?;
            let title = String::from_utf16_lossy(title.get(..length)?);
            if !is_sim_title(&title) {
                return None;
            }

            let mut area = RECT {
                left: 0,
                top: 0,
                right: 0,
                bottom: 0,
            };
            // SAFETY: `area` is a valid place for the result.
            if unsafe { GetClientRect(window, &mut area) } == 0 {
                return None;
            }
            // The middle of the inner area, first measured from that area's corner.
            let mut centre = POINT {
                x: (area.right - area.left) / 2,
                y: (area.bottom - area.top) / 2,
            };
            // SAFETY: `centre` is a valid point, which the call turns into a place
            // on the screen.
            if unsafe { ClientToScreen(window, &mut centre) } == 0 {
                return None;
            }
            SimWindow::new((centre.x, centre.y), area.right - area.left)
        }

        fn cursor(&mut self) -> Option<(i32, i32)> {
            let mut place = POINT { x: 0, y: 0 };
            // SAFETY: `place` is a valid place for the result.
            if unsafe { GetCursorPos(&mut place) } == 0 {
                return None;
            }
            Some((place.x, place.y))
        }

        fn move_cursor(&mut self, to: (i32, i32)) {
            // SAFETY: takes two plain numbers. If it fails the cursor stays where it
            // is, and the next round tries again.
            let _ = unsafe { SetCursorPos(to.0, to.1) };
        }

        fn wheel_pressed(&mut self) -> bool {
            // SAFETY: takes the number of a button and returns its state. A negative
            // result means that the button is down right now.
            unsafe { GetAsyncKeyState(i32::from(VK_MBUTTON)) < 0 }
        }
    }
}

#[cfg(not(windows))]
mod other {
    use super::{Pointer, SimWindow};

    /// Stand-in on systems other than Windows: the sim's window is never in front,
    /// the cursor is never touched, and the wheel never counts as pressed.
    #[derive(Debug, Default)]
    pub struct SystemPointer;

    impl Pointer for SystemPointer {
        fn sim_window_in_front(&mut self) -> Option<SimWindow> {
            None
        }

        fn cursor(&mut self) -> Option<(i32, i32)> {
            None
        }

        fn move_cursor(&mut self, _to: (i32, i32)) {}

        fn wheel_pressed(&mut self) -> bool {
            false
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn the_sims_window_is_known_by_its_title() {
        assert!(is_sim_title("Microsoft Flight Simulator 2024 - 1.7.35.0"));
        assert!(is_sim_title("Microsoft Flight Simulator"));
        assert!(!is_sim_title("stick2yoke"));
        assert!(!is_sim_title("Forum - Microsoft Flight Simulator"));
        assert!(!is_sim_title(""));
    }

    #[test]
    fn a_window_without_width_is_no_window_to_work_in() {
        assert_eq!(SimWindow::new((10, 10), 0), None);
        assert_eq!(SimWindow::new((10, 10), -5), None);
        let window = SimWindow::new((960, 540), 1920).expect("a normal window");
        assert_eq!(window.centre(), (960, 540));
        assert_eq!(window.width(), 1920);
    }
}
