//! The link to the simulator through `SimConnect.dll`, the sim's official interface
//! for outside programs.
//!
//! Three things go over it:
//! - The yoke position goes to the sim's two standard axis inputs, `AXIS_AILERONS_SET`
//!   and `AXIS_ELEVATOR_SET`, the same two a joystick assignment feeds.
//! - Four values come back every drawn frame: airspeed, autopilot on, stall warning,
//!   on ground.
//! - For the levers on the right stick: the power and propeller lever positions come
//!   back every frame and are set through `THROTTLE_SET` and `PROP_PITCH1_SET` to
//!   `PROP_PITCH4_SET`. The sim's camera state says whether the cockpit is shown.
//! - For the camera that follows the mouse: the sim's add-on camera is taken, placed
//!   and handed back. Those functions are newer and marked as beta by the sim's
//!   makers, so they are looked up on their own. Without them the rest still works.
//!
//! `SimConnect.dll` is not part of this program. It comes with the sim's developer kit
//! and is loaded when the program runs.

use crate::rate::Airspeed;

/// State of the link to the sim, shown in the window.
#[derive(Debug, Clone, PartialEq, Eq)]
pub enum SimState {
    /// This build runs on a system other than Windows and cannot reach the sim.
    WindowsOnly,
    /// `SimConnect.dll` was not found in any of the places it is looked for.
    LibraryMissing,
    /// Not connected. The text says why the last attempt failed.
    Waiting(String),
    /// Connected. `complaint` is the number of the last error the sim reported back,
    /// if any.
    Connected { complaint: Option<u32> },
}

impl SimState {
    pub fn is_connected(&self) -> bool {
        match self {
            SimState::WindowsOnly => false,
            SimState::LibraryMissing => false,
            SimState::Waiting(_) => false,
            SimState::Connected { complaint: _ } => true,
        }
    }
}

/// What the sim says about the flight right now.
#[derive(Debug, Clone, Copy, PartialEq)]
pub struct SimReadings {
    airspeed: Airspeed,
    autopilot_on: bool,
    stall_warning: bool,
    on_ground: bool,
}

impl SimReadings {
    pub fn new(
        airspeed: Airspeed,
        autopilot_on: bool,
        stall_warning: bool,
        on_ground: bool,
    ) -> Self {
        Self {
            airspeed,
            autopilot_on,
            stall_warning,
            on_ground,
        }
    }

    /// Indicated airspeed.
    pub fn airspeed(self) -> Airspeed {
        self.airspeed
    }

    pub fn autopilot_on(self) -> bool {
        self.autopilot_on
    }

    pub fn stall_warning(self) -> bool {
        self.stall_warning
    }

    pub fn on_ground(self) -> bool {
        self.on_ground
    }
}

#[derive(Debug, thiserror::Error)]
pub enum SimLinkError {
    #[error("not connected to the simulator")]
    NotConnected,
    #[cfg(windows)]
    #[error("SimConnect.dll was not found")]
    LibraryMissing,
    #[cfg(windows)]
    #[error("{} could not be loaded: {source}", path.display())]
    LibraryLoad {
        path: std::path::PathBuf,
        #[source]
        source: libloading::Error,
    },
    #[cfg(windows)]
    #[error("SimConnect.dll has no function {name}: {source}")]
    MissingFunction {
        name: &'static str,
        #[source]
        source: libloading::Error,
    },
    #[cfg(windows)]
    #[error("the simulator is not running or did not accept the connection (code {0:#010x})")]
    Open(i32),
    #[cfg(windows)]
    #[error("the simulator did not accept the input {name} (code {code:#010x})")]
    MapInput { name: &'static str, code: i32 },
    #[cfg(windows)]
    #[error("the simulator did not accept the request for {name} (code {code:#010x})")]
    RequestValue { name: &'static str, code: i32 },
    #[cfg(windows)]
    #[error("sending to the simulator failed (code {0:#010x})")]
    Transmit(i32),
}

/// Decoding of the messages the sim sends. Plain byte work, so it is tested on every
/// system, while only the Windows build uses it.
#[cfg(any(windows, test))]
mod message {
    use super::SimReadings;
    use crate::levers::LeverReadings;
    use crate::look::{CAMERA_BLOCK_SIZE, CameraLink, CameraSeat};
    use crate::rate::Airspeed;
    use crate::trim::{TrimPosition, TrimReadings};

    // Message numbers from `SimConnect.h` of the developer kit (`SIMCONNECT_RECV_ID`).
    /// `SIMCONNECT_RECV_ID_EXCEPTION`: the sim reports an error.
    const ID_EXCEPTION: u32 = 1;
    /// `SIMCONNECT_RECV_ID_QUIT`: the sim is closing.
    const ID_QUIT: u32 = 3;
    /// `SIMCONNECT_RECV_ID_SIMOBJECT_DATA`: values this program asked for.
    const ID_VALUES: u32 = 8;
    /// `SIMCONNECT_RECV_ID_CAMERA_DATA`: where a camera sits, the answer to a question.
    const ID_CAMERA_DATA: u32 = 40;
    /// `SIMCONNECT_RECV_ID_CAMERA_STATUS`: who has the add-on camera.
    const ID_CAMERA_STATUS: u32 = 41;

    // Every message starts with three 4-byte numbers: size, version, message number
    // (`SIMCONNECT_RECV`). All numbers are little-endian.
    const ID_AT: usize = 8;
    /// The error number in an error message (`SIMCONNECT_RECV_EXCEPTION`).
    const EXCEPTION_AT: usize = 12;
    /// The request number in a values message (`SIMCONNECT_RECV_SIMOBJECT_DATA`): the
    /// first of seven 4-byte fields after the start.
    const REQUEST_AT: usize = 12;
    /// The values follow those seven fields.
    const VALUES_AT: usize = 40;
    /// The block of camera settings in a camera data message
    /// (`SIMCONNECT_RECV_CAMERA_DATA`).
    const CAMERA_BLOCK_AT: usize = 12;
    /// Who has the camera, and whether the sim moves it itself, in a camera status
    /// message (`SIMCONNECT_RECV_CAMERA_STATUS`).
    const CAMERA_OWNER_AT: usize = 12;
    const CAMERA_SIM_CONTROLLED_AT: usize = 16;

    // Who has the add-on camera (`SIMCONNECT_CAMERA_AVAILABILITY`).
    const OWNER_NOBODY: u32 = 0;
    const OWNER_THIS_PROGRAM: u32 = 1;
    const OWNER_ANOTHER_ADD_ON: u32 = 2;
    const OWNER_SWITCHED_OFF: u32 = 3;

    /// The number this program gives its request for the flight values.
    pub const READINGS_REQUEST: u32 = 1;
    /// The number this program gives its request for the sim's camera state.
    pub const CAMERA_STATE_REQUEST: u32 = 2;
    /// The number this program gives its request for the lever positions.
    pub const LEVERS_REQUEST: u32 = 3;
    /// The number this program gives its request for the trim positions.
    pub const TRIM_REQUEST: u32 = 4;
    /// `SIMCONNECT_EXCEPTION_CAMERA_API`: the sim refuses something about the camera.
    pub const COMPLAINT_CAMERA: u32 = 46;

    /// One message from the sim, as far as this program reads it.
    #[derive(Debug, Clone, PartialEq)]
    pub enum Message {
        /// The sim is closing.
        Quit,
        /// The sim reports an error, by number.
        Complaint(u32),
        /// The flight values asked for.
        Readings(SimReadings),
        /// Which of its cameras the sim shows (2 is the cockpit).
        CameraState(i32),
        /// Where the power and propeller levers are.
        Levers(LeverReadings),
        /// Where the three trims are.
        Trim(TrimReadings),
        /// Where the sim's camera sits, the answer to a question.
        CameraSeat(CameraSeat),
        /// Who has the add-on camera.
        CameraOwner(CameraLink),
        /// Anything else, or a message too short to read.
        Other,
    }

    fn u32_at(bytes: &[u8], at: usize) -> Option<u32> {
        let field = bytes.get(at..at.checked_add(4)?)?;
        Some(u32::from_le_bytes(field.try_into().ok()?))
    }

    fn i32_at(bytes: &[u8], at: usize) -> Option<i32> {
        let field = bytes.get(at..at.checked_add(4)?)?;
        Some(i32::from_le_bytes(field.try_into().ok()?))
    }

    fn f64_at(bytes: &[u8], at: usize) -> Option<f64> {
        let field = bytes.get(at..at.checked_add(8)?)?;
        Some(f64::from_le_bytes(field.try_into().ok()?))
    }

    /// The flight values arrive as four 64-bit numbers in the order they were asked
    /// for: airspeed in knots, then autopilot on, stall warning and on ground as 1 or 0.
    fn decode_readings(bytes: &[u8]) -> Option<SimReadings> {
        let value = |index: usize| f64_at(bytes, VALUES_AT + index * 8);
        let is_set = |index: usize| value(index).map(|number| number > 0.5);
        Some(SimReadings::new(
            // Airspeed fits an f32 with room to spare; a broken number ends at zero.
            Airspeed::from_knots(value(0)? as f32),
            is_set(1)?,
            is_set(2)?,
            is_set(3)?,
        ))
    }

    /// The lever positions arrive as two 64-bit numbers in percent: power, propeller.
    fn decode_levers(bytes: &[u8]) -> Option<LeverReadings> {
        let power = f64_at(bytes, VALUES_AT)?;
        let propeller = f64_at(bytes, VALUES_AT + 8)?;
        // Percentages fit an f32 with room to spare.
        Some(LeverReadings::new(power as f32, propeller as f32))
    }

    /// The trim positions arrive as three 64-bit numbers, each a share of the trim's
    /// travel from -1 to 1: elevator, aileron, rudder.
    fn decode_trim(bytes: &[u8]) -> Option<TrimReadings> {
        // Shares fit an f32 with room to spare.
        let position =
            |index: usize| TrimPosition::from_share(f64_at(bytes, VALUES_AT + index * 8)? as f32);
        Some(TrimReadings::new(position(0)?, position(1)?, position(2)?))
    }

    fn decode_values(bytes: &[u8]) -> Option<Message> {
        match u32_at(bytes, REQUEST_AT)? {
            READINGS_REQUEST => decode_readings(bytes).map(Message::Readings),
            // The camera state arrives as one 32-bit number.
            CAMERA_STATE_REQUEST => i32_at(bytes, VALUES_AT).map(Message::CameraState),
            LEVERS_REQUEST => decode_levers(bytes).map(Message::Levers),
            TRIM_REQUEST => decode_trim(bytes).map(Message::Trim),
            _ => None,
        }
    }

    fn decode_camera_seat(bytes: &[u8]) -> Option<Message> {
        let block = bytes.get(CAMERA_BLOCK_AT..CAMERA_BLOCK_AT.checked_add(CAMERA_BLOCK_SIZE)?)?;
        CameraSeat::from_block(block).map(Message::CameraSeat)
    }

    fn decode_camera_owner(bytes: &[u8]) -> Option<Message> {
        let sim_controlled = u32_at(bytes, CAMERA_SIM_CONTROLLED_AT)? != 0;
        let owner = match u32_at(bytes, CAMERA_OWNER_AT)? {
            OWNER_NOBODY => CameraLink::Free,
            OWNER_THIS_PROGRAM => CameraLink::Ours { sim_controlled },
            OWNER_ANOTHER_ADD_ON => CameraLink::Other,
            OWNER_SWITCHED_OFF => CameraLink::SwitchedOff,
            _ => return None,
        };
        Some(Message::CameraOwner(owner))
    }

    pub fn decode(bytes: &[u8]) -> Message {
        let Some(id) = u32_at(bytes, ID_AT) else {
            return Message::Other;
        };
        let decoded = match id {
            ID_QUIT => Some(Message::Quit),
            ID_EXCEPTION => u32_at(bytes, EXCEPTION_AT).map(Message::Complaint),
            ID_VALUES => decode_values(bytes),
            ID_CAMERA_DATA => decode_camera_seat(bytes),
            ID_CAMERA_STATUS => decode_camera_owner(bytes),
            _ => None,
        };
        decoded.unwrap_or(Message::Other)
    }
}

#[cfg(windows)]
pub use windows::SimLink;

#[cfg(not(windows))]
pub use other::SimLink;

#[cfg(windows)]
mod windows {
    use std::ffi::{CStr, c_char, c_void};
    use std::path::PathBuf;
    use std::ptr;
    use std::time::{Duration, Instant};

    use super::message::{self, Message};
    use super::{SimLinkError, SimReadings, SimState};
    use crate::control::Simulator;
    use crate::levers::{Lever, LeverReadings, SimLeverValue};
    use crate::look::{CAMERA_BLOCK_PARTS, CAMERA_BLOCK_SIZE, CameraLink, CameraSeat};
    use crate::rate::{SimAxes, SimAxisValue};
    use crate::trim::TrimReadings;

    const LIBRARY_NAME: &str = "SimConnect.dll";
    /// Name of the environment variable the developer kit's installer sets.
    const SDK_VARIABLE: &str = "MSFS2024_SDK";
    /// Where the developer kit installs to unless told otherwise.
    const SDK_DEFAULT_DIR: &str = r"C:\MSFS 2024 SDK";
    /// Path of the library inside the developer kit.
    const SDK_LIBRARY_DIR: [&str; 2] = ["SimConnect SDK", "lib"];

    const CLIENT_NAME: &CStr = c"stick2yoke";
    const AILERONS_INPUT: &CStr = c"AXIS_AILERONS_SET";
    const ELEVATOR_INPUT: &CStr = c"AXIS_ELEVATOR_SET";
    /// Numbers this program picks for the two inputs.
    const AILERONS_ID: u32 = 1;
    const ELEVATOR_ID: u32 = 2;

    /// The values read from the sim: name, unit, and the name again for error texts.
    /// The order is the order `message::decode` reads them in.
    const VALUES: [(&CStr, &CStr, &str); 4] = [
        (c"AIRSPEED INDICATED", c"knots", "AIRSPEED INDICATED"),
        (c"AUTOPILOT MASTER", c"bool", "AUTOPILOT MASTER"),
        (c"STALL WARNING", c"bool", "STALL WARNING"),
        (c"SIM ON GROUND", c"bool", "SIM ON GROUND"),
    ];
    /// The number this program gives its set of flight values.
    const VALUES_DEFINITION: u32 = 1;

    /// The input that sets the power lever of all engines, and the number this
    /// program picks for it.
    const POWER_INPUT: (u32, &CStr, &str) = (3, c"THROTTLE_SET", "THROTTLE_SET");
    /// The inputs that set the propeller lever, one per engine. The input for all
    /// engines at once is not used: the documentation is unclear about its values.
    const PROPELLER_INPUTS: [(u32, &CStr, &str); 4] = [
        (4, c"PROP_PITCH1_SET", "PROP_PITCH1_SET"),
        (5, c"PROP_PITCH2_SET", "PROP_PITCH2_SET"),
        (6, c"PROP_PITCH3_SET", "PROP_PITCH3_SET"),
        (7, c"PROP_PITCH4_SET", "PROP_PITCH4_SET"),
    ];
    /// The lever positions read from the sim, of the first engine, in percent. The
    /// order is the order `message::decode` reads them in.
    const LEVER_VALUES: [(&CStr, &CStr); 2] = [
        (c"GENERAL ENG THROTTLE LEVER POSITION:1", c"percent"),
        (c"GENERAL ENG PROPELLER LEVER POSITION:1", c"percent"),
    ];
    /// The number this program gives its set of lever positions.
    const LEVERS_DEFINITION: u32 = 3;
    /// The trim positions read from the sim, each as a share of its travel from -1 to
    /// 1 with 0 as no trim. The order is the order `message::decode` reads them in.
    /// For the elevator the value is used that keeps 0 at no trim also when the trim
    /// goes further one way than the other.
    const TRIM_VALUES: [(&CStr, &CStr); 3] = [
        (c"ELEVATOR TRIM PCT EX2", c"percent over 100"),
        (c"AILERON TRIM PCT", c"percent over 100"),
        (c"RUDDER TRIM PCT", c"percent over 100"),
    ];
    /// The number this program gives its set of trim positions.
    const TRIM_DEFINITION: u32 = 4;
    /// The number this program gives the sim's camera state, which it reads and writes.
    const CAMERA_STATE_DEFINITION: u32 = 2;
    const CAMERA_STATE_VALUE: &CStr = c"CAMERA STATE";
    const CAMERA_STATE_UNIT: &CStr = c"Enum";
    /// The camera state of the cockpit view.
    const CAMERA_STATE_COCKPIT: i32 = 2;

    // Values from `SimConnect.h` of the developer kit.
    /// `SIMCONNECT_OBJECT_ID_USER`: the user's own aircraft.
    const OBJECT_ID_USER: u32 = 0;
    /// `SIMCONNECT_GROUP_PRIORITY_HIGHEST`.
    const GROUP_PRIORITY_HIGHEST: u32 = 1;
    /// `SIMCONNECT_EVENT_FLAG_GROUPID_IS_PRIORITY`.
    const EVENT_FLAG_GROUPID_IS_PRIORITY: u32 = 0x10;
    /// `SIMCONNECT_DATATYPE_INT32`.
    const DATATYPE_INT32: u32 = 1;
    /// `SIMCONNECT_DATATYPE_FLOAT64`: the flight values are asked for as 64-bit numbers.
    const DATATYPE_FLOAT64: u32 = 4;
    /// `SIMCONNECT_UNUSED`: no number of its own for a value.
    const UNUSED: u32 = u32::MAX;
    /// `SIMCONNECT_PERIOD_VISUAL_FRAME`: send the values every drawn frame.
    const PERIOD_VISUAL_FRAME: u32 = 2;
    /// `SIMCONNECT_POSITION_REFERENTIAL_EYEPOINT`: measured from the pilot's eye point.
    const REFERENCE_EYE_POINT: u32 = 3;
    /// `SIMCONNECT_CAMERA_FLAG_INTERACTION`: clicking in the cockpit stays possible.
    const CAMERA_FLAG_INTERACTION: u32 = 0x01;
    /// An empty camera name: go back to the camera the sim showed before.
    const PREVIOUS_CAMERA: &CStr = c"";

    /// How long to wait before trying to reach the sim again.
    const RETRY: Duration = Duration::from_secs(2);
    /// Most messages from the sim read in one round.
    const MAX_MESSAGES_PER_ROUND: usize = 64;
    /// The sim sends the values every frame. Without news for this long (menu, loading)
    /// they count as not known.
    const READINGS_VALID: Duration = Duration::from_secs(2);

    const NO_CAMERA_FUNCTIONS: &str = "the developer kit's SimConnect.dll has no camera \
        functions. Install the current kit from the sim: Help, SDK Installer";

    type Handle = *mut c_void;
    /// Windows result code: negative means failure.
    type HResult = i32;

    type OpenFn = unsafe extern "system" fn(
        *mut Handle,
        *const c_char,
        *mut c_void,
        u32,
        *mut c_void,
        u32,
    ) -> HResult;
    type CloseFn = unsafe extern "system" fn(Handle) -> HResult;
    type MapInputFn = unsafe extern "system" fn(Handle, u32, *const c_char) -> HResult;
    type TransmitFn = unsafe extern "system" fn(Handle, u32, u32, u32, u32, u32) -> HResult;
    type NextMessageFn = unsafe extern "system" fn(Handle, *mut *mut u8, *mut u32) -> HResult;
    type AddValueFn = unsafe extern "system" fn(
        Handle,
        u32,
        *const c_char,
        *const c_char,
        u32,
        f32,
        u32,
    ) -> HResult;
    type RequestValuesFn =
        unsafe extern "system" fn(Handle, u32, u32, u32, u32, u32, u32, u32, u32) -> HResult;

    // The camera functions.
    type CameraNameFn = unsafe extern "system" fn(Handle, *const c_char) -> HResult;
    type CameraNumberFn = unsafe extern "system" fn(Handle, u32) -> HResult;
    type CameraPlainFn = unsafe extern "system" fn(Handle) -> HResult;
    /// The sim's header takes the block of camera settings "by value". For a block
    /// this size that means, on 64-bit Windows, a pointer to a copy the caller makes.
    type CameraSetFn =
        unsafe extern "system" fn(Handle, *mut [u8; CAMERA_BLOCK_SIZE], u32) -> HResult;
    type SetValueFn =
        unsafe extern "system" fn(Handle, u32, u32, u32, u32, u32, *mut c_void) -> HResult;

    /// The camera functions of `SimConnect.dll`. Older developer kits lack them.
    struct CameraFunctions {
        acquire: CameraNameFn,
        release: CameraNameFn,
        set: CameraSetFn,
        get: CameraNumberFn,
        enable_flag: CameraNumberFn,
        subscribe_status: CameraPlainFn,
        set_value: SetValueFn,
    }

    /// The loaded `SimConnect.dll` and the functions used from it.
    struct Library {
        open: OpenFn,
        close: CloseFn,
        map_input: MapInputFn,
        transmit: TransmitFn,
        next_message: NextMessageFn,
        add_value: AddValueFn,
        request_values: RequestValuesFn,
        /// `None` when the library has no camera functions.
        camera: Option<CameraFunctions>,
        /// Keeps the library loaded for as long as the function pointers above are used.
        _library: libloading::Library,
    }

    /// An open connection to the sim.
    struct Connection {
        handle: Handle,
    }

    /// What is known about the sim's add-on camera on this connection.
    #[derive(Default)]
    struct CameraSide {
        /// Who has the camera, from the sim's status messages. `None` before the first.
        owner: Option<CameraLink>,
        /// Where the sim's own camera sat when the camera was last asked for.
        seat: Option<CameraSeat>,
        /// Which of its cameras the sim shows, now and when the camera was asked for.
        state: Option<i32>,
        state_at_start: Option<i32>,
        /// This program asked for the camera and has not handed it back.
        wanted: bool,
        /// Clicking in the cockpit has been switched on for the camera.
        clicking_allowed: bool,
        /// The camera could not be set up on this connection. The text says why.
        broken: Option<String>,
        /// The sim refused the last request for the camera. The text says why.
        refusal: Option<String>,
    }

    /// Places `SimConnect.dll` is looked for, in this order: next to this program,
    /// in the developer kit named by its environment variable, in the developer
    /// kit's default folder.
    fn candidates() -> Vec<PathBuf> {
        let mut paths = Vec::new();
        if let Ok(program) = std::env::current_exe() {
            paths.push(program.with_file_name(LIBRARY_NAME));
        }
        let sdk_library = |sdk: PathBuf| {
            SDK_LIBRARY_DIR
                .iter()
                .fold(sdk, |dir, part| dir.join(part))
                .join(LIBRARY_NAME)
        };
        if let Some(sdk) = std::env::var_os(SDK_VARIABLE) {
            paths.push(sdk_library(PathBuf::from(sdk)));
        }
        paths.push(sdk_library(PathBuf::from(SDK_DEFAULT_DIR)));
        paths
    }

    /// Looks up one function in the library.
    ///
    /// # Safety
    /// `T` must be the true type of the function the library exports as `name`.
    unsafe fn function<T: Copy>(
        library: &libloading::Library,
        name: &'static str,
    ) -> Result<T, SimLinkError> {
        // SAFETY: the caller guarantees that `T` matches the exported function.
        let symbol = unsafe { library.get::<T>(name) }
            .map_err(|source| SimLinkError::MissingFunction { name, source })?;
        Ok(*symbol)
    }

    fn failed(what: &str, code: HResult) -> String {
        format!("the sim did not accept {what} (code {code:#010x})")
    }

    impl CameraFunctions {
        /// Looks the camera functions up. An error means the library has none, or not
        /// all of them.
        fn load(library: &libloading::Library) -> Result<Self, SimLinkError> {
            // SAFETY: the types are the declarations in `SimConnect.h` of the developer
            // kit: `SimConnect_CameraAcquire(HANDLE, const char*)`,
            // `SimConnect_CameraRelease(HANDLE, const char*)`,
            // `SimConnect_CameraSet(HANDLE, SIMCONNECT_DATA_CAMERA, DWORD)` with the
            // 84-byte block passed as a pointer to a copy,
            // `SimConnect_CameraGet(HANDLE, DWORD)`,
            // `SimConnect_CameraEnableFlag(HANDLE, DWORD)`,
            // `SimConnect_SubscribeToCameraStatusUpdate(HANDLE)`,
            // `SimConnect_SetDataOnSimObject(HANDLE, DWORD, DWORD, DWORD, DWORD, DWORD,
            // void*)`, all returning `HRESULT`.
            unsafe {
                Ok(Self {
                    acquire: function(library, "SimConnect_CameraAcquire")?,
                    release: function(library, "SimConnect_CameraRelease")?,
                    set: function(library, "SimConnect_CameraSet")?,
                    get: function(library, "SimConnect_CameraGet")?,
                    enable_flag: function(library, "SimConnect_CameraEnableFlag")?,
                    subscribe_status: function(
                        library,
                        "SimConnect_SubscribeToCameraStatusUpdate",
                    )?,
                    set_value: function(library, "SimConnect_SetDataOnSimObject")?,
                })
            }
        }

        /// Asks where the sim's camera sits, then asks for the add-on camera. In this
        /// order, so the answer describes the sim's own camera.
        fn start(&self, connection: &Connection) -> Result<(), String> {
            // SAFETY: the handle is an open connection; the other argument is a number.
            let code = unsafe { (self.get)(connection.handle, REFERENCE_EYE_POINT) };
            if code < 0 {
                return Err(failed("the question where its camera sits", code));
            }
            // SAFETY: the handle is an open connection; the name is a C string that
            // outlives the call.
            let code = unsafe { (self.acquire)(connection.handle, CLIENT_NAME.as_ptr()) };
            if code < 0 {
                return Err(failed("the request for the camera", code));
            }
            Ok(())
        }

        fn place(
            &self,
            connection: &Connection,
            block: &[u8; CAMERA_BLOCK_SIZE],
        ) -> Result<(), String> {
            // The sim gets its own copy, as "by value" promises it.
            let mut copy = *block;
            // SAFETY: the handle is an open connection; `copy` is a valid block of the
            // size the sim reads and lives until the call returns.
            let code = unsafe { (self.set)(connection.handle, &mut copy, CAMERA_BLOCK_PARTS) };
            if code < 0 {
                return Err(failed("the camera position", code));
            }
            Ok(())
        }

        fn allow_clicking(&self, connection: &Connection) -> Result<(), String> {
            // SAFETY: the handle is an open connection; the other argument is a number.
            let code = unsafe { (self.enable_flag)(connection.handle, CAMERA_FLAG_INTERACTION) };
            if code < 0 {
                return Err(failed("clicking through the camera", code));
            }
            Ok(())
        }

        /// Hands the camera back. If the sim showed the cockpit before, it is told to
        /// show it again, because it can end in the outside view otherwise.
        fn hand_back(&self, connection: &Connection, back_to_cockpit: bool) {
            // SAFETY: the handle is an open connection; the name is a C string that
            // outlives the call. If the sim refuses, there is no camera to hand back.
            let _ = unsafe { (self.release)(connection.handle, PREVIOUS_CAMERA.as_ptr()) };
            if !back_to_cockpit {
                return;
            }
            let mut state = CAMERA_STATE_COCKPIT;
            // SAFETY: the handle is an open connection; `state` is one 32-bit number,
            // which is what the definition holds and what the size argument says, and
            // it lives until the call returns. If the sim refuses, its camera stays
            // where the hand-back left it.
            let _ = unsafe {
                (self.set_value)(
                    connection.handle,
                    CAMERA_STATE_DEFINITION,
                    OBJECT_ID_USER,
                    0,
                    0,
                    size_of::<i32>() as u32,
                    (&raw mut state).cast::<c_void>(),
                )
            };
        }
    }

    impl Library {
        fn load() -> Result<Self, SimLinkError> {
            let path = candidates()
                .into_iter()
                .find(|path| path.is_file())
                .ok_or(SimLinkError::LibraryMissing)?;
            // SAFETY: loading a library runs its start-up code. The file is taken only
            // from the three fixed places in `candidates`, where the sim's own
            // `SimConnect.dll` is expected, never from a search by bare name.
            let library = unsafe { libloading::Library::new(path.as_path()) }
                .map_err(|source| SimLinkError::LibraryLoad { path, source })?;
            // A library without the camera functions is fine: only the camera that
            // follows the mouse needs them.
            let camera = CameraFunctions::load(&library).ok();
            // SAFETY: the seven types are the declarations in `SimConnect.h` of the
            // developer kit: `SimConnect_Open(HANDLE*, LPCSTR, HWND, DWORD, HANDLE, DWORD)`,
            // `SimConnect_Close(HANDLE)`,
            // `SimConnect_MapClientEventToSimEvent(HANDLE, DWORD, const char*)`,
            // `SimConnect_TransmitClientEvent(HANDLE, DWORD, DWORD, DWORD, DWORD, DWORD)`,
            // `SimConnect_GetNextDispatch(HANDLE, SIMCONNECT_RECV**, DWORD*)`,
            // `SimConnect_AddToDataDefinition(HANDLE, DWORD, const char*, const char*,
            // SIMCONNECT_DATATYPE, float, DWORD)`,
            // `SimConnect_RequestDataOnSimObject(HANDLE, DWORD, DWORD, DWORD,
            // SIMCONNECT_PERIOD, DWORD, DWORD, DWORD, DWORD)`,
            // all returning `HRESULT`. `HANDLE` and `HWND` are pointers, `DWORD` and the
            // two enumerations are `u32`, `float` is `f32`.
            unsafe {
                Ok(Self {
                    open: function(&library, "SimConnect_Open")?,
                    close: function(&library, "SimConnect_Close")?,
                    map_input: function(&library, "SimConnect_MapClientEventToSimEvent")?,
                    transmit: function(&library, "SimConnect_TransmitClientEvent")?,
                    next_message: function(&library, "SimConnect_GetNextDispatch")?,
                    add_value: function(&library, "SimConnect_AddToDataDefinition")?,
                    request_values: function(&library, "SimConnect_RequestDataOnSimObject")?,
                    camera,
                    _library: library,
                })
            }
        }

        fn connect(&self) -> Result<Connection, SimLinkError> {
            let mut handle: Handle = ptr::null_mut();
            // SAFETY: `handle` is a valid place for the result, the name is a C string
            // that outlives the call, and null for the window and event handles is the
            // documented way to ask for neither.
            let code = unsafe {
                (self.open)(
                    &mut handle,
                    CLIENT_NAME.as_ptr(),
                    ptr::null_mut(),
                    0,
                    ptr::null_mut(),
                    0,
                )
            };
            if code < 0 || handle.is_null() {
                return Err(SimLinkError::Open(code));
            }
            let connection = Connection { handle };

            match self
                .name_inputs(&connection)
                .and_then(|()| self.ask_for_values(&connection))
            {
                Ok(()) => Ok(connection),
                Err(error) => {
                    self.disconnect(connection);
                    Err(error)
                }
            }
        }

        /// Tells the sim which two inputs this program will send values for.
        fn name_inputs(&self, connection: &Connection) -> Result<(), SimLinkError> {
            let inputs = [
                (AILERONS_ID, AILERONS_INPUT, "AXIS_AILERONS_SET"),
                (ELEVATOR_ID, ELEVATOR_INPUT, "AXIS_ELEVATOR_SET"),
            ];
            for (id, input, name) in inputs {
                // SAFETY: the handle came from a successful open and is not closed yet;
                // the input name is a C string that outlives the call.
                let code = unsafe { (self.map_input)(connection.handle, id, input.as_ptr()) };
                if code < 0 {
                    return Err(SimLinkError::MapInput { name, code });
                }
            }
            Ok(())
        }

        /// Adds one value to a set of values.
        fn add_value(
            &self,
            connection: &Connection,
            definition: u32,
            (value, unit): (&CStr, &CStr),
            datatype: u32,
        ) -> HResult {
            // SAFETY: the handle is an open connection; name and unit are C strings
            // that outlive the call; the rest are plain numbers.
            unsafe {
                (self.add_value)(
                    connection.handle,
                    definition,
                    value.as_ptr(),
                    unit.as_ptr(),
                    datatype,
                    0.0,
                    UNUSED,
                )
            }
        }

        /// Asks the sim to send a set of values of the user's aircraft again and again.
        fn request_values(
            &self,
            connection: &Connection,
            request: u32,
            definition: u32,
            period: u32,
        ) -> HResult {
            // SAFETY: the handle is an open connection; all other arguments are plain
            // numbers. The four zeros are: no flags, start at once, every period, no end.
            unsafe {
                (self.request_values)(
                    connection.handle,
                    request,
                    definition,
                    OBJECT_ID_USER,
                    period,
                    0,
                    0,
                    0,
                    0,
                )
            }
        }

        /// Asks the sim to send the four flight values every frame.
        fn ask_for_values(&self, connection: &Connection) -> Result<(), SimLinkError> {
            for (value, unit, name) in VALUES {
                let code = self.add_value(
                    connection,
                    VALUES_DEFINITION,
                    (value, unit),
                    DATATYPE_FLOAT64,
                );
                if code < 0 {
                    return Err(SimLinkError::RequestValue { name, code });
                }
            }
            let code = self.request_values(
                connection,
                message::READINGS_REQUEST,
                VALUES_DEFINITION,
                PERIOD_VISUAL_FRAME,
            );
            if code < 0 {
                return Err(SimLinkError::RequestValue {
                    name: "the flight values",
                    code,
                });
            }
            Ok(())
        }

        /// Asks the sim to say every frame which of its cameras it shows. The levers
        /// need this to know the cockpit view without delay, the camera that follows
        /// the mouse to give the cockpit view back. Kept apart from the flight values,
        /// so trouble here cannot disturb them.
        fn ask_for_view(&self, connection: &Connection) -> Result<(), String> {
            let code = self.add_value(
                connection,
                CAMERA_STATE_DEFINITION,
                (CAMERA_STATE_VALUE, CAMERA_STATE_UNIT),
                DATATYPE_INT32,
            );
            if code < 0 {
                return Err(failed("the camera state value", code));
            }
            let code = self.request_values(
                connection,
                message::CAMERA_STATE_REQUEST,
                CAMERA_STATE_DEFINITION,
                PERIOD_VISUAL_FRAME,
            );
            if code < 0 {
                return Err(failed("the request for the camera state", code));
            }
            Ok(())
        }

        /// Asks the sim for word of who has the add-on camera.
        fn prepare_camera(
            &self,
            connection: &Connection,
            camera: &CameraFunctions,
        ) -> Result<(), String> {
            // SAFETY: the handle is an open connection.
            let code = unsafe { (camera.subscribe_status)(connection.handle) };
            if code < 0 {
                return Err(failed("the request for camera news", code));
            }
            Ok(())
        }

        /// Sets up the levers: names the inputs that set them, and asks the sim to
        /// send their positions every frame. Kept apart from the yoke's inputs and the
        /// flight values, so trouble here cannot disturb them.
        fn prepare_levers(&self, connection: &Connection) -> Result<(), String> {
            for (id, input, name) in std::iter::once(POWER_INPUT).chain(PROPELLER_INPUTS) {
                // SAFETY: the handle is an open connection; the input name is a C
                // string that outlives the call.
                let code = unsafe { (self.map_input)(connection.handle, id, input.as_ptr()) };
                if code < 0 {
                    return Err(failed(&format!("the input {name}"), code));
                }
            }
            for value in LEVER_VALUES {
                let code = self.add_value(connection, LEVERS_DEFINITION, value, DATATYPE_FLOAT64);
                if code < 0 {
                    return Err(failed("a lever position value", code));
                }
            }
            let code = self.request_values(
                connection,
                message::LEVERS_REQUEST,
                LEVERS_DEFINITION,
                PERIOD_VISUAL_FRAME,
            );
            if code < 0 {
                return Err(failed("the request for the lever positions", code));
            }
            Ok(())
        }

        /// Asks the sim to send the three trim positions every frame. Kept apart from
        /// the other values, so trouble here cannot disturb them. The trims are only
        /// shown: if the sim does not take this, the window says they are not known.
        fn ask_for_trim(&self, connection: &Connection) {
            for value in TRIM_VALUES {
                if self.add_value(connection, TRIM_DEFINITION, value, DATATYPE_FLOAT64) < 0 {
                    return;
                }
            }
            // Not used: without the request no trim positions arrive, and that is
            // what the window then shows.
            let _ = self.request_values(
                connection,
                message::TRIM_REQUEST,
                TRIM_DEFINITION,
                PERIOD_VISUAL_FRAME,
            );
        }

        fn disconnect(&self, connection: Connection) {
            // SAFETY: the handle came from a successful open, and taking the connection
            // by value means it is closed exactly once. A failure to close leaves
            // nothing to clean up on this side, so the result is not used.
            let _ = unsafe { (self.close)(connection.handle) };
        }

        /// Sends one value for one of the named inputs.
        fn send_one(
            &self,
            connection: &Connection,
            id: u32,
            value: i32,
        ) -> Result<(), SimLinkError> {
            // The sim takes the signed value in an unsigned field, bit for bit.
            let data = value as u32;
            // SAFETY: the handle is an open connection; all other arguments are plain numbers.
            let code = unsafe {
                (self.transmit)(
                    connection.handle,
                    OBJECT_ID_USER,
                    id,
                    data,
                    GROUP_PRIORITY_HIGHEST,
                    EVENT_FLAG_GROUPID_IS_PRIORITY,
                )
            };
            if code < 0 {
                return Err(SimLinkError::Transmit(code));
            }
            Ok(())
        }

        fn send(&self, connection: &Connection, axes: SimAxes) -> Result<(), SimLinkError> {
            let (ailerons, elevator): (SimAxisValue, SimAxisValue) =
                (axes.ailerons(), axes.elevator());
            self.send_one(connection, AILERONS_ID, ailerons.get())?;
            self.send_one(connection, ELEVATOR_ID, elevator.get())
        }

        /// Sets a lever: the power lever of all engines at once, the propeller lever
        /// engine by engine.
        fn send_lever(
            &self,
            connection: &Connection,
            lever: Lever,
            value: SimLeverValue,
        ) -> Result<(), SimLinkError> {
            match lever {
                Lever::Power => self.send_one(connection, POWER_INPUT.0, value.get()),
                Lever::Propeller => PROPELLER_INPUTS
                    .iter()
                    .try_for_each(|(id, _, _)| self.send_one(connection, *id, value.get())),
            }
        }

        /// Reads the messages the sim has sent since the last round and hands each to
        /// `take`. Returns whether the sim said that it is closing.
        fn read_messages(&self, connection: &Connection, take: &mut dyn FnMut(Message)) -> bool {
            for _ in 0..MAX_MESSAGES_PER_ROUND {
                let mut start: *mut u8 = ptr::null_mut();
                let mut size: u32 = 0;
                // SAFETY: the handle is an open connection and both out-pointers are
                // valid places for the results.
                let code = unsafe { (self.next_message)(connection.handle, &mut start, &mut size) };
                // A failure code here means that no message is waiting.
                if code < 0 || start.is_null() {
                    break;
                }
                // SAFETY: the library returned success and a non-null pointer to a
                // message of `size` bytes. The message stays valid and unchanged until
                // the next call into the library, and the slice is not kept beyond
                // this pass of the loop.
                let bytes = unsafe { std::slice::from_raw_parts(start, size as usize) };
                match message::decode(bytes) {
                    Message::Quit => return true,
                    other => take(other),
                }
            }
            false
        }
    }

    /// The link to the sim as a [`Simulator`]. Tries to reach the sim every two
    /// seconds until it is there.
    pub struct SimLink {
        library: Option<Library>,
        connection: Option<Connection>,
        next_attempt: Instant,
        state: SimState,
        /// The newest values from the sim and when they came.
        readings: Option<(SimReadings, Instant)>,
        /// The newest lever positions from the sim and when they came.
        levers: Option<(LeverReadings, Instant)>,
        /// Why the levers cannot be used on this connection, if so.
        lever_trouble: Option<String>,
        /// The newest trim positions from the sim and when they came.
        trim: Option<(TrimReadings, Instant)>,
        camera: CameraSide,
    }

    impl SimLink {
        pub fn new(now: Instant) -> Self {
            Self {
                library: None,
                connection: None,
                next_attempt: now,
                state: SimState::Waiting("starting".to_owned()),
                readings: None,
                levers: None,
                lever_trouble: None,
                trim: None,
                camera: CameraSide::default(),
            }
        }

        fn drop_connection(&mut self, now: Instant, reason: String) {
            if let (Some(library), Some(connection)) = (&self.library, self.connection.take()) {
                library.disconnect(connection);
            }
            self.next_attempt = now + RETRY;
            self.state = SimState::Waiting(reason);
            self.readings = None;
            self.levers = None;
            self.lever_trouble = None;
            self.trim = None;
            self.camera = CameraSide::default();
        }

        fn attempt(&mut self) -> SimState {
            let library = match self.library.as_ref() {
                Some(library) => library,
                None => match Library::load() {
                    Ok(library) => self.library.insert(library),
                    Err(SimLinkError::LibraryMissing) => return SimState::LibraryMissing,
                    Err(error) => return SimState::Waiting(error.to_string()),
                },
            };
            match library.connect() {
                Ok(connection) => {
                    // The extras are set up one by one. Trouble with one of them is
                    // kept with that part and does not end the connection.
                    let view = library.ask_for_view(&connection);
                    self.levers = None;
                    self.lever_trouble = view
                        .clone()
                        .and_then(|()| library.prepare_levers(&connection))
                        .err();
                    self.trim = None;
                    library.ask_for_trim(&connection);
                    self.camera = CameraSide::default();
                    if let Some(camera) = &library.camera {
                        self.camera.broken = view
                            .and_then(|()| library.prepare_camera(&connection, camera))
                            .err();
                    }
                    self.connection = Some(connection);
                    SimState::Connected { complaint: None }
                }
                Err(error) => SimState::Waiting(error.to_string()),
            }
        }

        /// Forgets values the sim has not renewed for a while.
        fn expire_readings(&mut self, now: Instant) {
            let old = |at: Instant| now.saturating_duration_since(at) > READINGS_VALID;
            if self.readings.is_some_and(|(_, at)| old(at)) {
                self.readings = None;
            }
            if self.levers.is_some_and(|(_, at)| old(at)) {
                self.levers = None;
            }
            if self.trim.is_some_and(|(_, at)| old(at)) {
                self.trim = None;
            }
        }

        /// The open connection together with the camera functions, when both exist.
        fn camera_connection(&self) -> Option<(&CameraFunctions, &Connection)> {
            let library = self.library.as_ref()?;
            Some((library.camera.as_ref()?, self.connection.as_ref()?))
        }
    }

    impl Simulator for SimLink {
        fn maintain(&mut self, now: Instant) -> SimState {
            if let (Some(library), Some(connection)) = (&self.library, &self.connection) {
                let (state, readings, levers, trim, camera) = (
                    &mut self.state,
                    &mut self.readings,
                    &mut self.levers,
                    &mut self.trim,
                    &mut self.camera,
                );
                let closing = library.read_messages(connection, &mut |message| match message {
                    // Handled by `read_messages` itself.
                    Message::Quit => {}
                    Message::Complaint(message::COMPLAINT_CAMERA) => {
                        if camera.wanted {
                            camera.refusal = Some(format!(
                                "the sim refused the camera (error {})",
                                message::COMPLAINT_CAMERA
                            ));
                        }
                    }
                    Message::Complaint(number) => {
                        *state = SimState::Connected {
                            complaint: Some(number),
                        };
                    }
                    Message::Readings(newest) => *readings = Some((newest, now)),
                    Message::Levers(newest) => *levers = Some((newest, now)),
                    Message::Trim(newest) => *trim = Some((newest, now)),
                    Message::CameraState(number) => camera.state = Some(number),
                    Message::CameraSeat(seat) => {
                        // Only the answer to the question asked when starting counts.
                        if camera.wanted && camera.seat.is_none() {
                            camera.seat = Some(seat);
                        }
                    }
                    Message::CameraOwner(owner) => {
                        if owner.is_ours() && camera.wanted && !camera.clicking_allowed {
                            camera.clicking_allowed = true;
                            let refused = library
                                .camera
                                .as_ref()
                                .and_then(|functions| functions.allow_clicking(connection).err());
                            if refused.is_some() {
                                camera.refusal = refused;
                            }
                        }
                        camera.owner = Some(owner);
                    }
                    Message::Other => {}
                });
                if closing {
                    self.drop_connection(now, "the simulator was closed".to_owned());
                } else {
                    self.expire_readings(now);
                }
                return self.state.clone();
            }
            if now >= self.next_attempt {
                self.next_attempt = now + RETRY;
                self.state = self.attempt();
            }
            self.state.clone()
        }

        fn send(&mut self, axes: SimAxes, now: Instant) -> Result<(), SimLinkError> {
            let (Some(library), Some(connection)) = (&self.library, &self.connection) else {
                return Err(SimLinkError::NotConnected);
            };
            let result = library.send(connection, axes);
            if let Err(error) = &result {
                self.drop_connection(now, error.to_string());
            }
            result
        }

        fn readings(&self) -> Option<SimReadings> {
            self.readings.map(|(readings, _)| readings)
        }

        fn lever_readings(&self) -> Option<LeverReadings> {
            self.levers.map(|(levers, _)| levers)
        }

        fn cockpit_view(&self) -> Option<bool> {
            self.camera.state.map(|state| state == CAMERA_STATE_COCKPIT)
        }

        fn lever_trouble(&self) -> Option<String> {
            self.lever_trouble.clone()
        }

        fn trim_readings(&self) -> Option<TrimReadings> {
            self.trim.map(|(trim, _)| trim)
        }

        fn send_lever(
            &mut self,
            lever: Lever,
            value: SimLeverValue,
            now: Instant,
        ) -> Result<(), SimLinkError> {
            let (Some(library), Some(connection)) = (&self.library, &self.connection) else {
                return Err(SimLinkError::NotConnected);
            };
            let result = library.send_lever(connection, lever, value);
            if let Err(error) = &result {
                self.drop_connection(now, error.to_string());
            }
            result
        }

        fn camera_link(&self) -> CameraLink {
            let (Some(library), Some(_)) = (&self.library, &self.connection) else {
                return CameraLink::Unavailable("the sim is not connected".to_owned());
            };
            if library.camera.is_none() {
                return CameraLink::Unavailable(NO_CAMERA_FUNCTIONS.to_owned());
            }
            if let Some(reason) = &self.camera.broken {
                return CameraLink::Unavailable(reason.clone());
            }
            if let Some(reason) = &self.camera.refusal {
                return CameraLink::Refused(reason.clone());
            }
            self.camera.owner.clone().unwrap_or(CameraLink::Free)
        }

        fn camera_seat(&self) -> Option<CameraSeat> {
            self.camera.seat
        }

        fn start_camera(&mut self) {
            let Some((functions, connection)) = self.camera_connection() else {
                return;
            };
            let started = functions.start(connection);
            self.camera.seat = None;
            self.camera.clicking_allowed = false;
            self.camera.wanted = true;
            self.camera.state_at_start = self.camera.state;
            self.camera.refusal = started.err();
        }

        fn place_camera(&mut self, block: &[u8; CAMERA_BLOCK_SIZE]) {
            let Some((functions, connection)) = self.camera_connection() else {
                return;
            };
            if let Err(reason) = functions.place(connection, block) {
                self.camera.refusal = Some(reason);
            }
        }

        fn stop_camera(&mut self) {
            if !self.camera.wanted {
                return;
            }
            if let Some((functions, connection)) = self.camera_connection() {
                let back_to_cockpit = self.camera.state_at_start == Some(CAMERA_STATE_COCKPIT);
                functions.hand_back(connection, back_to_cockpit);
            }
            self.camera.wanted = false;
            // The sim's word on the new owner follows. Until then nobody has it.
            self.camera.owner = None;
        }
    }

    impl Drop for SimLink {
        fn drop(&mut self) {
            if let (Some(library), Some(connection)) = (&self.library, self.connection.take()) {
                library.disconnect(connection);
            }
        }
    }
}

#[cfg(not(windows))]
mod other {
    use std::time::Instant;

    use super::{SimLinkError, SimReadings, SimState};
    use crate::control::Simulator;
    use crate::rate::SimAxes;

    /// Stand-in on systems other than Windows: the window and the controller work,
    /// nothing is sent anywhere and nothing is read. The camera is out of reach, as
    /// the trait says for a sim without one.
    pub struct SimLink;

    impl SimLink {
        pub fn new(_now: Instant) -> Self {
            Self
        }
    }

    impl Simulator for SimLink {
        fn maintain(&mut self, _now: Instant) -> SimState {
            SimState::WindowsOnly
        }

        fn send(&mut self, _axes: SimAxes, _now: Instant) -> Result<(), SimLinkError> {
            Err(SimLinkError::NotConnected)
        }

        fn readings(&self) -> Option<SimReadings> {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::message::{
        CAMERA_STATE_REQUEST, COMPLAINT_CAMERA, LEVERS_REQUEST, Message, READINGS_REQUEST,
        TRIM_REQUEST, decode,
    };
    use super::*;
    use crate::levers::LeverReadings;
    use crate::look::{CameraLink, CameraSeat, MouseLookSettings, ViewDirection, camera_block};
    use crate::trim::{TrimPosition, TrimReadings};

    /// A message as the sim sends it: size, version, message number, then the body.
    fn message(id: u32, body: &[u8]) -> Vec<u8> {
        let size = u32::try_from(12 + body.len()).expect("a test message is short");
        let mut bytes = Vec::new();
        bytes.extend_from_slice(&size.to_le_bytes());
        bytes.extend_from_slice(&6u32.to_le_bytes());
        bytes.extend_from_slice(&id.to_le_bytes());
        bytes.extend_from_slice(body);
        bytes
    }

    /// The seven 4-byte fields a values message starts with, the request number first
    /// and the value count last.
    fn values_head(request: u32, count: usize) -> Vec<u8> {
        let count = u32::try_from(count).expect("a test message is short");
        let mut body = Vec::new();
        for field in [request, 0, 1, 0, 1, 1, count] {
            body.extend_from_slice(&field.to_le_bytes());
        }
        body
    }

    fn values_message(request: u32, values: &[f64]) -> Vec<u8> {
        let mut body = values_head(request, values.len());
        for value in values {
            body.extend_from_slice(&value.to_le_bytes());
        }
        message(8, &body)
    }

    fn camera_status_message(owner: u32, sim_controlled: u32) -> Vec<u8> {
        let mut body = Vec::new();
        body.extend_from_slice(&owner.to_le_bytes());
        body.extend_from_slice(&sim_controlled.to_le_bytes());
        message(41, &body)
    }

    #[test]
    fn only_the_connected_state_counts_as_connected() {
        assert!(!SimState::WindowsOnly.is_connected());
        assert!(!SimState::LibraryMissing.is_connected());
        assert!(!SimState::Waiting("not running".to_owned()).is_connected());
        assert!(SimState::Connected { complaint: None }.is_connected());
        assert!(SimState::Connected { complaint: Some(7) }.is_connected());
    }

    #[test]
    fn decodes_the_four_values_in_the_order_asked_for() {
        let bytes = values_message(READINGS_REQUEST, &[142.5, 1.0, 0.0, 1.0]);

        let decoded = decode(&bytes);

        assert_eq!(
            decoded,
            Message::Readings(SimReadings::new(
                Airspeed::from_knots(142.5),
                true,
                false,
                true
            ))
        );
    }

    #[test]
    fn decodes_each_flag_on_its_own() {
        let autopilot = values_message(READINGS_REQUEST, &[0.0, 1.0, 0.0, 0.0]);
        let stall = values_message(READINGS_REQUEST, &[0.0, 0.0, 1.0, 0.0]);
        let ground = values_message(READINGS_REQUEST, &[0.0, 0.0, 0.0, 1.0]);

        let Message::Readings(autopilot) = decode(&autopilot) else {
            panic!("a values message must decode");
        };
        let Message::Readings(stall) = decode(&stall) else {
            panic!("a values message must decode");
        };
        let Message::Readings(ground) = decode(&ground) else {
            panic!("a values message must decode");
        };

        assert!(autopilot.autopilot_on() && !autopilot.stall_warning() && !autopilot.on_ground());
        assert!(!stall.autopilot_on() && stall.stall_warning() && !stall.on_ground());
        assert!(!ground.autopilot_on() && !ground.stall_warning() && ground.on_ground());
    }

    #[test]
    fn a_broken_airspeed_ends_at_zero() {
        let negative = values_message(READINGS_REQUEST, &[-12.0, 0.0, 0.0, 0.0]);
        let not_a_number = values_message(READINGS_REQUEST, &[f64::NAN, 0.0, 0.0, 0.0]);

        let Message::Readings(negative) = decode(&negative) else {
            panic!("a values message must decode");
        };
        let Message::Readings(not_a_number) = decode(&not_a_number) else {
            panic!("a values message must decode");
        };

        assert_eq!(negative.airspeed().knots(), 0.0);
        assert_eq!(not_a_number.airspeed().knots(), 0.0);
    }

    #[test]
    fn values_of_another_request_or_cut_short_are_left_alone() {
        let other_request = values_message(99, &[100.0, 0.0, 0.0, 0.0]);
        let three_values = values_message(READINGS_REQUEST, &[100.0, 0.0, 0.0]);
        let mut cut = values_message(READINGS_REQUEST, &[100.0, 0.0, 0.0, 0.0]);
        cut.truncate(cut.len() - 1);

        assert_eq!(decode(&other_request), Message::Other);
        assert_eq!(decode(&three_values), Message::Other);
        assert_eq!(decode(&cut), Message::Other);
    }

    #[test]
    fn decodes_quit_and_the_error_number() {
        assert_eq!(decode(&message(3, &[])), Message::Quit);
        assert_eq!(
            decode(&message(1, &7u32.to_le_bytes())),
            Message::Complaint(7)
        );
        assert_eq!(
            decode(&message(1, &46u32.to_le_bytes())),
            Message::Complaint(COMPLAINT_CAMERA)
        );
        assert_eq!(decode(&message(1, &[])), Message::Other);
    }

    #[test]
    fn other_and_too_short_messages_are_left_alone() {
        assert_eq!(decode(&message(2, &[0; 64])), Message::Other);
        assert_eq!(decode(&[]), Message::Other);
        assert_eq!(decode(&[1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]), Message::Other);
    }

    #[test]
    fn readings_hand_back_what_they_were_given() {
        let readings = SimReadings::new(Airspeed::from_knots(88.0), false, true, false);

        assert_eq!(readings.airspeed().knots(), 88.0);
        assert!(!readings.autopilot_on());
        assert!(readings.stall_warning());
        assert!(!readings.on_ground());
    }

    #[test]
    fn decodes_the_sims_camera_state() {
        let mut cockpit = values_head(CAMERA_STATE_REQUEST, 1);
        cockpit.extend_from_slice(&2i32.to_le_bytes());
        let cut = values_head(CAMERA_STATE_REQUEST, 1);

        assert_eq!(decode(&message(8, &cockpit)), Message::CameraState(2));
        assert_eq!(decode(&message(8, &cut)), Message::Other);
    }

    #[test]
    fn decodes_the_lever_positions() {
        let levers = values_message(LEVERS_REQUEST, &[62.5, 100.0]);
        let in_reverse = values_message(LEVERS_REQUEST, &[-30.0, 0.0]);
        let cut = values_message(LEVERS_REQUEST, &[62.5]);

        assert_eq!(
            decode(&levers),
            Message::Levers(LeverReadings::new(62.5, 100.0))
        );
        assert_eq!(
            decode(&in_reverse),
            Message::Levers(LeverReadings::new(-30.0, 0.0))
        );
        assert_eq!(decode(&cut), Message::Other);
    }

    fn trim(share: f32) -> TrimPosition {
        TrimPosition::from_share(share).expect("a number is a trim position")
    }

    #[test]
    fn decodes_the_trim_positions_in_the_order_elevator_aileron_rudder() {
        let trims = values_message(TRIM_REQUEST, &[0.25, -0.5, 0.03]);

        assert_eq!(
            decode(&trims),
            Message::Trim(TrimReadings::new(trim(0.25), trim(-0.5), trim(0.03)))
        );
    }

    #[test]
    fn trim_positions_that_are_cut_short_or_no_numbers_are_not_read() {
        let cut = values_message(TRIM_REQUEST, &[0.25, -0.5]);
        let broken = values_message(TRIM_REQUEST, &[0.25, f64::NAN, 0.03]);

        assert_eq!(decode(&cut), Message::Other);
        assert_eq!(decode(&broken), Message::Other);
    }

    #[test]
    fn decodes_who_has_the_camera() {
        assert_eq!(
            decode(&camera_status_message(0, 0)),
            Message::CameraOwner(CameraLink::Free)
        );
        assert_eq!(
            decode(&camera_status_message(1, 0)),
            Message::CameraOwner(CameraLink::Ours {
                sim_controlled: false
            })
        );
        assert_eq!(
            decode(&camera_status_message(1, 1)),
            Message::CameraOwner(CameraLink::Ours {
                sim_controlled: true
            })
        );
        assert_eq!(
            decode(&camera_status_message(2, 0)),
            Message::CameraOwner(CameraLink::Other)
        );
        assert_eq!(
            decode(&camera_status_message(3, 0)),
            Message::CameraOwner(CameraLink::SwitchedOff)
        );
        assert_eq!(decode(&camera_status_message(9, 0)), Message::Other);
        assert_eq!(decode(&message(41, &1u32.to_le_bytes())), Message::Other);
    }

    #[test]
    fn decodes_where_the_sims_camera_sits() {
        let seat = CameraSeat::new([0.02, 0.07, -0.04], 0.62);
        let block = camera_block(seat, ViewDirection::AHEAD, &MouseLookSettings::default());
        let mut cut = message(40, &block);
        cut.truncate(cut.len() - 1);

        assert_eq!(decode(&message(40, &block)), Message::CameraSeat(seat));
        assert_eq!(decode(&cut), Message::Other);
    }
}
