//! The link to the simulator through `SimConnect.dll`, the sim's official interface
//! for outside programs.
//!
//! Two directions:
//! - The yoke position goes to the sim's two standard axis inputs, `AXIS_AILERONS_SET`
//!   and `AXIS_ELEVATOR_SET`, the same two a joystick assignment feeds.
//! - Four values come back every drawn frame: airspeed, autopilot on, stall warning,
//!   on ground.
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
    use crate::rate::Airspeed;

    // Message numbers from `SimConnect.h` of the developer kit (`SIMCONNECT_RECV_ID`).
    /// `SIMCONNECT_RECV_ID_EXCEPTION`: the sim reports an error.
    const ID_EXCEPTION: u32 = 1;
    /// `SIMCONNECT_RECV_ID_QUIT`: the sim is closing.
    const ID_QUIT: u32 = 3;
    /// `SIMCONNECT_RECV_ID_SIMOBJECT_DATA`: values this program asked for.
    const ID_VALUES: u32 = 8;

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

    /// The number this program gives its one request for values.
    pub const READINGS_REQUEST: u32 = 1;

    /// One message from the sim, as far as this program reads it.
    #[derive(Debug, Clone, Copy, PartialEq)]
    pub enum Message {
        /// The sim is closing.
        Quit,
        /// The sim reports an error, by number.
        Complaint(u32),
        /// The values asked for.
        Readings(SimReadings),
        /// Anything else, or a message too short to read.
        Other,
    }

    fn u32_at(bytes: &[u8], at: usize) -> Option<u32> {
        let field = bytes.get(at..at.checked_add(4)?)?;
        Some(u32::from_le_bytes(field.try_into().ok()?))
    }

    fn f64_at(bytes: &[u8], at: usize) -> Option<f64> {
        let field = bytes.get(at..at.checked_add(8)?)?;
        Some(f64::from_le_bytes(field.try_into().ok()?))
    }

    /// The values arrive as four 64-bit numbers in the order they were asked for:
    /// airspeed in knots, then autopilot on, stall warning and on ground as 1 or 0.
    fn decode_readings(bytes: &[u8]) -> Option<SimReadings> {
        if u32_at(bytes, REQUEST_AT)? != READINGS_REQUEST {
            return None;
        }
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

    pub fn decode(bytes: &[u8]) -> Message {
        let Some(id) = u32_at(bytes, ID_AT) else {
            return Message::Other;
        };
        match id {
            ID_QUIT => Message::Quit,
            ID_EXCEPTION => match u32_at(bytes, EXCEPTION_AT) {
                Some(number) => Message::Complaint(number),
                None => Message::Other,
            },
            ID_VALUES => match decode_readings(bytes) {
                Some(readings) => Message::Readings(readings),
                None => Message::Other,
            },
            _ => Message::Other,
        }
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
    use crate::rate::{SimAxes, SimAxisValue};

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
    /// The number this program gives its one set of values.
    const VALUES_DEFINITION: u32 = 1;

    // Values from `SimConnect.h` of the developer kit.
    /// `SIMCONNECT_OBJECT_ID_USER`: the user's own aircraft.
    const OBJECT_ID_USER: u32 = 0;
    /// `SIMCONNECT_GROUP_PRIORITY_HIGHEST`.
    const GROUP_PRIORITY_HIGHEST: u32 = 1;
    /// `SIMCONNECT_EVENT_FLAG_GROUPID_IS_PRIORITY`.
    const EVENT_FLAG_GROUPID_IS_PRIORITY: u32 = 0x10;
    /// `SIMCONNECT_DATATYPE_FLOAT64`: every value is asked for as a 64-bit number.
    const DATATYPE_FLOAT64: u32 = 4;
    /// `SIMCONNECT_UNUSED`: no number of its own for a value.
    const UNUSED: u32 = u32::MAX;
    /// `SIMCONNECT_PERIOD_VISUAL_FRAME`: send the values every drawn frame.
    const PERIOD_VISUAL_FRAME: u32 = 2;

    /// How long to wait before trying to reach the sim again.
    const RETRY: Duration = Duration::from_secs(2);
    /// Most messages from the sim read in one round.
    const MAX_MESSAGES_PER_ROUND: usize = 64;
    /// The sim sends the values every frame. Without news for this long (menu, loading)
    /// they count as not known.
    const READINGS_VALID: Duration = Duration::from_secs(2);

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

    /// What the messages of one round said.
    enum Messages {
        /// The sim is still there. Carries the last error it reported and the newest
        /// values, if any came.
        Running {
            complaint: Option<u32>,
            readings: Option<SimReadings>,
        },
        /// The sim is closing.
        Quit,
    }

    /// The loaded `SimConnect.dll` and the seven functions used from it.
    struct Library {
        open: OpenFn,
        close: CloseFn,
        map_input: MapInputFn,
        transmit: TransmitFn,
        next_message: NextMessageFn,
        add_value: AddValueFn,
        request_values: RequestValuesFn,
        /// Keeps the library loaded for as long as the function pointers above are used.
        _library: libloading::Library,
    }

    /// An open connection to the sim.
    struct Connection {
        handle: Handle,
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

        /// Asks the sim to send the four values of the user's aircraft every frame.
        fn ask_for_values(&self, connection: &Connection) -> Result<(), SimLinkError> {
            for (value, unit, name) in VALUES {
                // SAFETY: the handle is an open connection; name and unit are C strings
                // that outlive the call; the rest are plain numbers.
                let code = unsafe {
                    (self.add_value)(
                        connection.handle,
                        VALUES_DEFINITION,
                        value.as_ptr(),
                        unit.as_ptr(),
                        DATATYPE_FLOAT64,
                        0.0,
                        UNUSED,
                    )
                };
                if code < 0 {
                    return Err(SimLinkError::RequestValue { name, code });
                }
            }
            // SAFETY: the handle is an open connection; all other arguments are plain
            // numbers. The four zeros are: no flags, start at once, every frame, no end.
            let code = unsafe {
                (self.request_values)(
                    connection.handle,
                    message::READINGS_REQUEST,
                    VALUES_DEFINITION,
                    OBJECT_ID_USER,
                    PERIOD_VISUAL_FRAME,
                    0,
                    0,
                    0,
                    0,
                )
            };
            if code < 0 {
                return Err(SimLinkError::RequestValue {
                    name: "the flight values",
                    code,
                });
            }
            Ok(())
        }

        fn disconnect(&self, connection: Connection) {
            // SAFETY: the handle came from a successful open, and taking the connection
            // by value means it is closed exactly once. A failure to close leaves
            // nothing to clean up on this side, so the result is not used.
            let _ = unsafe { (self.close)(connection.handle) };
        }

        fn send_one(
            &self,
            connection: &Connection,
            id: u32,
            value: SimAxisValue,
        ) -> Result<(), SimLinkError> {
            // The sim takes the signed value in an unsigned field, bit for bit.
            let data = value.get() as u32;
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
            self.send_one(connection, AILERONS_ID, axes.ailerons())?;
            self.send_one(connection, ELEVATOR_ID, axes.elevator())
        }

        /// Reads the messages the sim has sent since the last round.
        fn read_messages(&self, connection: &Connection) -> Messages {
            let mut complaint = None;
            let mut readings = None;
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
                    Message::Quit => return Messages::Quit,
                    Message::Complaint(number) => complaint = Some(number),
                    Message::Readings(newest) => readings = Some(newest),
                    Message::Other => {}
                }
            }
            Messages::Running {
                complaint,
                readings,
            }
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
    }

    impl SimLink {
        pub fn new(now: Instant) -> Self {
            Self {
                library: None,
                connection: None,
                next_attempt: now,
                state: SimState::Waiting("starting".to_owned()),
                readings: None,
            }
        }

        fn drop_connection(&mut self, now: Instant, reason: String) {
            if let (Some(library), Some(connection)) = (&self.library, self.connection.take()) {
                library.disconnect(connection);
            }
            self.next_attempt = now + RETRY;
            self.state = SimState::Waiting(reason);
            self.readings = None;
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
                    self.connection = Some(connection);
                    SimState::Connected { complaint: None }
                }
                Err(error) => SimState::Waiting(error.to_string()),
            }
        }

        /// Forgets values the sim has not renewed for a while.
        fn expire_readings(&mut self, now: Instant) {
            let stale = self
                .readings
                .is_some_and(|(_, at)| now.saturating_duration_since(at) > READINGS_VALID);
            if stale {
                self.readings = None;
            }
        }
    }

    impl Simulator for SimLink {
        fn maintain(&mut self, now: Instant) -> SimState {
            if let (Some(library), Some(connection)) = (&self.library, &self.connection) {
                match library.read_messages(connection) {
                    Messages::Running {
                        complaint,
                        readings,
                    } => {
                        if let Some(number) = complaint {
                            self.state = SimState::Connected {
                                complaint: Some(number),
                            };
                        }
                        if let Some(newest) = readings {
                            self.readings = Some((newest, now));
                        }
                        self.expire_readings(now);
                    }
                    Messages::Quit => {
                        self.drop_connection(now, "the simulator was closed".to_owned());
                    }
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
    /// nothing is sent anywhere and nothing is read.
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
    use super::message::{Message, READINGS_REQUEST, decode};
    use super::*;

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

    /// A values message: seven 4-byte fields with the request number first and the
    /// value count last, then the values.
    fn values_message(request: u32, values: &[f64]) -> Vec<u8> {
        let count = u32::try_from(values.len()).expect("a test message is short");
        let mut body = Vec::new();
        for field in [request, 0, 1, 0, 1, 1, count] {
            body.extend_from_slice(&field.to_le_bytes());
        }
        for value in values {
            body.extend_from_slice(&value.to_le_bytes());
        }
        message(8, &body)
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
        let other_request = values_message(READINGS_REQUEST + 1, &[100.0, 0.0, 0.0, 0.0]);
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
}
