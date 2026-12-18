//! The link to the simulator through `SimConnect.dll`, the sim's official interface
//! for outside programs.
//!
//! The yoke position goes to the sim's two standard axis inputs, `AXIS_AILERONS_SET`
//! and `AXIS_ELEVATOR_SET`, the same two a joystick assignment feeds.
//!
//! `SimConnect.dll` is not part of this program. It comes with the sim's developer kit
//! and is loaded when the program runs.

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
    #[error("sending to the simulator failed (code {0:#010x})")]
    Transmit(i32),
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

    use super::{SimLinkError, SimState};
    use crate::control::AxisSink;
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

    // Values from `SimConnect.h` of the developer kit.
    /// `SIMCONNECT_OBJECT_ID_USER`: the user's own aircraft.
    const OBJECT_ID_USER: u32 = 0;
    /// `SIMCONNECT_GROUP_PRIORITY_HIGHEST`.
    const GROUP_PRIORITY_HIGHEST: u32 = 1;
    /// `SIMCONNECT_EVENT_FLAG_GROUPID_IS_PRIORITY`.
    const EVENT_FLAG_GROUPID_IS_PRIORITY: u32 = 0x10;
    /// `SIMCONNECT_RECV_ID_EXCEPTION`: the sim reports an error.
    const RECV_ID_EXCEPTION: u32 = 1;
    /// `SIMCONNECT_RECV_ID_QUIT`: the sim is closing.
    const RECV_ID_QUIT: u32 = 3;

    /// How long to wait before trying to reach the sim again.
    const RETRY: Duration = Duration::from_secs(2);
    /// Most messages from the sim read in one round.
    const MAX_MESSAGES_PER_ROUND: usize = 64;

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
    type NextMessageFn =
        unsafe extern "system" fn(Handle, *mut *mut MessageHeader, *mut u32) -> HResult;

    /// Start of every message from the sim (`SIMCONNECT_RECV`).
    #[repr(C)]
    #[derive(Clone, Copy)]
    struct MessageHeader {
        size: u32,
        version: u32,
        id: u32,
    }

    /// An error message from the sim (`SIMCONNECT_RECV_EXCEPTION`), as far as it is read.
    #[repr(C)]
    #[derive(Clone, Copy)]
    struct ExceptionMessage {
        header: MessageHeader,
        exception: u32,
    }

    /// What the messages of one round said.
    enum Messages {
        /// The sim is still there. Carries the last error it reported, if any.
        Running(Option<u32>),
        /// The sim is closing.
        Quit,
    }

    /// The loaded `SimConnect.dll` and the five functions used from it.
    struct Library {
        open: OpenFn,
        close: CloseFn,
        map_input: MapInputFn,
        transmit: TransmitFn,
        next_message: NextMessageFn,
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
            // SAFETY: the five types are the declarations in `SimConnect.h` of the
            // developer kit: `SimConnect_Open(HANDLE*, LPCSTR, HWND, DWORD, HANDLE, DWORD)`,
            // `SimConnect_Close(HANDLE)`,
            // `SimConnect_MapClientEventToSimEvent(HANDLE, DWORD, const char*)`,
            // `SimConnect_TransmitClientEvent(HANDLE, DWORD, DWORD, DWORD, DWORD, DWORD)`,
            // `SimConnect_GetNextDispatch(HANDLE, SIMCONNECT_RECV**, DWORD*)`,
            // all returning `HRESULT`. `HANDLE` and `HWND` are pointers, `DWORD` is `u32`.
            unsafe {
                Ok(Self {
                    open: function(&library, "SimConnect_Open")?,
                    close: function(&library, "SimConnect_Close")?,
                    map_input: function(&library, "SimConnect_MapClientEventToSimEvent")?,
                    transmit: function(&library, "SimConnect_TransmitClientEvent")?,
                    next_message: function(&library, "SimConnect_GetNextDispatch")?,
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

            let inputs = [
                (AILERONS_ID, AILERONS_INPUT, "AXIS_AILERONS_SET"),
                (ELEVATOR_ID, ELEVATOR_INPUT, "AXIS_ELEVATOR_SET"),
            ];
            for (id, input, name) in inputs {
                // SAFETY: the handle came from a successful open and is not closed yet;
                // the input name is a C string that outlives the call.
                let code = unsafe { (self.map_input)(connection.handle, id, input.as_ptr()) };
                if code < 0 {
                    self.disconnect(connection);
                    return Err(SimLinkError::MapInput { name, code });
                }
            }
            Ok(connection)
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
            for _ in 0..MAX_MESSAGES_PER_ROUND {
                let mut message: *mut MessageHeader = ptr::null_mut();
                let mut size: u32 = 0;
                // SAFETY: the handle is an open connection and both out-pointers are
                // valid places for the results.
                let code =
                    unsafe { (self.next_message)(connection.handle, &mut message, &mut size) };
                // A failure code here means that no message is waiting.
                if code < 0 || message.is_null() {
                    break;
                }
                if (size as usize) < size_of::<MessageHeader>() {
                    continue;
                }
                // SAFETY: the library returned success and a non-null pointer to a
                // message of `size` bytes, checked above to hold a header. The message
                // stays valid until the next call into the library.
                let header = unsafe { message.read_unaligned() };
                if header.id == RECV_ID_QUIT {
                    return Messages::Quit;
                }
                if header.id == RECV_ID_EXCEPTION
                    && (size as usize) >= size_of::<ExceptionMessage>()
                {
                    // SAFETY: as above, and `size` was checked to hold the exception number.
                    let exception = unsafe { message.cast::<ExceptionMessage>().read_unaligned() };
                    complaint = Some(exception.exception);
                }
            }
            Messages::Running(complaint)
        }
    }

    /// The link to the sim as an [`AxisSink`]. Tries to reach the sim every two
    /// seconds until it is there.
    pub struct SimLink {
        library: Option<Library>,
        connection: Option<Connection>,
        next_attempt: Instant,
        state: SimState,
    }

    impl SimLink {
        pub fn new(now: Instant) -> Self {
            Self {
                library: None,
                connection: None,
                next_attempt: now,
                state: SimState::Waiting("starting".to_owned()),
            }
        }

        fn drop_connection(&mut self, now: Instant, reason: String) {
            if let (Some(library), Some(connection)) = (&self.library, self.connection.take()) {
                library.disconnect(connection);
            }
            self.next_attempt = now + RETRY;
            self.state = SimState::Waiting(reason);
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
    }

    impl AxisSink for SimLink {
        fn maintain(&mut self, now: Instant) -> SimState {
            if let (Some(library), Some(connection)) = (&self.library, &self.connection) {
                match library.read_messages(connection) {
                    Messages::Running(Some(complaint)) => {
                        self.state = SimState::Connected {
                            complaint: Some(complaint),
                        };
                    }
                    Messages::Running(None) => {}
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

    use super::{SimLinkError, SimState};
    use crate::control::AxisSink;
    use crate::rate::SimAxes;

    /// Stand-in on systems other than Windows: the window and the controller work,
    /// nothing is sent anywhere.
    pub struct SimLink;

    impl SimLink {
        pub fn new(_now: Instant) -> Self {
            Self
        }
    }

    impl AxisSink for SimLink {
        fn maintain(&mut self, _now: Instant) -> SimState {
            SimState::WindowsOnly
        }

        fn send(&mut self, _axes: SimAxes, _now: Instant) -> Result<(), SimLinkError> {
            Err(SimLinkError::NotConnected)
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_the_connected_state_counts_as_connected() {
        assert!(!SimState::WindowsOnly.is_connected());
        assert!(!SimState::LibraryMissing.is_connected());
        assert!(!SimState::Waiting("not running".to_owned()).is_connected());
        assert!(SimState::Connected { complaint: None }.is_connected());
        assert!(SimState::Connected { complaint: Some(7) }.is_connected());
    }
}
