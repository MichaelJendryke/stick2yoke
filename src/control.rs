//! The background loop: read the stick and the sim, move the yoke, send it to the sim.
//!
//! The loop runs in its own thread, 100 times a second, so it keeps going while the
//! window is hidden behind the sim. The controller and the sim sit behind two small
//! traits, which lets the loop be tested without either.

use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::dualsense::{DualSenseSource, Link, Report, ReportKind};
use crate::levers::{Lever, LeverInput, LeverReadings, LeverStatus, Levers, SimLeverValue};
use crate::look::{CAMERA_BLOCK_SIZE, CameraLink, CameraSeat, LookStatus, MouseLook};
use crate::mouse::{Pointer, SystemPointer};
use crate::rate::{RumbleStrength, Settings, SimAxes, Stick, Turn, Yoke, YokeEngine};
use crate::simlink::{SimLink, SimLinkError, SimReadings, SimState};
use crate::trim::TrimReadings;

/// Time between two rounds of the loop.
const ROUND: Duration = Duration::from_millis(10);
/// A controller that sends full reports sends them all the time. If none arrives for
/// this long, the controller is taken as gone and the yoke stops.
const SILENCE_LIMIT: Duration = Duration::from_millis(250);

/// What the controller said in one round.
#[derive(Debug, Clone, PartialEq)]
pub enum ControllerPoll {
    /// No PS5 controller is connected.
    Missing,
    /// A controller is there but cannot be used. The text says why.
    Blocked(String),
    /// Connected, no new report since the last round.
    Idle,
    /// Connected, this is the newest report.
    Report(Report),
}

/// The controller: where the stick state comes from, and what can rumble.
pub trait StickSource {
    fn poll(&mut self, now: Instant) -> ControllerPoll;

    /// Called every round with the rumble wanted right now. The controller is only
    /// written to when that is needed.
    fn rumble(&mut self, strength: RumbleStrength, now: Instant);
}

/// The sim: where the yoke position goes, and where the flight values come from.
pub trait Simulator {
    /// Called once per round: keeps the link up, takes in what the sim sent and says
    /// how the link stands.
    fn maintain(&mut self, now: Instant) -> SimState;

    /// Sends both axis values. On failure the link is dropped and built up again.
    fn send(&mut self, axes: SimAxes, now: Instant) -> Result<(), SimLinkError>;

    /// The newest values read from the sim. `None` while they are not known.
    fn readings(&self) -> Option<SimReadings>;

    // The sim's add-on camera, for the camera that follows the mouse. A sim without
    // one, as on systems other than Windows, keeps these as they are.

    /// How the add-on camera stands.
    fn camera_link(&self) -> CameraLink {
        CameraLink::Unavailable("this build cannot reach the sim's camera".to_owned())
    }

    /// Where the sim's own camera sat when the add-on camera was last asked for.
    /// `None` until the sim has answered.
    fn camera_seat(&self) -> Option<CameraSeat> {
        None
    }

    /// Asks where the sim's own camera sits, then asks for the add-on camera.
    fn start_camera(&mut self) {}

    /// Sets the add-on camera from a block of camera settings.
    fn place_camera(&mut self, _block: &[u8; CAMERA_BLOCK_SIZE]) {}

    /// Hands the add-on camera back.
    fn stop_camera(&mut self) {}

    /// Where the sim says the three trims are. `None` while that is not known, and
    /// with a sim that does not report them, as on systems other than Windows.
    fn trim_readings(&self) -> Option<TrimReadings> {
        None
    }

    // The power and propeller levers. A sim that does not report them, as on systems
    // other than Windows, keeps these as they are.

    /// Where the sim says the levers are. `None` while that is not known.
    fn lever_readings(&self) -> Option<LeverReadings> {
        None
    }

    /// Whether the sim shows the cockpit view. `None` while that is not known.
    fn cockpit_view(&self) -> Option<bool> {
        None
    }

    /// Why the levers cannot be set, if the sim refused their inputs.
    fn lever_trouble(&self) -> Option<String> {
        None
    }

    /// Sets a lever. On failure the link is dropped and built up again.
    fn send_lever(
        &mut self,
        _lever: Lever,
        _value: SimLeverValue,
        _now: Instant,
    ) -> Result<(), SimLinkError> {
        Err(SimLinkError::NotConnected)
    }
}

/// State of the controller, shown in the window.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum ControllerState {
    #[default]
    Missing,
    Blocked(String),
    /// Connected. How is known from the first report on.
    Connected(Option<Link>),
}

/// What the yoke is doing.
#[derive(Debug, Clone, Copy, PartialEq, Default)]
pub struct Motion {
    pub yoke: Yoke,
    /// How fast the yoke really moves.
    pub turn: Turn,
    /// The stick is left out because the autopilot is on.
    pub standing_aside: bool,
}

/// What the loop reports to the window after each round.
#[derive(Debug, Clone, PartialEq)]
pub struct Status {
    controller: ControllerState,
    sim: SimState,
    flight: Option<SimReadings>,
    motion: Motion,
    look: LookStatus,
    levers: LeverStatus,
    lever_readings: Option<LeverReadings>,
    trim: Option<TrimReadings>,
}

impl Status {
    pub fn new(
        controller: ControllerState,
        sim: SimState,
        flight: Option<SimReadings>,
        motion: Motion,
        look: LookStatus,
    ) -> Self {
        Self {
            controller,
            sim,
            flight,
            motion,
            look,
            levers: LeverStatus::Off,
            lever_readings: None,
            trim: None,
        }
    }

    /// The same status with where the sim says the three trims are.
    #[must_use]
    pub fn with_trim(mut self, trim: Option<TrimReadings>) -> Self {
        self.trim = trim;
        self
    }

    /// Where the sim says the three trims are. `None` while that is not known.
    pub fn trim(&self) -> Option<TrimReadings> {
        self.trim
    }

    /// The same status with what the lever part is doing and where the sim says the
    /// levers are.
    #[must_use]
    pub fn with_levers(mut self, levers: LeverStatus, readings: Option<LeverReadings>) -> Self {
        self.levers = levers;
        self.lever_readings = readings;
        self
    }

    /// What the lever part is doing.
    pub fn levers(&self) -> &LeverStatus {
        &self.levers
    }

    /// Where the sim says the levers are. `None` while that is not known.
    pub fn lever_readings(&self) -> Option<LeverReadings> {
        self.lever_readings
    }

    fn starting() -> Self {
        Self::new(
            ControllerState::Missing,
            SimState::Waiting("starting".to_owned()),
            None,
            Motion::default(),
            LookStatus::Off,
        )
    }

    /// What the camera that follows the mouse is doing.
    pub fn look(&self) -> &LookStatus {
        &self.look
    }

    pub fn controller(&self) -> &ControllerState {
        &self.controller
    }

    pub fn sim(&self) -> &SimState {
        &self.sim
    }

    /// The values read from the sim. `None` while they are not known.
    pub fn flight(&self) -> Option<SimReadings> {
        self.flight
    }

    /// How fast the yoke really moves.
    pub fn turn(&self) -> Turn {
        self.motion.turn
    }

    pub fn yoke(&self) -> Yoke {
        self.motion.yoke
    }

    /// Whether the stick is left out because the autopilot is on.
    pub fn standing_aside(&self) -> bool {
        self.motion.standing_aside
    }
}

/// The rumble wanted right now: the setting's strength while the stall warning is on
/// and the aircraft is off the ground, otherwise none.
fn wanted_rumble(settings: &Settings, flight: Option<SimReadings>) -> RumbleStrength {
    match flight {
        Some(flight) if flight.stall_warning() && !flight.on_ground() => settings.stall_rumble,
        Some(_) => RumbleStrength::OFF,
        None => RumbleStrength::OFF,
    }
}

/// The time, kind and link of the last report: to notice a controller that went
/// silent, and to know how it is connected.
#[derive(Debug, Clone, Copy)]
struct LastReport {
    at: Instant,
    kind: ReportKind,
    link: Link,
}

/// One round after the other: stick and flight values in, yoke position out. Then,
/// apart from that, the levers and the camera that follows the mouse.
pub struct ControlLoop<S, M, P> {
    source: S,
    sim: M,
    pointer: P,
    engine: YokeEngine,
    levers: Levers,
    look: MouseLook,
    stick: Stick,
    /// What the right stick and R1 say for the levers.
    lever_input: LeverInput,
    last_report: Option<LastReport>,
    /// The values the sim has, as far as this program knows. `None` forces a send.
    last_sent: Option<SimAxes>,
    sim_connected: bool,
    last_round: Instant,
}

impl<S: StickSource, M: Simulator, P: Pointer> ControlLoop<S, M, P> {
    pub fn new(source: S, sim: M, pointer: P, now: Instant) -> Self {
        Self {
            source,
            sim,
            pointer,
            engine: YokeEngine::default(),
            levers: Levers::default(),
            look: MouseLook::default(),
            stick: Stick::REST,
            lever_input: LeverInput::REST,
            last_report: None,
            // The sim's yoke is taken to be at neutral, so nothing is sent until the
            // stick is moved or pressed.
            last_sent: Some(SimAxes::NEUTRAL),
            sim_connected: false,
            last_round: now,
        }
    }

    pub fn round(&mut self, now: Instant, settings: &Settings) -> Status {
        let elapsed = now.saturating_duration_since(self.last_round);
        self.last_round = now;

        let controller = self.read_stick(now);

        let sim = self.sim.maintain(now);
        let flight = self.sim.readings();
        let connected = sim.is_connected();
        if connected && !self.sim_connected {
            // A fresh link: the sim's yoke is taken to be at neutral. Start from there
            // and send nothing, so a new flight does not begin with a deflected yoke.
            self.engine.centre();
            self.last_sent = Some(SimAxes::NEUTRAL);
        }
        self.sim_connected = connected;

        let standing_aside =
            settings.autopilot_stand_aside && flight.is_some_and(SimReadings::autopilot_on);
        let turn = if standing_aside {
            // The autopilot flies. The yoke goes to neutral, which the rule "send only
            // what changed" passes on to the sim once, and stays there.
            self.engine.stand_aside(self.stick);
            Turn::default()
        } else {
            let step = self.engine.step(
                self.stick,
                settings,
                flight.map(SimReadings::airspeed),
                elapsed,
            );
            if step.centred() {
                // A press always tells the sim, also when this program thinks the yoke
                // is at neutral already.
                self.last_sent = None;
            }
            step.turn()
        };

        let sim = if connected {
            self.send_if_changed(now, settings, sim)
        } else {
            sim
        };
        self.source.rumble(wanted_rumble(settings, flight), now);

        // The levers and the camera that follows the mouse run after the yoke part
        // and apart from it.
        let levers = self
            .levers
            .round(now, settings, self.lever_input, elapsed, &mut self.sim);
        let look = self
            .look
            .round(now, &settings.mouse_look, &mut self.sim, &mut self.pointer);

        Status::new(
            controller,
            sim,
            flight,
            Motion {
                yoke: self.engine.yoke(),
                turn,
                standing_aside,
            },
            look,
        )
        .with_levers(levers, self.sim.lever_readings())
        .with_trim(self.sim.trim_readings())
    }

    /// Hands back what the program holds in the sim. For when the program closes.
    pub fn shut_down(&mut self) {
        self.look.shut_down(&mut self.sim);
    }

    fn read_stick(&mut self, now: Instant) -> ControllerState {
        match self.source.poll(now) {
            ControllerPoll::Missing => {
                self.forget_stick();
                ControllerState::Missing
            }
            ControllerPoll::Blocked(reason) => {
                self.forget_stick();
                ControllerState::Blocked(reason)
            }
            ControllerPoll::Idle => {
                if self.silent_too_long(now) {
                    self.stick = Stick::REST;
                    self.lever_input = LeverInput::REST;
                }
                ControllerState::Connected(self.last_report.map(|last| last.link))
            }
            ControllerPoll::Report(report) => {
                self.stick = report.stick();
                self.lever_input = report.levers();
                self.last_report = Some(LastReport {
                    at: now,
                    kind: report.kind(),
                    link: report.link(),
                });
                ControllerState::Connected(Some(report.link()))
            }
        }
    }

    fn forget_stick(&mut self) {
        self.stick = Stick::REST;
        self.lever_input = LeverInput::REST;
        self.last_report = None;
    }

    /// Whether a controller that should send all the time has stopped doing so.
    fn silent_too_long(&self, now: Instant) -> bool {
        let Some(last) = self.last_report else {
            return false;
        };
        match last.kind {
            ReportKind::Full => now.saturating_duration_since(last.at) > SILENCE_LIMIT,
            // Not known to arrive all the time, so silence alone says nothing. A lost
            // controller of this kind is noticed when reading from it fails.
            ReportKind::Short => false,
        }
    }

    fn send_if_changed(&mut self, now: Instant, settings: &Settings, sim: SimState) -> SimState {
        let axes = self.engine.yoke().sim_axes(settings);
        if self.last_sent == Some(axes) {
            return sim;
        }
        match self.sim.send(axes, now) {
            Ok(()) => {
                self.last_sent = Some(axes);
                sim
            }
            Err(error) => {
                self.sim_connected = false;
                SimState::Waiting(error.to_string())
            }
        }
    }
}

/// The newest status and when it was written.
struct Published {
    status: Status,
    at: Instant,
}

/// What the loop and the window share.
pub struct Shared {
    settings: Mutex<Settings>,
    published: Mutex<Published>,
    stop: AtomicBool,
}

/// The shared values are plain data that is valid after every write, so a lock left
/// behind by a panicking thread is still safe to use.
fn lock<T>(mutex: &Mutex<T>) -> MutexGuard<'_, T> {
    mutex.lock().unwrap_or_else(PoisonError::into_inner)
}

impl Shared {
    pub fn new(now: Instant) -> Self {
        Self {
            settings: Mutex::new(Settings::default()),
            published: Mutex::new(Published {
                status: Status::starting(),
                at: now,
            }),
            stop: AtomicBool::new(false),
        }
    }

    pub fn settings(&self) -> Settings {
        *lock(&self.settings)
    }

    pub fn set_settings(&self, settings: Settings) {
        *lock(&self.settings) = settings;
    }

    pub fn status(&self) -> Status {
        lock(&self.published).status.clone()
    }

    /// Time since the loop last reported. Grows only when the loop has stopped.
    pub fn status_age(&self, now: Instant) -> Duration {
        now.saturating_duration_since(lock(&self.published).at)
    }

    fn publish(&self, status: Status, now: Instant) {
        *lock(&self.published) = Published { status, at: now };
    }

    /// Asks the loop to end after its current round.
    pub fn request_stop(&self) {
        self.stop.store(true, Ordering::Relaxed);
    }

    fn stop_requested(&self) -> bool {
        self.stop.load(Ordering::Relaxed)
    }
}

/// Starts the loop with the real controller and the real sim link.
pub fn spawn(shared: Arc<Shared>) -> io::Result<JoinHandle<()>> {
    thread::Builder::new()
        .name("control".to_owned())
        .spawn(move || {
            let start = Instant::now();
            let mut control = ControlLoop::new(
                DualSenseSource::new(start),
                SimLink::new(start),
                SystemPointer,
                start,
            );
            while !shared.stop_requested() {
                let now = Instant::now();
                let status = control.round(now, &shared.settings());
                shared.publish(status, now);
                thread::sleep(ROUND);
            }
            control.shut_down();
        })
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::rc::Rc;

    use super::*;
    use crate::mouse::SimWindow;
    use crate::rate::{Airspeed, Deflection, ReturnStrength, SimAxisValue};

    /// A controller that says whatever the test last put in, and notes the rumble it
    /// is asked for.
    struct FakeController {
        poll: ControllerPoll,
        rumble: RumbleStrength,
    }

    struct FakeSource(Rc<RefCell<FakeController>>);

    impl StickSource for FakeSource {
        fn poll(&mut self, _now: Instant) -> ControllerPoll {
            self.0.borrow().poll.clone()
        }

        fn rumble(&mut self, strength: RumbleStrength, _now: Instant) {
            self.0.borrow_mut().rumble = strength;
        }
    }

    /// A sim in the state the test sets, recording what it is sent.
    struct FakeSim {
        state: SimState,
        readings: Option<SimReadings>,
        fail_sends: bool,
        sent: Vec<SimAxes>,
        camera: CameraLink,
        camera_started: usize,
        camera_stopped: usize,
        camera_placed: usize,
        levers: Option<LeverReadings>,
        cockpit: Option<bool>,
        levers_sent: Vec<(Lever, i32)>,
        trim: Option<TrimReadings>,
    }

    struct FakeSimLink(Rc<RefCell<FakeSim>>);

    impl Simulator for FakeSimLink {
        fn maintain(&mut self, _now: Instant) -> SimState {
            self.0.borrow().state.clone()
        }

        fn send(&mut self, axes: SimAxes, _now: Instant) -> Result<(), SimLinkError> {
            let mut sim = self.0.borrow_mut();
            if sim.fail_sends {
                return Err(SimLinkError::NotConnected);
            }
            sim.sent.push(axes);
            Ok(())
        }

        fn readings(&self) -> Option<SimReadings> {
            self.0.borrow().readings
        }

        fn camera_link(&self) -> CameraLink {
            self.0.borrow().camera.clone()
        }

        fn camera_seat(&self) -> Option<CameraSeat> {
            Some(CameraSeat::AT_EYE_POINT)
        }

        fn start_camera(&mut self) {
            self.0.borrow_mut().camera_started += 1;
        }

        fn place_camera(&mut self, _block: &[u8; CAMERA_BLOCK_SIZE]) {
            self.0.borrow_mut().camera_placed += 1;
        }

        fn stop_camera(&mut self) {
            self.0.borrow_mut().camera_stopped += 1;
        }

        fn lever_readings(&self) -> Option<LeverReadings> {
            self.0.borrow().levers
        }

        fn trim_readings(&self) -> Option<TrimReadings> {
            self.0.borrow().trim
        }

        fn cockpit_view(&self) -> Option<bool> {
            self.0.borrow().cockpit
        }

        fn send_lever(
            &mut self,
            lever: Lever,
            value: SimLeverValue,
            _now: Instant,
        ) -> Result<(), SimLinkError> {
            self.0.borrow_mut().levers_sent.push((lever, value.get()));
            Ok(())
        }
    }

    /// A screen with the sim's window in front, a cursor that stays where it is put,
    /// and a mouse wheel the test presses.
    struct FakePointer {
        cursor: (i32, i32),
        wheel: bool,
    }

    impl Pointer for FakePointer {
        fn sim_window_in_front(&mut self) -> Option<SimWindow> {
            SimWindow::new((960, 540), 1920)
        }

        fn cursor(&mut self) -> Option<(i32, i32)> {
            Some(self.cursor)
        }

        fn move_cursor(&mut self, to: (i32, i32)) {
            self.cursor = to;
        }

        fn wheel_pressed(&mut self) -> bool {
            self.wheel
        }
    }

    /// The loop with a fake controller and a fake sim, and a clock the test advances.
    struct Bench {
        control: ControlLoop<FakeSource, FakeSimLink, FakePointer>,
        controller: Rc<RefCell<FakeController>>,
        sim: Rc<RefCell<FakeSim>>,
        settings: Settings,
        now: Instant,
    }

    impl Bench {
        fn new(sim_state: SimState) -> Self {
            let controller = Rc::new(RefCell::new(FakeController {
                poll: ControllerPoll::Missing,
                rumble: RumbleStrength::OFF,
            }));
            let sim = Rc::new(RefCell::new(FakeSim {
                state: sim_state,
                readings: None,
                fail_sends: false,
                sent: Vec::new(),
                camera: CameraLink::Free,
                camera_started: 0,
                camera_stopped: 0,
                camera_placed: 0,
                levers: None,
                cockpit: None,
                levers_sent: Vec::new(),
                trim: None,
            }));
            let now = Instant::now();
            let settings = Settings::plain(50.0);
            Self {
                control: ControlLoop::new(
                    FakeSource(Rc::clone(&controller)),
                    FakeSimLink(Rc::clone(&sim)),
                    FakePointer {
                        cursor: (200, 200),
                        wheel: false,
                    },
                    now,
                ),
                controller,
                sim,
                settings,
                now,
            }
        }

        /// A bench whose sim link is already up. The first round with a fresh link
        /// starts the yoke from neutral, so that round is run here.
        fn connected() -> Self {
            let mut bench = Self::new(SimState::Connected { complaint: None });
            bench.run(1);
            bench
        }

        /// A connected bench in flight: return switched on, the sim reporting values.
        fn flying(knots: f32) -> Self {
            let mut bench = Self::connected();
            bench.settings.return_strength = ReturnStrength::from_percent_per_second(100.0);
            bench.set_flight(flight(knots));
            bench
        }

        fn set_controller(&mut self, poll: ControllerPoll) {
            self.controller.borrow_mut().poll = poll;
        }

        fn set_flight(&mut self, readings: SimReadings) {
            self.sim.borrow_mut().readings = Some(readings);
        }

        /// Runs `rounds` rounds of 10 ms each and returns the last status.
        fn run(&mut self, rounds: usize) -> Status {
            let mut status = Status::starting();
            for _ in 0..rounds {
                self.now += ROUND;
                status = self.control.round(self.now, &self.settings);
            }
            status
        }

        fn sent(&self) -> Vec<SimAxes> {
            self.sim.borrow().sent.clone()
        }

        fn rumble(&self) -> RumbleStrength {
            self.controller.borrow().rumble
        }

        /// Holds the mouse wheel down or lets it go.
        fn set_wheel(&mut self, pressed: bool) {
            self.control.pointer.wheel = pressed;
        }
    }

    fn report(x: f32, y: f32, pressed: bool, kind: ReportKind) -> ControllerPoll {
        let link = match kind {
            ReportKind::Full => Link::Cable,
            ReportKind::Short => Link::Bluetooth,
        };
        ControllerPoll::Report(Report::new(
            Stick::new(Deflection::new(x), Deflection::new(y), pressed),
            kind,
            link,
        ))
    }

    fn full(x: f32, y: f32, pressed: bool) -> ControllerPoll {
        report(x, y, pressed, ReportKind::Full)
    }

    /// In the air at `knots`, autopilot off, no stall warning.
    fn flight(knots: f32) -> SimReadings {
        SimReadings::new(Airspeed::from_knots(knots), false, false, false)
    }

    fn autopilot_on(knots: f32) -> SimReadings {
        SimReadings::new(Airspeed::from_knots(knots), true, false, false)
    }

    fn stalling(on_ground: bool) -> SimReadings {
        SimReadings::new(Airspeed::from_knots(60.0), false, true, on_ground)
    }

    #[test]
    fn full_stick_turns_the_yoke_at_the_set_speed() {
        let mut bench = Bench::connected();
        bench.set_controller(full(1.0, 0.0, false));

        let status = bench.run(100);

        assert!((status.yoke().roll().value() - 0.5).abs() < 1e-3);
        assert_eq!(status.yoke().pitch().value(), 0.0);
        assert_eq!(
            status.controller(),
            &ControllerState::Connected(Some(Link::Cable))
        );
        assert!((status.turn().roll().percent_per_second() - 50.0).abs() < 0.01);
    }

    #[test]
    fn the_yoke_holds_when_the_stick_returns_to_rest() {
        let mut bench = Bench::connected();
        bench.set_controller(full(-1.0, 1.0, false));
        let moved = bench.run(50);

        bench.set_controller(full(0.0, 0.0, false));
        let rested = bench.run(300);

        assert!(moved.yoke().roll().value() < 0.0);
        assert!(moved.yoke().pitch().value() > 0.0);
        assert_eq!(rested.yoke(), moved.yoke());
    }

    #[test]
    fn nothing_is_sent_until_the_stick_moves() {
        let mut bench = Bench::connected();
        bench.set_controller(full(0.0, 0.0, false));

        bench.run(100);

        assert!(bench.sent().is_empty());
    }

    #[test]
    fn a_moving_yoke_is_sent_to_the_sim() {
        let mut bench = Bench::connected();
        bench.set_controller(full(1.0, 0.0, false));

        let status = bench.run(100);

        let sent = bench.sent();
        let last = sent.last().expect("a moving yoke must be sent");
        assert_eq!(*last, status.yoke().sim_axes(&bench.settings));
        // A yoke turned right is a negative value for the sim.
        assert!(last.ailerons().get() < -8000);
        assert_eq!(last.elevator(), SimAxisValue::NEUTRAL);
    }

    #[test]
    fn a_resting_yoke_is_not_sent_again() {
        let mut bench = Bench::connected();
        bench.set_controller(full(1.0, 0.0, false));
        bench.run(50);
        let sent_while_moving = bench.sent().len();

        bench.set_controller(full(0.0, 0.0, false));
        bench.run(200);

        assert_eq!(bench.sent().len(), sent_while_moving);
    }

    #[test]
    fn reverse_mirrors_what_is_sent_but_not_the_yoke() {
        let mut bench = Bench::connected();
        bench.settings.roll.reverse = true;
        bench.set_controller(full(1.0, 0.0, false));

        let status = bench.run(100);

        let sent = bench.sent();
        let last = sent.last().expect("a moving yoke must be sent");
        assert!(status.yoke().roll().value() > 0.0);
        assert!(last.ailerons().get() > 8000);
    }

    #[test]
    fn pressing_the_stick_centres_both_axes_and_tells_the_sim() {
        let mut bench = Bench::connected();
        bench.set_controller(full(1.0, -1.0, false));
        bench.run(50);

        bench.set_controller(full(0.0, 0.0, true));
        let status = bench.run(1);

        assert_eq!(status.yoke(), Yoke::NEUTRAL);
        assert_eq!(bench.sent().last(), Some(&SimAxes::NEUTRAL));
    }

    #[test]
    fn holding_the_press_does_not_keep_the_yoke_centred() {
        let mut bench = Bench::connected();
        bench.set_controller(full(0.0, 0.0, true));
        bench.run(1);

        bench.set_controller(full(1.0, 0.0, true));
        let status = bench.run(50);

        assert!(status.yoke().roll().value() > 0.2);
    }

    #[test]
    fn a_press_tells_the_sim_even_if_the_yoke_never_moved() {
        let mut bench = Bench::connected();
        bench.set_controller(full(0.0, 0.0, false));
        bench.run(10);

        bench.set_controller(full(0.0, 0.0, true));
        bench.run(10);

        assert_eq!(bench.sent(), vec![SimAxes::NEUTRAL]);
    }

    #[test]
    fn a_lost_controller_stops_the_yoke() {
        let mut bench = Bench::connected();
        bench.set_controller(full(1.0, 0.0, false));
        let moved = bench.run(50);

        bench.set_controller(ControllerPoll::Missing);
        let lost = bench.run(100);

        assert_eq!(lost.controller(), &ControllerState::Missing);
        assert_eq!(lost.yoke(), moved.yoke());
        assert_eq!(lost.turn(), Turn::default());
    }

    #[test]
    fn a_blocked_controller_is_reported_with_its_reason() {
        let mut bench = Bench::connected();
        bench.set_controller(ControllerPoll::Blocked("access denied".to_owned()));

        let status = bench.run(1);

        assert_eq!(
            status.controller(),
            &ControllerState::Blocked("access denied".to_owned())
        );
        assert_eq!(status.yoke(), Yoke::NEUTRAL);
    }

    #[test]
    fn the_controller_state_says_how_it_is_connected() {
        let mut bench = Bench::connected();

        bench.set_controller(ControllerPoll::Idle);
        let before_any_report = bench.run(1);
        bench.set_controller(report(0.0, 0.0, false, ReportKind::Short));
        let by_bluetooth = bench.run(1);
        bench.set_controller(ControllerPoll::Idle);
        let quiet = bench.run(1);

        assert_eq!(
            before_any_report.controller(),
            &ControllerState::Connected(None)
        );
        assert_eq!(
            by_bluetooth.controller(),
            &ControllerState::Connected(Some(Link::Bluetooth))
        );
        assert_eq!(
            quiet.controller(),
            &ControllerState::Connected(Some(Link::Bluetooth))
        );
    }

    #[test]
    fn a_silent_controller_with_full_reports_stops_the_yoke() {
        let mut bench = Bench::connected();
        bench.set_controller(full(1.0, 0.0, false));
        bench.run(10);

        // No more reports, as when the radio link drops with the stick pushed.
        bench.set_controller(ControllerPoll::Idle);
        let at_limit = bench.run(30);
        let later = bench.run(100);

        assert_eq!(later.yoke(), at_limit.yoke());
        assert_eq!(later.turn(), Turn::default());
    }

    #[test]
    fn a_quiet_controller_with_short_reports_keeps_turning() {
        let mut bench = Bench::connected();
        bench.set_controller(report(1.0, 0.0, false, ReportKind::Short));
        bench.run(10);

        bench.set_controller(ControllerPoll::Idle);
        let early = bench.run(30);
        let later = bench.run(30);

        assert!(later.yoke().roll().value() > early.yoke().roll().value());
    }

    #[test]
    fn a_fresh_sim_link_starts_from_neutral_and_sends_nothing() {
        let mut bench = Bench::new(SimState::Waiting("not running".to_owned()));
        bench.set_controller(full(1.0, 0.0, false));
        let before = bench.run(50);
        bench.set_controller(full(0.0, 0.0, false));

        bench.sim.borrow_mut().state = SimState::Connected { complaint: None };
        let after = bench.run(10);

        assert!(before.yoke().roll().value() > 0.0);
        assert_eq!(after.yoke(), Yoke::NEUTRAL);
        assert!(bench.sent().is_empty());
    }

    #[test]
    fn without_the_sim_the_yoke_still_follows_the_stick() {
        let mut bench = Bench::new(SimState::LibraryMissing);
        bench.set_controller(full(0.0, -1.0, false));

        let status = bench.run(100);

        assert!((status.yoke().pitch().value() + 0.5).abs() < 1e-3);
        assert_eq!(status.sim(), &SimState::LibraryMissing);
        assert!(bench.sent().is_empty());
    }

    #[test]
    fn a_failed_send_shows_as_waiting() {
        let mut bench = Bench::connected();
        bench.sim.borrow_mut().fail_sends = true;
        bench.set_controller(full(1.0, 0.0, false));

        let status = bench.run(1);

        assert_eq!(
            status.sim(),
            &SimState::Waiting(SimLinkError::NotConnected.to_string())
        );
    }

    #[test]
    fn a_stalled_loop_does_not_make_the_yoke_jump() {
        let mut bench = Bench::connected();
        bench.set_controller(full(1.0, 0.0, false));
        bench.run(1);
        let before = bench.control.engine.yoke().roll().value();

        bench.now += Duration::from_secs(5);
        let status = bench.control.round(bench.now, &bench.settings);

        let moved = status.yoke().roll().value() - before;
        assert!(moved > 0.0);
        assert!(moved < 0.05);
    }

    #[test]
    fn in_flight_a_free_yoke_comes_back_and_the_sim_is_told() {
        let mut bench = Bench::flying(150.0);
        bench.set_controller(full(1.0, -1.0, false));
        let pushed = bench.run(50);

        bench.set_controller(full(0.0, 0.0, false));
        let freed = bench.run(100);

        assert!(pushed.yoke().roll().value() > 0.15);
        assert!(freed.yoke().roll().value() > 0.0);
        assert!(freed.yoke().roll().value() < pushed.yoke().roll().value() / 2.0);
        assert!(freed.yoke().pitch().value() > pushed.yoke().pitch().value() / 2.0);
        // The return shows as movement toward neutral: against the push.
        assert!(freed.turn().roll().percent_per_second() < 0.0);
        assert_eq!(
            bench.sent().last(),
            Some(&freed.yoke().sim_axes(&bench.settings))
        );
    }

    #[test]
    fn the_yoke_comes_back_faster_at_higher_airspeed() {
        let mut slow = Bench::flying(90.0);
        let mut fast = Bench::flying(200.0);
        for bench in [&mut slow, &mut fast] {
            bench.set_controller(full(1.0, 0.0, false));
            bench.run(20);
            bench.set_controller(full(0.0, 0.0, false));
        }
        let (slow_start, fast_start) = (
            slow.control.engine.yoke().roll().value(),
            fast.control.engine.yoke().roll().value(),
        );

        let slow_after = slow.run(50).yoke().roll().value();
        let fast_after = fast.run(50).yoke().roll().value();

        assert!(fast_after / fast_start < slow_after / slow_start);
    }

    #[test]
    fn standing_still_the_yoke_stays_where_it_is() {
        let mut bench = Bench::flying(0.0);
        bench.set_controller(full(1.0, 0.0, false));
        let pushed = bench.run(50);

        bench.set_controller(full(0.0, 0.0, false));
        let freed = bench.run(300);

        assert_eq!(freed.yoke(), pushed.yoke());
    }

    #[test]
    fn without_values_from_the_sim_the_yoke_stays_where_it_is() {
        let mut bench = Bench::connected();
        bench.settings.return_strength = ReturnStrength::from_percent_per_second(300.0);
        bench.set_controller(full(1.0, 0.0, false));
        let pushed = bench.run(50);

        bench.set_controller(full(0.0, 0.0, false));
        let freed = bench.run(300);

        assert_eq!(freed.flight(), None);
        assert_eq!(freed.yoke(), pushed.yoke());
    }

    #[test]
    fn the_status_passes_on_what_the_sim_says() {
        let mut bench = Bench::flying(142.0);

        let status = bench.run(1);

        assert_eq!(status.flight(), Some(flight(142.0)));
        assert!(!status.standing_aside());
    }

    #[test]
    fn the_autopilot_coming_on_puts_the_yoke_to_neutral_once() {
        let mut bench = Bench::flying(0.0);
        bench.set_controller(full(1.0, 1.0, false));
        bench.run(50);
        let sent_before = bench.sent().len();

        bench.set_flight(autopilot_on(0.0));
        let status = bench.run(100);

        assert!(status.standing_aside());
        assert_eq!(status.yoke(), Yoke::NEUTRAL);
        assert_eq!(status.turn(), Turn::default());
        assert_eq!(bench.sent().last(), Some(&SimAxes::NEUTRAL));
        // One send for neutral, and nothing after it although the stick is still pushed.
        assert_eq!(bench.sent().len(), sent_before + 1);
    }

    #[test]
    fn the_autopilot_coming_on_with_the_yoke_at_neutral_sends_nothing() {
        let mut bench = Bench::flying(150.0);
        bench.set_controller(full(0.0, 0.0, false));
        bench.run(10);

        bench.set_flight(autopilot_on(150.0));
        bench.set_controller(full(1.0, -1.0, true));
        let status = bench.run(100);

        assert!(status.standing_aside());
        assert_eq!(status.yoke(), Yoke::NEUTRAL);
        assert!(bench.sent().is_empty());
    }

    #[test]
    fn after_the_autopilot_the_stick_works_again_from_neutral() {
        let mut bench = Bench::flying(0.0);
        bench.set_flight(autopilot_on(0.0));
        bench.set_controller(full(1.0, 0.0, false));
        let under_autopilot = bench.run(50);

        bench.set_flight(flight(0.0));
        let after = bench.run(100);

        assert_eq!(under_autopilot.yoke(), Yoke::NEUTRAL);
        assert!(!after.standing_aside());
        assert!((after.yoke().roll().value() - 0.5).abs() < 1e-3);
    }

    #[test]
    fn a_press_held_through_the_autopilot_is_not_a_new_press_afterwards() {
        let mut bench = Bench::flying(0.0);
        bench.set_flight(autopilot_on(0.0));
        bench.set_controller(full(0.0, 0.0, true));
        bench.run(10);

        bench.set_flight(flight(0.0));
        bench.run(10);

        assert!(bench.sent().is_empty());
    }

    #[test]
    fn with_the_setting_off_the_stick_works_under_the_autopilot() {
        let mut bench = Bench::flying(0.0);
        bench.settings.autopilot_stand_aside = false;
        bench.set_flight(autopilot_on(0.0));
        bench.set_controller(full(1.0, 0.0, false));

        let status = bench.run(100);

        assert!(!status.standing_aside());
        assert!((status.yoke().roll().value() - 0.5).abs() < 1e-3);
    }

    #[test]
    fn the_controller_rumbles_at_the_stall_warning_in_the_air() {
        let mut bench = Bench::flying(60.0);
        bench.run(1);
        let before = bench.rumble();

        bench.set_flight(stalling(false));
        bench.run(1);
        let in_the_stall = bench.rumble();

        bench.set_flight(flight(90.0));
        bench.run(1);
        let recovered = bench.rumble();

        assert_eq!(before, RumbleStrength::OFF);
        assert_eq!(in_the_stall, bench.settings.stall_rumble);
        assert!(in_the_stall.motor_value() > 0);
        assert_eq!(recovered, RumbleStrength::OFF);
    }

    #[test]
    fn no_rumble_on_the_ground_or_without_values_from_the_sim() {
        let mut on_ground = Bench::flying(0.0);
        on_ground.set_flight(stalling(true));
        on_ground.run(1);

        let mut unknown = Bench::connected();
        unknown.run(1);

        assert_eq!(on_ground.rumble(), RumbleStrength::OFF);
        assert_eq!(unknown.rumble(), RumbleStrength::OFF);
    }

    #[test]
    fn the_rumble_setting_sets_the_strength_and_zero_switches_it_off() {
        let mut strong = Bench::flying(60.0);
        strong.settings.stall_rumble = RumbleStrength::from_percent(100.0);
        strong.set_flight(stalling(false));
        strong.run(1);

        let mut off = Bench::flying(60.0);
        off.settings.stall_rumble = RumbleStrength::from_percent(0.0);
        off.set_flight(stalling(false));
        off.run(1);

        assert_eq!(strong.rumble().motor_value(), 255);
        assert_eq!(off.rumble().motor_value(), 0);
    }

    #[test]
    fn the_rumble_also_works_while_the_autopilot_flies() {
        let mut bench = Bench::flying(60.0);
        bench.set_flight(SimReadings::new(
            Airspeed::from_knots(60.0),
            true,
            true,
            false,
        ));

        let status = bench.run(1);

        assert!(status.standing_aside());
        assert_eq!(bench.rumble(), bench.settings.stall_rumble);
    }

    #[test]
    fn the_mouse_part_is_off_unless_its_box_is_ticked() {
        let mut bench = Bench::connected();
        bench.set_wheel(true);

        let status = bench.run(10);

        assert_eq!(status.look(), &LookStatus::Off);
        assert_eq!(bench.sim.borrow().camera_started, 0);
        assert_eq!(bench.control.pointer.cursor, (200, 200));
    }

    #[test]
    fn a_wheel_click_switches_the_camera_on_and_off() {
        let mut bench = Bench::connected();
        bench.settings.mouse_look.enabled = true;
        let ready = bench.run(1);

        bench.set_wheel(true);
        let starting = bench.run(1);
        bench.sim.borrow_mut().camera = CameraLink::Ours {
            sim_controlled: false,
        };
        let following = bench.run(5);
        bench.set_wheel(false);
        bench.run(1);
        bench.set_wheel(true);
        let off_again = bench.run(1);

        assert_eq!(ready.look(), &LookStatus::Ready);
        assert_eq!(starting.look(), &LookStatus::Starting);
        assert_eq!(following.look(), &LookStatus::Following);
        assert_eq!(bench.control.pointer.cursor, (960, 540));
        assert_eq!(off_again.look(), &LookStatus::Ready);
        let sim = bench.sim.borrow();
        assert_eq!(sim.camera_started, 1);
        assert_eq!(sim.camera_placed, 1);
        assert_eq!(sim.camera_stopped, 1);
    }

    #[test]
    fn the_mouse_part_leaves_the_yoke_part_alone() {
        let mut bench = Bench::connected();
        bench.settings.mouse_look.enabled = true;
        bench.set_controller(full(1.0, 0.0, false));
        bench.set_wheel(true);
        bench.sim.borrow_mut().camera = CameraLink::Ours {
            sim_controlled: false,
        };

        let status = bench.run(100);

        assert_eq!(status.look(), &LookStatus::Following);
        assert!((status.yoke().roll().value() - 0.5).abs() < 1e-3);
        assert!(!bench.sent().is_empty());
    }

    #[test]
    fn the_mouse_part_works_without_the_controller() {
        let mut bench = Bench::connected();
        bench.settings.mouse_look.enabled = true;
        bench.set_controller(ControllerPoll::Missing);
        bench.set_wheel(true);
        bench.sim.borrow_mut().camera = CameraLink::Ours {
            sim_controlled: false,
        };

        let status = bench.run(5);

        assert_eq!(status.controller(), &ControllerState::Missing);
        assert_eq!(status.look(), &LookStatus::Following);
    }

    #[test]
    fn closing_hands_the_camera_back() {
        let mut bench = Bench::connected();
        bench.settings.mouse_look.enabled = true;
        bench.set_wheel(true);
        bench.run(1);

        bench.control.shut_down();

        assert_eq!(bench.sim.borrow().camera_stopped, 1);
    }

    /// A report with the left stick at rest and the right stick pushed, with R1 or not.
    fn right_stick(push: f32, r1_held: bool) -> ControllerPoll {
        ControllerPoll::Report(
            Report::new(Stick::REST, ReportKind::Full, Link::Cable)
                .with_levers(LeverInput::new(Deflection::new(push), r1_held)),
        )
    }

    /// A connected bench in the cockpit with the lever part ticked and the sim
    /// reporting both levers.
    fn lever_bench() -> Bench {
        let mut bench = Bench::connected();
        bench.settings.levers.enabled = true;
        bench.sim.borrow_mut().levers = Some(LeverReadings::new(50.0, 100.0));
        bench.sim.borrow_mut().cockpit = Some(true);
        bench
    }

    #[test]
    fn the_status_carries_the_trims_once_the_sim_reports_them() {
        let position = |share: f32| {
            crate::trim::TrimPosition::from_share(share).expect("a number is a trim position")
        };
        let trims = TrimReadings::new(position(0.12), position(0.0), position(-0.03));
        let mut bench = Bench::connected();

        let before = bench.run(1);
        bench.sim.borrow_mut().trim = Some(trims);
        let after = bench.run(1);

        assert_eq!(before.trim(), None);
        assert_eq!(after.trim(), Some(trims));
    }

    #[test]
    fn the_lever_part_is_off_unless_its_box_is_ticked() {
        let mut bench = lever_bench();
        bench.settings.levers.enabled = false;
        bench.set_controller(right_stick(1.0, false));

        let status = bench.run(50);

        assert_eq!(status.levers(), &LeverStatus::Off);
        assert!(bench.sim.borrow().levers_sent.is_empty());
    }

    #[test]
    fn the_right_stick_moves_the_power_lever_and_with_r1_the_propeller_lever() {
        let mut bench = lever_bench();
        bench.set_controller(right_stick(1.0, false));
        let status = bench.run(50);
        let power_sends = bench.sim.borrow().levers_sent.len();

        bench.set_controller(right_stick(-1.0, true));
        bench.run(50);

        assert_eq!(status.levers(), &LeverStatus::Active);
        assert_eq!(
            status.lever_readings(),
            Some(LeverReadings::new(50.0, 100.0))
        );
        let sim = bench.sim.borrow();
        assert!(power_sends > 0);
        assert!(
            sim.levers_sent[..power_sends]
                .iter()
                .all(|(lever, _)| *lever == Lever::Power)
        );
        assert!(
            sim.levers_sent[power_sends..]
                .iter()
                .all(|(lever, _)| *lever == Lever::Propeller)
        );
        // Power went up from 50 %, the propeller down from 100 %.
        assert!(sim.levers_sent[power_sends - 1].1 > 8192);
        assert!(sim.levers_sent.last().expect("the propeller was sent").1 < 16383);
    }

    #[test]
    fn the_lever_part_leaves_the_yoke_alone_and_the_yoke_the_levers() {
        let mut bench = lever_bench();
        // Left stick full right, right stick at rest.
        bench.set_controller(full(1.0, 0.0, false));

        let status = bench.run(100);

        assert!((status.yoke().roll().value() - 0.5).abs() < 1e-3);
        assert!(bench.sim.borrow().levers_sent.is_empty());

        // Right stick pushed, left stick at rest: the yoke stays where it is.
        bench.set_controller(right_stick(1.0, false));
        let after = bench.run(50);

        assert_eq!(after.yoke(), status.yoke());
        assert!(!bench.sim.borrow().levers_sent.is_empty());
    }

    #[test]
    fn a_lost_controller_stops_the_levers() {
        let mut bench = lever_bench();
        bench.set_controller(right_stick(1.0, false));
        bench.run(20);
        let sent = bench.sim.borrow().levers_sent.len();

        bench.set_controller(ControllerPoll::Missing);
        bench.run(100);

        assert_eq!(bench.sim.borrow().levers_sent.len(), sent);
    }

    #[test]
    fn a_silent_controller_stops_the_levers() {
        let mut bench = lever_bench();
        bench.set_controller(right_stick(1.0, false));
        bench.run(10);

        // No more reports with the right stick pushed.
        bench.set_controller(ControllerPoll::Idle);
        bench.run(30);
        let sent = bench.sim.borrow().levers_sent.len();
        bench.run(100);

        assert_eq!(bench.sim.borrow().levers_sent.len(), sent);
    }

    #[test]
    fn outside_the_cockpit_the_status_says_so() {
        let mut bench = lever_bench();
        bench.sim.borrow_mut().cockpit = Some(false);
        bench.set_controller(right_stick(1.0, false));

        let status = bench.run(20);

        assert_eq!(status.levers(), &LeverStatus::NotInCockpit);
        assert!(bench.sim.borrow().levers_sent.is_empty());
    }

    #[test]
    fn the_window_sees_what_the_loop_publishes() {
        let start = Instant::now();
        let shared = Shared::new(start);
        let mut settings = Settings::default();
        settings.pitch.reverse = true;

        shared.set_settings(settings);
        shared.publish(Status::starting(), start + Duration::from_secs(1));

        assert_eq!(shared.settings(), settings);
        assert_eq!(shared.status(), Status::starting());
        assert_eq!(
            shared.status_age(start + Duration::from_secs(3)),
            Duration::from_secs(2)
        );
        assert!(!shared.stop_requested());
        shared.request_stop();
        assert!(shared.stop_requested());
    }
}
