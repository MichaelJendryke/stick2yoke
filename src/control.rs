//! The background loop: read the stick, move the yoke, send it to the sim.
//!
//! The loop runs in its own thread, 100 times a second, so it keeps going while the
//! window is hidden behind the sim. The controller and the sim sit behind two small
//! traits, which lets the loop be tested without either.

use std::io;
use std::sync::atomic::{AtomicBool, Ordering};
use std::sync::{Arc, Mutex, MutexGuard, PoisonError};
use std::thread::{self, JoinHandle};
use std::time::{Duration, Instant};

use crate::dualsense::{DualSenseSource, Report, ReportKind};
use crate::rate::{Settings, SimAxes, Stick, Turn, Yoke, YokeEngine};
use crate::simlink::{SimLink, SimLinkError, SimState};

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

/// Where the stick state comes from.
pub trait StickSource {
    fn poll(&mut self, now: Instant) -> ControllerPoll;
}

/// Where the yoke position goes.
pub trait AxisSink {
    /// Called once per round: keeps the link up and says how it stands.
    fn maintain(&mut self, now: Instant) -> SimState;

    /// Sends both axis values. On failure the link is dropped and built up again.
    fn send(&mut self, axes: SimAxes, now: Instant) -> Result<(), SimLinkError>;
}

/// State of the controller, shown in the window.
#[derive(Debug, Clone, PartialEq, Default)]
pub enum ControllerState {
    #[default]
    Missing,
    Blocked(String),
    Connected,
}

/// What the loop reports to the window after each round.
#[derive(Debug, Clone, PartialEq)]
pub struct Status {
    controller: ControllerState,
    sim: SimState,
    turn: Turn,
    yoke: Yoke,
}

impl Status {
    pub fn new(controller: ControllerState, sim: SimState, turn: Turn, yoke: Yoke) -> Self {
        Self {
            controller,
            sim,
            turn,
            yoke,
        }
    }

    fn starting() -> Self {
        Self::new(
            ControllerState::Missing,
            SimState::Waiting("starting".to_owned()),
            Turn::default(),
            Yoke::NEUTRAL,
        )
    }

    pub fn controller(&self) -> &ControllerState {
        &self.controller
    }

    pub fn sim(&self) -> &SimState {
        &self.sim
    }

    pub fn turn(&self) -> Turn {
        self.turn
    }

    pub fn yoke(&self) -> Yoke {
        self.yoke
    }
}

/// The time and kind of the last report, to notice a controller that went silent.
#[derive(Debug, Clone, Copy)]
struct LastReport {
    at: Instant,
    kind: ReportKind,
}

/// One round after the other: stick in, yoke position out.
pub struct ControlLoop<S, K> {
    source: S,
    sink: K,
    engine: YokeEngine,
    stick: Stick,
    last_report: Option<LastReport>,
    /// The values the sim has, as far as this program knows. `None` forces a send.
    last_sent: Option<SimAxes>,
    sim_connected: bool,
    last_round: Instant,
}

impl<S: StickSource, K: AxisSink> ControlLoop<S, K> {
    pub fn new(source: S, sink: K, now: Instant) -> Self {
        Self {
            source,
            sink,
            engine: YokeEngine::default(),
            stick: Stick::REST,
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
        let step = self.engine.step(self.stick, settings, elapsed);
        if step.centred() {
            // A press always tells the sim, also when this program thinks the yoke
            // is at neutral already.
            self.last_sent = None;
        }

        let sim = self.sink.maintain(now);
        let connected = sim.is_connected();
        if connected && !self.sim_connected {
            // A fresh link: the sim's yoke is taken to be at neutral. Start from there
            // and send nothing, so a new flight does not begin with a deflected yoke.
            self.engine.centre();
            self.last_sent = Some(SimAxes::NEUTRAL);
        }
        self.sim_connected = connected;
        let sim = if connected {
            self.send_if_changed(now, settings, sim)
        } else {
            sim
        };

        Status::new(controller, sim, step.turn(), self.engine.yoke())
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
                }
                ControllerState::Connected
            }
            ControllerPoll::Report(report) => {
                self.stick = report.stick();
                self.last_report = Some(LastReport {
                    at: now,
                    kind: report.kind(),
                });
                ControllerState::Connected
            }
        }
    }

    fn forget_stick(&mut self) {
        self.stick = Stick::REST;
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
        match self.sink.send(axes, now) {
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
            let mut control =
                ControlLoop::new(DualSenseSource::new(start), SimLink::new(start), start);
            while !shared.stop_requested() {
                let now = Instant::now();
                let status = control.round(now, &shared.settings());
                shared.publish(status, now);
                thread::sleep(ROUND);
            }
        })
}

#[cfg(test)]
mod tests {
    use std::cell::RefCell;
    use std::rc::Rc;

    use super::*;
    use crate::rate::{Deflection, SimAxisValue};

    /// A controller that says whatever the test last put in.
    struct FakeSource(Rc<RefCell<ControllerPoll>>);

    impl StickSource for FakeSource {
        fn poll(&mut self, _now: Instant) -> ControllerPoll {
            self.0.borrow().clone()
        }
    }

    /// A sim link in the state the test sets, recording what it is sent.
    struct FakeSim {
        state: SimState,
        fail_sends: bool,
        sent: Vec<SimAxes>,
    }

    struct FakeSink(Rc<RefCell<FakeSim>>);

    impl AxisSink for FakeSink {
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
    }

    /// The loop with a fake controller and a fake sim, and a clock the test advances.
    struct Bench {
        control: ControlLoop<FakeSource, FakeSink>,
        controller: Rc<RefCell<ControllerPoll>>,
        sim: Rc<RefCell<FakeSim>>,
        settings: Settings,
        now: Instant,
    }

    impl Bench {
        fn new(sim_state: SimState) -> Self {
            let controller = Rc::new(RefCell::new(ControllerPoll::Missing));
            let sim = Rc::new(RefCell::new(FakeSim {
                state: sim_state,
                fail_sends: false,
                sent: Vec::new(),
            }));
            let now = Instant::now();
            let settings = Settings::plain(50.0);
            Self {
                control: ControlLoop::new(
                    FakeSource(Rc::clone(&controller)),
                    FakeSink(Rc::clone(&sim)),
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

        fn set_controller(&mut self, poll: ControllerPoll) {
            *self.controller.borrow_mut() = poll;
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
    }

    fn report(x: f32, y: f32, pressed: bool, kind: ReportKind) -> ControllerPoll {
        ControllerPoll::Report(Report::new(
            Stick::new(Deflection::new(x), Deflection::new(y), pressed),
            kind,
        ))
    }

    fn full(x: f32, y: f32, pressed: bool) -> ControllerPoll {
        report(x, y, pressed, ReportKind::Full)
    }

    #[test]
    fn full_stick_turns_the_yoke_at_the_set_speed() {
        let mut bench = Bench::connected();
        bench.set_controller(full(1.0, 0.0, false));

        let status = bench.run(100);

        assert!((status.yoke().roll().value() - 0.5).abs() < 1e-3);
        assert_eq!(status.yoke().pitch().value(), 0.0);
        assert_eq!(status.controller(), &ControllerState::Connected);
        assert!((status.turn().roll().percent_per_second() - 50.0).abs() < 1e-3);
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
        assert!(last.ailerons().get() > 8000);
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
        assert!(last.ailerons().get() < -8000);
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
