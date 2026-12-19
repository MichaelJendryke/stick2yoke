//! Starts the background loop and opens the window.

// No console window next to the program window on Windows.
#![cfg_attr(all(windows, not(debug_assertions)), windows_subsystem = "windows")]

use std::sync::Arc;
use std::time::Instant;

use anyhow::{Context, anyhow};
use eframe::egui;
use stick2yoke::control::{self, Shared};
use stick2yoke::ui;

/// Written next to the program when it cannot start.
const FAILURE_FILE: &str = "stick2yoke-error.txt";

fn main() -> anyhow::Result<()> {
    let result = run();
    if let Err(error) = &result {
        report_failure(error);
    }
    result
}

fn run() -> anyhow::Result<()> {
    let shared = Arc::new(Shared::new(Instant::now()));
    let control =
        control::spawn(Arc::clone(&shared)).context("the background loop could not be started")?;

    let options = eframe::NativeOptions {
        viewport: egui::ViewportBuilder::default()
            .with_title(ui::APP_NAME)
            .with_inner_size([520.0, 620.0])
            .with_min_inner_size([500.0, 480.0]),
        ..Default::default()
    };
    let window_shared = Arc::clone(&shared);
    let window = eframe::run_native(
        ui::APP_NAME,
        options,
        Box::new(move |context| Ok(Box::new(ui::App::new(context, window_shared)))),
    );

    shared.request_stop();
    let stopped = control.join();

    window.map_err(|error| anyhow!("the window could not be opened: {error}"))?;
    stopped.map_err(|_| anyhow!("the background loop ended with an error"))
}

/// On Windows the program has no console, so a failure to start would show nothing.
/// The reason is therefore also written to a file next to the program.
fn report_failure(error: &anyhow::Error) {
    let Ok(program) = std::env::current_exe() else {
        return;
    };
    // If this fails too, nothing more can be done: the error is still returned by main.
    let _ = std::fs::write(program.with_file_name(FAILURE_FILE), format!("{error:#}\n"));
}
