#![cfg(feature = "viewer")]
//! Drives the windowed entry in a child process: two frames must be presented,
//! the surface size must be reported, and wgpu must log no validation error.

use std::path::{Path, PathBuf};
use std::process::{Child, Command, Output, Stdio};
use std::time::{Duration, Instant};

/// Extracts the presented surface size from the viewer's report
/// `Presented N frame(s) at WxH`. A run that presented no frame reports no
/// size, so `None` here is a test failure, not a reason to fall back.
fn presented_size(stdout: &str) -> Option<(u32, u32)> {
    let marker = " frame(s) at ";
    let rest = stdout.split_once(marker)?.1;
    let token = rest.split_whitespace().next()?;
    let (width, height) = token.split_once('x')?;
    Some((width.parse().ok()?, height.parse().ok()?))
}

fn display_available() -> bool {
    std::env::var_os("DISPLAY").is_some() || std::env::var_os("WAYLAND_DISPLAY").is_some()
}

fn xvfb_available() -> bool {
    Command::new("sh")
        .args(["-c", "command -v xvfb-run"])
        .stdout(Stdio::null())
        .stderr(Stdio::null())
        .status()
        .map(|status| status.success())
        .unwrap_or(false)
}

/// Waits for `child` with a deadline so a stuck event loop fails the test
/// instead of hanging the run.
fn wait_with_deadline(mut child: Child, seconds: u64) -> Output {
    let start = Instant::now();
    loop {
        match child.try_wait().expect("poll the viewer process") {
            Some(_) => return child.wait_with_output().expect("collect viewer output"),
            None if start.elapsed() > Duration::from_secs(seconds) => {
                let _ = child.kill();
                panic!("the windowed viewer did not exit within {seconds}s");
            }
            None => std::thread::sleep(Duration::from_millis(50)),
        }
    }
}

/// The viewer is an example, so cargo exposes no built-binary path for it; it
/// is launched through cargo. This is the cargo part of the argv, shared by the
/// direct and the `xvfb-run` invocation.
const VIEWER_RUN_ARGS: [&str; 5] = ["run", "--quiet", "--example", "avm_viewer", "--"];

fn cargo_program() -> String {
    std::env::var("CARGO").unwrap_or_else(|_| "cargo".to_string())
}

fn viewer_command() -> Command {
    let mut command = Command::new(cargo_program());
    command
        .current_dir(env!("CARGO_MANIFEST_DIR"))
        .args(VIEWER_RUN_ARGS);
    command
}

fn data_dir() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("examples/data_4")
}

#[test]
fn windowed_viewer_draws_two_frames_and_exits() {
    let data_dir = data_dir();
    let arguments: Vec<String> = vec![
        "--frames".into(),
        "2".into(),
        data_dir.display().to_string(),
    ];

    let mut command = if display_available() {
        let mut command = viewer_command();
        command.args(&arguments);
        command
    } else if xvfb_available() {
        let mut command = Command::new("xvfb-run");
        command
            .arg("-a")
            .arg(cargo_program())
            .args(VIEWER_RUN_ARGS)
            .current_dir(env!("CARGO_MANIFEST_DIR"))
            .args(&arguments);
        command
    } else {
        eprintln!("skipping windowed smoke test: no DISPLAY/WAYLAND_DISPLAY and no xvfb-run");
        return;
    };

    let output = wait_with_deadline(
        command
            .stdout(Stdio::piped())
            .stderr(Stdio::piped())
            .spawn()
            .expect("spawn the windowed viewer"),
        120,
    );

    let stdout = String::from_utf8_lossy(&output.stdout);
    let stderr = String::from_utf8_lossy(&output.stderr);
    assert!(
        output.status.success(),
        "windowed viewer failed ({:?})\nstdout:\n{stdout}\nstderr:\n{stderr}",
        output.status
    );
    assert!(
        stdout.contains("Presented 2 frame(s)"),
        "the viewer must report two presented frames, got:\n{stdout}"
    );
    let lowered = stderr.to_lowercase();
    assert!(
        !lowered.contains("validation error"),
        "wgpu reported a validation error:\n{stderr}"
    );

    presented_size(&stdout).unwrap_or_else(|| {
        panic!("a presented run must report its surface size as `at WxH`, got:\n{stdout}")
    });
}
