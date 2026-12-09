//! Dependency direction: the library's normal edges must not reach the GPU or
//! image stack or the render sources, and the interactive window lives in an
//! example rather than in the crate.

use std::path::PathBuf;
use std::process::Command;
use std::sync::Mutex;

/// Cargo serialises on the package cache anyway; this also stops two tests from
/// flipping features back and forth and recompiling the library twice.
static CARGO_LOCK: Mutex<()> = Mutex::new(());

fn cargo_lock() -> std::sync::MutexGuard<'static, ()> {
    CARGO_LOCK.lock().unwrap_or_else(|poisoned| poisoned.into_inner())
}

fn cargo() -> String {
    std::env::var("CARGO").unwrap_or_else(|_| "cargo".to_string())
}

fn manifest_dir() -> PathBuf {
    PathBuf::from(env!("CARGO_MANIFEST_DIR"))
}

fn run_cargo(arguments: &[&str]) -> std::process::Output {
    let output = Command::new(cargo())
        .args(arguments)
        .current_dir(manifest_dir())
        .output()
        .expect("cargo must be runnable from the package root");
    assert!(
        output.status.success(),
        "cargo {arguments:?} failed:\n{}",
        String::from_utf8_lossy(&output.stderr)
    );
    output
}

/// First token of every `cargo tree --prefix none` line: the resolved crates.
///
/// Dev-dependencies are included on purpose: the point of this helper is to see
/// everything a `cargo test` run would build. Use [`normal_dependency_names`]
/// for the edges the library itself declares.
fn dependency_names(feature_arguments: &[&str]) -> Vec<String> {
    dependency_names_for(None, feature_arguments)
}

/// Like [`dependency_names`] but restricted to normal edges, so the winit
/// dev-dependency (used only by the `avm_viewer` example) does not hide a
/// leaked GPU dependency in the library.
fn normal_dependency_names(feature_arguments: &[&str]) -> Vec<String> {
    dependency_names_for(Some("normal"), feature_arguments)
}

fn dependency_names_for(edges: Option<&str>, feature_arguments: &[&str]) -> Vec<String> {
    let mut arguments = vec!["tree", "--prefix", "none", "--offline"];
    if let Some(edges) = edges {
        arguments.extend(["-e", edges]);
    }
    arguments.extend(feature_arguments);
    let output = run_cargo(&arguments);
    String::from_utf8_lossy(&output.stdout)
        .to_lowercase()
        .lines()
        .filter_map(|line| line.split_whitespace().next().map(str::to_string))
        .collect()
}

/// Compiles the library with the given feature arguments and returns the
/// dep-info file listing every source rustc read, so feature gating is checked
/// on the actual build graph rather than on the manifest.
fn compiled_sources(label: &str, feature_arguments: &[&str]) -> String {
    let dep_info =
        std::env::temp_dir().join(format!("avm-stitch-{label}-{}.d", std::process::id()));
    let _ = std::fs::remove_file(&dep_info);
    let emit = format!("--emit=dep-info={}", dep_info.display());
    let mut arguments = vec!["rustc", "--lib"];
    arguments.extend(feature_arguments);
    arguments.extend(["--", &emit]);
    run_cargo(&arguments);
    let sources = std::fs::read_to_string(&dep_info)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", dep_info.display()));
    let _ = std::fs::remove_file(&dep_info);
    sources
}

/// Same as [`compiled_sources`] but for the `avm_viewer` example, whose window
/// shell must compile against the public library API.
fn compiled_example_sources(label: &str, feature_arguments: &[&str]) -> String {
    let dep_info =
        std::env::temp_dir().join(format!("avm-stitch-{label}-{}.d", std::process::id()));
    let _ = std::fs::remove_file(&dep_info);
    let emit = format!("--emit=dep-info={}", dep_info.display());
    let mut arguments = vec!["rustc", "--example", "avm_viewer"];
    arguments.extend(feature_arguments);
    arguments.extend(["--", &emit]);
    run_cargo(&arguments);
    let sources = std::fs::read_to_string(&dep_info)
        .unwrap_or_else(|error| panic!("cannot read {}: {error}", dep_info.display()));
    let _ = std::fs::remove_file(&dep_info);
    sources
}

#[test]
fn cpu_only_build_does_not_reach_the_gpu_stack() {
    let _cargo = cargo_lock();
    let names = normal_dependency_names(&["--no-default-features"]);
    for forbidden in ["wgpu", "winit", "naga", "image"] {
        assert!(
            !names.iter().any(|name| name == forbidden),
            "--no-default-features still resolves {forbidden}: {names:?}"
        );
    }
}

#[test]
fn default_build_does_reach_the_render_stack() {
    let _cargo = cargo_lock();
    let names = dependency_names(&[]);
    for expected in ["wgpu", "winit", "naga", "image"] {
        assert!(
            names.iter().any(|name| name == expected),
            "the default features must resolve {expected}: {names:?}"
        );
    }
}

#[test]
fn no_sibling_crates_remain_in_the_closure() {
    let _cargo = cargo_lock();
    let names = dependency_names(&["--no-default-features"]);
    for sibling in ["avm-core", "avm-render", "avm-engine", "avm-viewer"] {
        assert!(
            !names.iter().any(|name| name == sibling),
            "the workspace must be one package, found {sibling}: {names:?}"
        );
    }
    assert!(
        names.iter().any(|name| name == "avm-stitch"),
        "cargo tree must describe the package itself: {names:?}"
    );
}

#[test]
fn cpu_only_build_reads_no_render_sources() {
    let _cargo = cargo_lock();
    let sources = compiled_sources("cpu", &["--no-default-features"]);
    assert!(
        !sources.contains("src/render"),
        "the CPU-only build must not read src/render:\n{sources}"
    );
    assert!(
        sources.contains("src/bowl") && sources.contains("src/camera"),
        "the CPU-only build must still read the algorithm modules:\n{sources}"
    );
}

#[test]
fn default_build_reads_the_render_sources_without_a_window_module() {
    let _cargo = cargo_lock();
    let sources = compiled_sources("default", &[]);
    assert!(
        sources.contains("src/render/offscreen.rs"),
        "the default build must read the render sources:\n{sources}"
    );
    assert!(
        !sources.contains("window_app"),
        "the window shell belongs to the example, not the library:\n{sources}"
    );
}

#[test]
fn winit_is_a_dev_dependency_only() {
    let _cargo = cargo_lock();
    let normal = normal_dependency_names(&["--no-default-features"]);
    assert!(
        !normal.iter().any(|name| name == "winit"),
        "the library must not depend on winit; the example does:\n{normal:?}"
    );
    let all = dependency_names(&["--no-default-features"]);
    assert!(
        all.iter().any(|name| name == "winit"),
        "the avm_viewer example needs winit as a dev-dependency:\n{all:?}"
    );
}

#[test]
fn the_interactive_example_builds_on_the_render_feature_alone() {
    let _cargo = cargo_lock();
    let example =
        compiled_example_sources("example", &["--no-default-features", "--features", "render"]);
    assert!(
        example.contains("examples/avm_viewer.rs"),
        "the example is the home of the window shell:\n{example}"
    );
    let library = compiled_sources("render", &["--no-default-features", "--features", "render"]);
    assert!(
        library.contains("src/render/offscreen.rs"),
        "the render feature must compile the render sources:\n{library}"
    );
    assert!(
        !library.contains("window_app"),
        "the library has no window module:\n{library}"
    );
}
