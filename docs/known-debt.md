# Known debt

Refactors that were consciously deferred during the C++ → Rust migration and are
still open. Nothing here is a correctness bug; each entry names the smell, why it
was left alone, and the condition that should trigger the work.

## `BowlParams` is a large, multi-purpose value object

- **Where**: `src/bowl/params.rs` — 9-argument `new()` (:42-65),
  `for_car_size` with unnamed scale constants (:67-82), mesh generation
  (:143-195) and `compute_bowl_normals` (:261-328), view helpers (:197-215),
  clip planes (:217-236).
- **Why deferred**: it is a faithful port of the reference geometry and every
  field is public API; splitting it changes the shape of the algorithm crate for
  no behavioural gain at a point where parity was the goal.
- **When to handle**: when a new bowl parameter or a second platform shape is
  added, or when an external consumer needs to build bowl parameters without
  `for_car_size`.

## Camera-model parameters are data clumps and diverge per model

- **Where**: `src/camera/model/base.rs` (`CameraModelBase`, `pub(crate)`),
  `src/camera/model/mod.rs:61` (`project_points` signature), and
  `KbParams` / `LutParams` / `OcamParams` in `src/camera/model/kb.rs`,
  `lut.rs`, `ocam.rs`. Each model repeats `(width, height, cx, cy)` with a
  different field order and the batch projections repeat the `(points, uv,
  valid)` triple.
- **Why deferred**: the three models mirror the reference behaviour exactly and
  the public structs are deserialised from calibration JSON; a shared geometry
  struct is a schema decision, not a mechanical refactor.
- **When to handle**: when a fourth model or a new geometry field (pixel size,
  gate radius) is introduced, or when the calibration schema is versioned.

## The three projection skeletons are duplicated

- **Where**: `src/camera/model.rs:118` plus
  `src/camera/{kb.rs:61,lut.rs:49,ocam.rs:40}` — the same
  equal-length checks, loop and UV normalisation around a per-model core.
- **Why deferred**: the shared skeleton lives behind a trait and each model's
  inner kernel differs; extracting it now would only move three size checks.
- **When to handle**: when a fourth model lands or the batch path gains
  chunking/parallelism.

## Camera model type is a string

- **Where**: `src/camera/model.rs` (`make_camera_model("kb" |
  "table" | "ocam", …)`).
- **Why deferred**: the strings come straight from the calibration files and the
  error path already names the offending kind; a typed enum is a schema change
  that belongs with JSON versioning.
- **When to handle**: when the schema is versioned or a model type is added.

## Long render functions

- **Where**: `src/render/offscreen.rs:59-` (setup, target creation and
  the per-view loop in one function) and `src/render/window_app.rs`
  (`handle_redraw`: size → view → draw).
- **Why deferred**: both are linear, single-purpose sequences around GPU calls
  that are hard to unit test; splitting them would mostly move lines.
- **When to handle**: when MSAA or a second render target is added.

## Test helpers are duplicated across integration-test binaries

- **Where**: `tests/render/parity.rs:35` and
  `tests/render/offscreen.rs` (`to_render_basis`, default-view and
  clip construction).
- **Why deferred**: the helpers were written per binary while the tests lived in
  five crates. `tests/common/mod.rs` can now be included from every test binary,
  but moving them changes three suites at once and B5 was a pure move; the
  duplication is stable and cheap in the meantime.
- **When to handle**: when a helper changes twice, or a third consumer appears.

## `naga` is a `render` dependency but only the tests use it

- **Where**: `Cargo.toml:11` and `:21`; `naga` has no production caller, only
  `tests/render/shader_validation.rs`. It was a dev-dependency before B5.
- **Why deferred**: the feature set is fixed by the migration plan, and moving
  `naga` to `[dev-dependencies]` would put it into every `cargo tree` closure
  (dev-dependencies cannot be feature-gated), weakening the CPU-only guard.
- **When to handle**: when `cargo-udeps`/`cargo-machete` joins CI, or when the
  shader validation moves into a build script.
