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
  the per-view loop in one function) and `examples/avm_viewer.rs`
  (`handle_redraw`: size → view → draw).
- **Why deferred**: both are linear, single-purpose sequences around GPU calls
  that are hard to unit test; splitting them would mostly move lines.
- **When to handle**: when MSAA or a second render target is added.

## Test helpers are duplicated across integration-test binaries

- **Where**: `tests/render/parity.rs:35` and
  `tests/render/offscreen.rs` (`to_render_basis`, default-view and
  clip construction).
- **Why deferred**: the helpers were written per binary while the tests lived in
  five crates. `src/test_support.rs` is crate-internal (`#[cfg(test)]`), so the
  remaining `tests/` binaries cannot share it; the duplication is stable and
  cheap in the meantime.
- **When to handle**: when a helper changes twice, or a third consumer appears.

## `naga` is a `render` dependency but only the tests use it

- **Where**: `Cargo.toml:11` and `:21`; `naga` has no production caller, only
  `src/render/gpu/pipeline.rs`. It was a dev-dependency before B5.
- **Why deferred**: the feature set is fixed by the migration plan, and moving
  `naga` to `[dev-dependencies]` would put it into every `cargo tree` closure
  (dev-dependencies cannot be feature-gated), weakening the CPU-only guard.
- **When to handle**: when `cargo-udeps`/`cargo-machete` joins CI, or when the
  shader validation moves into a build script.

## Recorded, not handled in this version

The three-scout scan turned up these; each is real but out of scope for the
pre-PR pass. They are listed with a file:line anchor and the impact of leaving
them.

- **Camera slots are hard-coded in four places** — `src/bowl/vertex.rs:7-10`
  (`NUM_UV_SLOTS=4`, `NUM_WEIGHT_SLOTS=2`), `src/render/gpu/pipeline.rs:16`
  (eight `vertex_attr_array!` entries), `src/render/shader.wgsl:36-41` (eight
  `@location`s) and the eight hand-written sampler calls. Impact: raising
  `MAX_CAMERAS` needs four coordinated edits, and a miss only shows up as a
  shader/pipeline mismatch at draw time.
- **`BowlParams::new` takes nine positional arguments** — `src/bowl/params.rs:51`,
  with 25 call sites across the crate and tests. Impact: same-typed arguments can
  be transposed silently.
- **`RectificationPlan` (10) and `RgbImage` (3) expose public fields** —
  `src/depth/rectify.rs:57` and `src/depth/rectify.rs:14`. Impact: derived values
  (grid sizes, buffer lengths) can be rewritten independently, so the invariants
  are not enforced by the types.
- **`CameraSide` dispatch is open-coded in five modules** —
  `src/depth/rectification.rs:151`, `src/depth/rectify.rs:76,525,932,1037`,
  `src/depth/disparity_depth.rs:61` and `examples/rectify_demo.rs:390,756`.
  Impact: a new side/branch has to be replicated at every match.
- **The three `project_points` skeletons are duplicated and `valid` has drifted** —
  `src/camera/model/kb.rs:88`, `src/camera/model/lut.rs:74`,
  `src/camera/model/ocam.rs:63`. Impact: ocam zeroes `valid` for `z <= 0` while
  kb/lut do not, so batch behaviour differs between models for points behind the
  camera.
- **Example scene assembly is duplicated, and the demo re-implements library
  helpers** — the 16-line load/bake block is copied in `examples/avm_viewer.rs`
  and `examples/avm_offscreen.rs`; `examples/rectify_demo.rs`'s `circular_arc`
  and grid math mirror `src/depth/rectification.rs`. Impact: example output can
  drift from the library it is meant to demonstrate.
- **Three oversized functions** — `examples/rectify_demo.rs` (139 and 175 lines)
  and `src/depth/rectify.rs:240` `plan_pair` (≈100 lines). Impact: hard to test
  a branch in isolation.
- **`tests/dependency_contract.rs` spawns `cargo` once per case** —
  `tests/dependency_contract.rs:25`. Impact: the suite spends ~6 s per run and
  serialises on the package-cache lock.
- **The shader test asserts AST shape, not rendering** —
  `src/render/gpu/pipeline.rs:142` counts `ImageSample` nodes (eight). Impact: a
  behaviour-preserving shader refactor can fail the test.
- **Two very large tests** — `src/depth/rectify.rs:1027`
  (`ground_disparity_reconstructs_ground_depth`, ≈99 lines) and
  `src/bowl/model.rs:798`
  (`edge_gate_unsafe_camera_is_dropped_while_safe_camera_gets_full_weight`,
  ≈87 lines). Impact: one failure hides which phase broke.
- **`m1/m2` are recomputed in three places** — `RectificationPlan`,
  `RectificationLut::build` and `depth_from_disparity` each derive the basis even
  though the plan already holds it (`src/depth/rectify.rs`). Impact: duplicate
  geometry work per pair and a chance for the copies to diverge.
- **`DisparityDepthMap` and `GroundDepthMap` are near-duplicates** —
  `src/depth/disparity_depth.rs` and `src/depth/ground_depth.rs`: two row-major
  "depth + valid" images with parallel accessors. Impact: two places to keep the
  same accessor semantics.

## Deliberate choices

- **`vertices, indices, images` are passed explicitly everywhere.** The original
  `SceneData` bundle was deleted on request; keeping the three arguments visible
  makes each entry point state exactly which buffers it needs.
- **`Scene::num_cameras` is snapshotted from `Scene` into the uniform every
  frame.** The uniform write stays local to `Gpu::render`, and the scene remains
  the single source of the camera count instead of threading a second copy.
