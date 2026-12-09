use std::path::PathBuf;
use std::process::ExitCode;

use avm_stitch::bowl::BowlModel;
use avm_stitch::config::Config;
use avm_stitch::render::{render_all_views, OrbitController, RenderError};

const DEFAULT_DATA_DIR: &str = "examples/data_8";
const DEFAULT_OUTPUT: &str = "out/avm.png";
const WIDTH: u32 = 1280;
const HEIGHT: u32 = 720;

/// Keeps the no-adapter case fatal but readable instead of dumping the long
/// `RenderError::NoAdapter` text through the generic error path.
#[derive(Debug)]
struct NoAdapter;

impl std::fmt::Display for NoAdapter {
    fn fmt(&self, formatter: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        formatter.write_str("no wgpu adapter available")
    }
}

impl std::error::Error for NoAdapter {}

fn main() -> ExitCode {
    let (data_dir, output) = match parse_args() {
        Ok(args) => args,
        Err(error) => {
            eprintln!("avm-offscreen: {error}");
            return ExitCode::FAILURE;
        }
    };
    match run(data_dir, output) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("avm-offscreen: {error}");
            ExitCode::FAILURE
        }
    }
}

fn parse_args() -> Result<(PathBuf, PathBuf), String> {
    let mut data_dir = None;
    let mut output = None;
    for argument in std::env::args().skip(1) {
        match argument.as_str() {
            option if option.starts_with("--") => {
                return Err(format!("unknown option {option}"));
            }
            value if data_dir.is_none() => data_dir = Some(PathBuf::from(value)),
            value if output.is_none() => output = Some(PathBuf::from(value)),
            extra => return Err(format!("unexpected argument {extra}")),
        }
    }
    Ok((
        data_dir.unwrap_or_else(|| PathBuf::from(DEFAULT_DATA_DIR)),
        output.unwrap_or_else(|| PathBuf::from(DEFAULT_OUTPUT)),
    ))
}

fn run(data_dir: PathBuf, output: PathBuf) -> Result<(), Box<dyn std::error::Error>> {
    let json_path = data_dir.join("calibration.json");
    let config = Config::load_from_path(&json_path)?;
    let bowl = config.bowl_params();
    let model = BowlModel::new(&bowl, &config.cameras);
    let images = config
        .cameras
        .iter()
        .map(|camera| {
            let path = data_dir.join(camera.image_file());
            image::open(&path)
                .map_err(|source| {
                    format!("failed to load camera image {}: {source}", path.display())
                })
                .map(|image| image.to_rgba8())
        })
        .collect::<Result<Vec<_>, _>>()?;

    let aspect = WIDTH as f32 / HEIGHT as f32;
    let view = OrbitController::from_home(&bowl).view_projection(aspect);
    let frames = render_all_views(
        &model.vertex_buffer(),
        &model.index_buffer(),
        &images,
        &[view],
        WIDTH,
        HEIGHT,
    )
    .map_err(|error| -> Box<dyn std::error::Error> {
        match error {
            RenderError::NoAdapter => Box::new(NoAdapter),
            other => Box::new(other),
        }
    })?;
    let frame = frames.into_iter().next().expect("one view yields one frame");
    let image = image::RgbaImage::from_raw(WIDTH, HEIGHT, frame)
        .ok_or("the renderer returned a frame of the wrong size")?;

    if let Some(parent) = output.parent() {
        if !parent.as_os_str().is_empty() {
            std::fs::create_dir_all(parent)?;
        }
    }
    image.save(&output)?;
    println!("wrote {}", output.display());
    Ok(())
}
