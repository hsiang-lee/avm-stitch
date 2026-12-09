use std::path::PathBuf;
use std::process::ExitCode;

use avm_stitch::bowl::BowlModel;
use avm_stitch::calibration::Calibration;
use avm_stitch::render::{OrbitController, PackedVertex, WindowApp};

const DEFAULT_DATA_DIR: &str = "examples/data_8";

fn main() -> ExitCode {
    let data_dir = match parse_args() {
        Ok(data_dir) => data_dir,
        Err(error) => {
            eprintln!("avm-viewer: {error}");
            return ExitCode::FAILURE;
        }
    };
    match run(data_dir) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("avm-viewer: {error}");
            ExitCode::FAILURE
        }
    }
}

fn parse_args() -> Result<PathBuf, String> {
    let mut data_dir = None;
    for argument in std::env::args().skip(1) {
        match argument.as_str() {
            option if option.starts_with("--") => {
                return Err(format!("unknown option {option}"));
            }
            directory if data_dir.is_none() => data_dir = Some(PathBuf::from(directory)),
            extra => return Err(format!("unexpected argument {extra}")),
        }
    }
    Ok(data_dir.unwrap_or_else(|| PathBuf::from(DEFAULT_DATA_DIR)))
}

fn run(data_dir: PathBuf) -> Result<(), Box<dyn std::error::Error>> {
    let json_path = data_dir.join("calibration.json");
    let calibration = Calibration::load_from_path(&json_path)?;
    let bowl = calibration.bowl_params();
    let model = BowlModel::new(&bowl, &calibration.cameras);
    let images = calibration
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
    let vertices = PackedVertex::vertex_buffer(&model);
    let indices = PackedVertex::index_buffer(&model);
    let controller = OrbitController::from_home(&bowl);
    println!("Controls:  LMB=rotate  RMB=zoom  MMB=pan");
    WindowApp::new(vertices, indices, images, controller).run()?;
    Ok(())
}
