use std::num::NonZeroU32;
use std::path::PathBuf;
use std::process::ExitCode;

use avm_stitch::bowl::BowlModel;
use avm_stitch::calibration::Calibration;
use avm_stitch::render::{
    load_camera_image, OrbitController, PackedVertex, ViewerOptions, WindowApp,
};

const DEFAULT_DATA_DIR: &str = "examples/data_8";

fn main() -> ExitCode {
    let args = match parse_args() {
        Ok(args) => args,
        Err(error) => {
            eprintln!("avm-viewer: {error}");
            return ExitCode::FAILURE;
        }
    };
    match run(args) {
        Ok(()) => ExitCode::SUCCESS,
        Err(error) => {
            eprintln!("avm-viewer: {error}");
            ExitCode::FAILURE
        }
    }
}

struct Args {
    data_dir: PathBuf,
    options: ViewerOptions,
}

fn parse_args() -> Result<Args, String> {
    let mut data_dir = None;
    let mut frames = None;
    let mut screenshot = None;
    let mut arguments = std::env::args().skip(1);
    while let Some(argument) = arguments.next() {
        match argument.as_str() {
            "--frames" => {
                let value = arguments.next().ok_or("--frames needs a frame count")?;
                let count: u32 = value
                    .parse()
                    .map_err(|_| format!("--frames expects a positive integer, got {value}"))?;
                let count = NonZeroU32::new(count).ok_or("--frames must be at least 1")?;
                frames = Some(count);
            }
            "--screenshot" => {
                let value = arguments.next().ok_or("--screenshot needs a path")?;
                screenshot = Some(PathBuf::from(value));
            }
            option if option.starts_with("--") => {
                return Err(format!("unknown option {option}"));
            }
            directory if data_dir.is_none() => data_dir = Some(PathBuf::from(directory)),
            extra => return Err(format!("unexpected argument {extra}")),
        }
    }
    Ok(Args {
        data_dir: data_dir.unwrap_or_else(|| PathBuf::from(DEFAULT_DATA_DIR)),
        options: ViewerOptions {
            frames,
            screenshot,
        },
    })
}

fn run(args: Args) -> Result<(), Box<dyn std::error::Error>> {
    let json_path = args.data_dir.join("calibration.json");
    let calibration = Calibration::load_from_path(&json_path)?;
    let bowl = calibration.bowl_params();
    let model = BowlModel::new(&bowl, &calibration.cameras);
    let images = calibration
        .cameras
        .iter()
        .map(|camera| load_camera_image(args.data_dir.join(camera.image_file())))
        .collect::<Result<Vec<_>, _>>()?;
    let vertices = PackedVertex::vertex_buffer(&model);
    let indices = PackedVertex::index_buffer(&model);
    let num_cameras = model.baked_num_cameras();
    let controller = OrbitController::from_home(&bowl);
    println!("Controls:  LMB=rotate  RMB=zoom  MMB=pan");
    WindowApp::new(vertices, indices, num_cameras, images, controller, args.options)?.run()?;
    Ok(())
}
