//! Verification spike: rectify adjacent fisheye cameras into a row-aligned
//! stereo pair and dump the images for eyeball inspection.

use std::error::Error;
use std::fs;
use std::path::{Path, PathBuf};

use avm_stitch::calibration::Calibration;
use avm_stitch::camera::Camera;
use avm_stitch::depth::{
    camera_direction, depth_from_disparity, direction_visible, left_ray_world,
    make_rectification_basis, plan_pair, rectified_grid_direction, warp, CameraSide,
    RectificationBasis, RectificationLut, RectificationPlan, RectifiedPair, RectifyOptions,
    RgbImage,
};
use avm_stitch::Vector3;

#[derive(Clone, Copy)]
enum DepthDtype {
    F32,
    U16,
}

struct DemoOptions {
    calibration: PathBuf,
    out: PathBuf,
    step_deg: f64,
    pairs: Option<Vec<(String, String)>>,
    coverage: bool,
    rho_windows: Vec<(f64, f64)>,
    depth_file: Option<PathBuf>,
    depth_dtype: DepthDtype,
    depth_scale: f64,
    depth_width: Option<usize>,
    depth_height: Option<usize>,
    depth_range: (f64, f64),
    max_rows: usize,
    max_cols: usize,
}

fn next_value(args: &mut impl Iterator<Item = String>, flag: &str) -> Result<String, Box<dyn Error>> {
    args.next()
        .ok_or_else(|| format!("{flag} needs a value").into())
}

fn parse_pairs(spec: &str) -> Result<Vec<(String, String)>, Box<dyn Error>> {
    let mut pairs = Vec::new();
    for item in spec.split(';').filter(|s| !s.trim().is_empty()) {
        let mut names = item.split(',');
        let a = names
            .next()
            .ok_or("--pairs entry must be 'a,b'")?
            .trim()
            .to_string();
        let b = names
            .next()
            .ok_or("--pairs entry must be 'a,b'")?
            .trim()
            .to_string();
        if names.next().is_some() {
            return Err(format!("--pairs entry '{item}' has more than two names").into());
        }
        pairs.push((a, b));
    }
    Ok(pairs)
}

fn parse_rho_window(spec: &str) -> Result<(f64, f64), Box<dyn Error>> {
    let mut values = spec.split(',');
    let min: f64 = values
        .next()
        .ok_or("--rho-range must be 'z_min,z_max'")?
        .trim()
        .parse()?;
    let max: f64 = values
        .next()
        .ok_or("--rho-range must be 'z_min,z_max'")?
        .trim()
        .parse()?;
    if values.next().is_some() {
        return Err(format!("--rho-range '{spec}' has more than two values").into());
    }
    if !min.is_finite() || !max.is_finite() || min <= 0.0 || max <= min {
        return Err(format!("--rho-range '{spec}': require 0 < z_min < z_max").into());
    }
    Ok((min, max))
}

fn parse_depth_range(spec: &str) -> Result<(f64, f64), Box<dyn Error>> {
    let mut values = spec.split(',');
    let min: f64 = values
        .next()
        .ok_or("--depth-range must be 'min,max'")?
        .trim()
        .parse()?;
    let max: f64 = values
        .next()
        .ok_or("--depth-range must be 'min,max'")?
        .trim()
        .parse()?;
    if values.next().is_some() {
        return Err(format!("--depth-range '{spec}' has more than two values").into());
    }
    if !min.is_finite() || !max.is_finite() || min < 0.0 || max <= min {
        return Err(format!("--depth-range '{spec}': require 0 <= min < max").into());
    }
    Ok((min, max))
}

fn parse_options() -> Result<DemoOptions, Box<dyn Error>> {
    let mut options = DemoOptions {
        calibration: PathBuf::from("examples/data_4/calibration.json"),
        out: PathBuf::from("/tmp/opencode/rectify_out"),
        step_deg: 0.15,
        pairs: None,
        coverage: false,
        rho_windows: Vec::new(),
        depth_file: None,
        depth_dtype: DepthDtype::F32,
        depth_scale: 1.0,
        depth_width: None,
        depth_height: None,
        depth_range: (0.5, 20.0),
        max_rows: 512,
        max_cols: 1024,
    };
    let mut args = std::env::args().skip(1);
    while let Some(arg) = args.next() {
        match arg.as_str() {
            "--calibration" => {
                options.calibration = PathBuf::from(next_value(&mut args, "--calibration")?);
            }
            "--out" => options.out = PathBuf::from(next_value(&mut args, "--out")?),
            "--step-deg" => {
                options.step_deg = next_value(&mut args, "--step-deg")?.parse()?;
            }
            "--pairs" => {
                options.pairs = Some(parse_pairs(&next_value(&mut args, "--pairs")?)?);
            }
            "--coverage" => options.coverage = true,
            "--rho-range" => {
                let raw = next_value(&mut args, "--rho-range")?;
                options.rho_windows.push(parse_rho_window(&raw)?);
            }
            "--depth-file" => {
                options.depth_file = Some(PathBuf::from(next_value(&mut args, "--depth-file")?));
            }
            "--depth-dtype" => {
                let raw = next_value(&mut args, "--depth-dtype")?;
                options.depth_dtype = match raw.as_str() {
                    "f32" => DepthDtype::F32,
                    "u16" => DepthDtype::U16,
                    other => {
                        return Err(format!("--depth-dtype must be f32 or u16, got '{other}'").into());
                    }
                };
            }
            "--depth-scale" => {
                options.depth_scale = next_value(&mut args, "--depth-scale")?.parse()?;
            }
            "--depth-width" => {
                options.depth_width = Some(next_value(&mut args, "--depth-width")?.parse()?);
            }
            "--depth-height" => {
                options.depth_height = Some(next_value(&mut args, "--depth-height")?.parse()?);
            }
            "--depth-range" => {
                options.depth_range = parse_depth_range(&next_value(&mut args, "--depth-range")?)?;
            }
            "--max-rows" => {
                options.max_rows = next_value(&mut args, "--max-rows")?.parse()?;
            }
            "--max-cols" => {
                options.max_cols = next_value(&mut args, "--max-cols")?.parse()?;
            }
            other => return Err(format!("unknown argument: {other}").into()),
        }
    }
    if !options.step_deg.is_finite() || options.step_deg <= 0.0 {
        return Err("--step-deg must be positive".into());
    }
    if !options.depth_scale.is_finite() || options.depth_scale <= 0.0 {
        return Err("--depth-scale must be positive".into());
    }
    if options.depth_width == Some(0) || options.depth_height == Some(0) {
        return Err("--depth-width/--depth-height must be positive".into());
    }
    if options.max_rows == 0 || options.max_cols == 0 {
        return Err("--max-rows/--max-cols must be positive".into());
    }
    Ok(options)
}

fn camera_index(calibration: &Calibration, name: &str) -> Result<usize, Box<dyn Error>> {
    calibration
        .cameras
        .iter()
        .position(|c| c.name() == name)
        .ok_or_else(|| format!("camera '{name}' not in calibration").into())
}

fn resolve_pairs(
    calibration: &Calibration,
    requested: &[(String, String)],
) -> Result<Vec<(usize, usize)>, Box<dyn Error>> {
    if !requested.is_empty() {
        let mut resolved = Vec::with_capacity(requested.len());
        for (a, b) in requested {
            resolved.push((camera_index(calibration, a)?, camera_index(calibration, b)?));
        }
        return Ok(resolved);
    }

    let mut order: Vec<usize> = (0..calibration.cameras.len()).collect();
    order.sort_by(|&i, &j| {
        calibration.cameras[i]
            .extrinsics()
            .azimuth_deg()
            .partial_cmp(&calibration.cameras[j].extrinsics().azimuth_deg())
            .expect("finite azimuths")
    });
    Ok((0..order.len())
        .map(|k| (order[k], order[(k + 1) % order.len()]))
        .collect())
}

fn load_rgb(path: &Path) -> Result<RgbImage, Box<dyn Error>> {
    let image = image::open(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let rgb = image.to_rgb8();
    let (width, height) = rgb.dimensions();
    Ok(RgbImage {
        width: width as usize,
        height: height as usize,
        data: rgb.into_raw(),
    })
}

fn save_rgb(image: &RgbImage, path: &Path) -> Result<(), Box<dyn Error>> {
    image::save_buffer(
        path,
        &image.data,
        image.width as u32,
        image.height as u32,
        image::ColorType::Rgb8,
    )?;
    Ok(())
}

fn jet(t: f64) -> [u8; 3] {
    let t = t.clamp(0.0, 1.0);
    let ramp = |value: f64| (value * 255.0).round() as u8;
    if t < 0.25 {
        [0, ramp(t / 0.25), 255]
    } else if t < 0.5 {
        [0, 255, ramp(1.0 - (t - 0.25) / 0.25)]
    } else if t < 0.75 {
        [ramp((t - 0.5) / 0.25), 255, 0]
    } else {
        [255, ramp(1.0 - (t - 0.75) / 0.25), 0]
    }
}

fn percentile(sorted: &[f64], pct: usize) -> f64 {
    if sorted.is_empty() {
        return 0.0;
    }
    sorted[(sorted.len() - 1) * pct / 100]
}

fn read_disparity(
    path: &Path,
    dtype: DepthDtype,
    scale: f64,
    width: usize,
    height: usize,
) -> Result<Vec<f32>, Box<dyn Error>> {
    let bytes = fs::read(path).map_err(|e| format!("{}: {e}", path.display()))?;
    let bytes_per_pixel = match dtype {
        DepthDtype::F32 => 4,
        DepthDtype::U16 => 2,
    };
    let expected = width * height * bytes_per_pixel;
    if bytes.len() < expected {
        return Err(format!(
            "--depth-file {} too short: {} bytes, need {} for {}x{} ({} bytes/pixel)",
            path.display(),
            bytes.len(),
            expected,
            width,
            height,
            bytes_per_pixel,
        )
        .into());
    }
    if bytes.len() > expected {
        println!(
            "[depth] ignoring {} trailing bytes in {}",
            bytes.len() - expected,
            path.display()
        );
    }

    let count = width * height;
    let mut out = Vec::with_capacity(count);
    match dtype {
        DepthDtype::F32 => {
            for index in 0..count {
                let offset = index * 4;
                out.push(f32::from_le_bytes([
                    bytes[offset],
                    bytes[offset + 1],
                    bytes[offset + 2],
                    bytes[offset + 3],
                ]));
            }
        }
        DepthDtype::U16 => {
            for index in 0..count {
                let offset = index * 2;
                let value = u16::from_le_bytes([bytes[offset], bytes[offset + 1]]);
                out.push((f64::from(value) / scale) as f32);
            }
        }
    }
    Ok(out)
}

fn write_depth_outputs(
    options: &DemoOptions,
    plan: &RectificationPlan,
    a: &Camera,
    b: &Camera,
    left: &RgbImage,
    index: usize,
    names: &str,
) -> Result<String, Box<dyn Error>> {
    let path = options
        .depth_file
        .as_ref()
        .expect("write_depth_outputs called without --depth-file");
    let width = options.depth_width.unwrap_or(plan.cols);
    let height = options.depth_height.unwrap_or(plan.rows);
    let total = width * height;
    let disparity = read_disparity(path, options.depth_dtype, options.depth_scale, width, height)?;
    let map = depth_from_disparity(plan, a, b, &disparity, width, height);
    let stem = format!("pair{index}_{names}");

    let mut raw = Vec::with_capacity(total * 4);
    for depth in map.depth_data() {
        raw.extend_from_slice(&depth.to_le_bytes());
    }
    fs::write(options.out.join(format!("{stem}_depth.f32")), &raw)?;

    let mut max_disp = 0.0f64;
    for row in 0..height {
        for col in 0..width {
            if map.valid(row, col) {
                max_disp = max_disp.max(f64::from(disparity[row * width + col]).abs());
            }
        }
    }

    let mut disparity_vis = RgbImage::new(width, height);
    let mut depth_vis = RgbImage::new(width, height);
    let (near, far) = options.depth_range;
    for row in 0..height {
        for col in 0..width {
            if !map.valid(row, col) {
                continue;
            }
            let d = f64::from(disparity[row * width + col]).abs();
            let t = if max_disp > 0.0 { d / max_disp } else { 0.0 };
            set_pixel(&mut disparity_vis, col, row, jet(t));

            let depth = f64::from(map.depth(row, col));
            let t = ((depth - near) / (far - near)).clamp(0.0, 1.0);
            set_pixel(&mut depth_vis, col, row, jet(1.0 - t));
        }
    }
    save_rgb(
        &disparity_vis,
        &options.out.join(format!("{stem}_disparity_vis.png")),
    )?;
    save_rgb(
        &depth_vis,
        &options.out.join(format!("{stem}_depth_vis.png")),
    )?;

    let left_cam = match plan.left_side {
        CameraSide::First => a,
        CameraSide::Second => b,
    };
    let origin_left = left_cam.extrinsics().position();
    let mut depths = Vec::new();
    let mut disparities = Vec::new();
    let mut points = Vec::new();
    let mut below_ground = 0usize;
    for row in 0..height {
        for col in 0..width {
            if !map.valid(row, col) {
                continue;
            }
            let depth = f64::from(map.depth(row, col));
            let ray = left_ray_world(plan, left_cam, row, col);
            let point = origin_left + depth * ray;
            depths.push(depth);
            disparities.push(f64::from(disparity[row * width + col]));
            if point.z < -0.05 {
                below_ground += 1;
            }
            if depth <= far {
                let rgb = if col < left.width && row < left.height {
                    left.get(col, row)
                } else {
                    [0, 0, 0]
                };
                points.push((point, rgb));
            }
        }
    }

    let mut ply = String::from("ply\nformat ascii 1.0\n");
    ply.push_str(&format!("element vertex {}\n", points.len()));
    ply.push_str("property float x\nproperty float y\nproperty float z\n");
    ply.push_str("property uchar red\nproperty uchar green\nproperty uchar blue\n");
    ply.push_str("end_header\n");
    for (point, rgb) in &points {
        ply.push_str(&format!(
            "{:.5} {:.5} {:.5} {} {} {}\n",
            point.x, point.y, point.z, rgb[0], rgb[1], rgb[2]
        ));
    }
    fs::write(options.out.join(format!("{stem}_depth_points.ply")), ply)?;

    let valid = depths.len();
    let mut sorted_depth = depths.clone();
    sorted_depth.sort_by(|lhs, rhs| lhs.partial_cmp(rhs).expect("finite depths"));
    let mut sorted_disp = disparities;
    sorted_disp.sort_by(|lhs, rhs| lhs.partial_cmp(rhs).expect("finite disparities"));
    let below_fraction = if valid > 0 {
        100.0 * below_ground as f64 / valid as f64
    } else {
        0.0
    };
    let valid_pct = if total > 0 {
        100.0 * valid as f64 / total as f64
    } else {
        0.0
    };
    let depth_min = sorted_depth.first().copied().unwrap_or(0.0);
    let depth_max = sorted_depth.last().copied().unwrap_or(0.0);
    let disp_min = sorted_disp.first().copied().unwrap_or(0.0);
    let disp_max = sorted_disp.last().copied().unwrap_or(0.0);

    Ok(format!(
        "[depth] pair{index} {names} size {width}x{height} valid {valid}/{total} ({valid_pct:.2}%) \
depth_m min {depth_min:.3} p5 {:.3} median {:.3} p95 {:.3} max {depth_max:.3} \
disp_px min {disp_min:.3} median {:.3} max {disp_max:.3} below_ground_z-0.05 {below_fraction:.4}% \
points {} range_m [{near},{far}]",
        percentile(&sorted_depth, 5),
        percentile(&sorted_depth, 50),
        percentile(&sorted_depth, 95),
        percentile(&sorted_disp, 50),
        points.len(),
    ))
}

fn luma(data: &[u8], index: usize) -> u8 {
    let offset = index * 3;
    let value = 299 * u32::from(data[offset])
        + 587 * u32::from(data[offset + 1])
        + 114 * u32::from(data[offset + 2]);
    (value / 1000) as u8
}

fn anaglyph(pair: &RectifiedPair) -> RgbImage {
    let count = pair.left.width * pair.left.height;
    let mut image = RgbImage::new(pair.left.width, pair.left.height);
    for index in 0..count {
        let left = luma(&pair.left.data, index);
        let right = luma(&pair.right.data, index);
        image.data[index * 3..index * 3 + 3].copy_from_slice(&[left, right, right]);
    }
    image
}

fn upscale2x(source: &RgbImage) -> RgbImage {
    let mut image = RgbImage::new(source.width * 2, source.height * 2);
    for y in 0..source.height {
        for x in 0..source.width {
            let value = source.get(x, y);
            for dy in 0..2 {
                for dx in 0..2 {
                    let offset = ((y * 2 + dy) * image.width + x * 2 + dx) * 3;
                    image.data[offset..offset + 3].copy_from_slice(&value);
                }
            }
        }
    }
    image
}

fn blend(left: &RgbImage, right: &RgbImage) -> RgbImage {
    let mut image = RgbImage::new(left.width, left.height);
    for (index, value) in image.data.iter_mut().enumerate() {
        *value = ((u16::from(left.data[index]) + u16::from(right.data[index])) / 2) as u8;
    }
    image
}

fn set_pixel(image: &mut RgbImage, x: usize, y: usize, rgb: [u8; 3]) {
    let offset = (y * image.width + x) * 3;
    image.data[offset..offset + 3].copy_from_slice(&rgb);
}

fn grid_overlay(left: &RgbImage, right: &RgbImage) -> RgbImage {
    let width = left.width;
    let height = left.height;
    let mut image = RgbImage::new(width * 2, height);
    for y in 0..height {
        for x in 0..width {
            let source = (y * width + x) * 3;
            let left_dst = (y * width * 2 + x) * 3;
            let right_dst = (y * width * 2 + x + width) * 3;
            image.data[left_dst..left_dst + 3].copy_from_slice(&left.data[source..source + 3]);
            image.data[right_dst..right_dst + 3].copy_from_slice(&right.data[source..source + 3]);
        }
    }
    for y in (0..height).step_by(32) {
        for x in 0..width * 2 {
            set_pixel(&mut image, x, y, [128, 128, 128]);
        }
    }
    for x in (0..width * 2).step_by(64) {
        for y in 0..height {
            set_pixel(&mut image, x, y, [64, 64, 64]);
        }
    }
    image
}

fn valid_mask(lut: &RectificationLut) -> RgbImage {
    let mut image = RgbImage::new(lut.width(), lut.height());
    for r in 0..lut.height() {
        for c in 0..lut.width() {
            let left = lut.valid_left(r, c);
            let right = lut.valid_right(r, c);
            let offset = (r * lut.width() + c) * 3;
            let both = left && right;
            image.data[offset] = u8::from(left) * 255;
            image.data[offset + 1] = u8::from(both) * 255;
            image.data[offset + 2] = u8::from(right) * 255;
        }
    }
    image
}

fn uv_bounds(lut: &RectificationLut, left: bool) -> Option<([f32; 2], [f32; 2])> {
    let mut min = [f32::INFINITY; 2];
    let mut max = [f32::NEG_INFINITY; 2];
    let mut any = false;
    for r in 0..lut.height() {
        for c in 0..lut.width() {
            let uv = if left {
                lut.left_uv(r, c)
            } else {
                lut.right_uv(r, c)
            };
            if let Some(uv) = uv {
                any = true;
                for axis in 0..2 {
                    min[axis] = min[axis].min(uv[axis]);
                    max[axis] = max[axis].max(uv[axis]);
                }
            }
        }
    }
    any.then_some((min, max))
}

fn count_valid(lut: &RectificationLut, left: bool) -> usize {
    let mut count = 0;
    for r in 0..lut.height() {
        for c in 0..lut.width() {
            if (left && lut.valid_left(r, c)) || (!left && lut.valid_right(r, c)) {
                count += 1;
            }
        }
    }
    count
}

fn format_bbox(bounds: Option<([f32; 2], [f32; 2])>) -> String {
    match bounds {
        Some((min, max)) => format!(
            "u[{:.1},{:.1}] v[{:.1},{:.1}]",
            min[0], max[0], min[1], max[1]
        ),
        None => "-".to_string(),
    }
}

fn range_deg(start_rad: f64, steps: usize, step_rad: f64) -> (f64, f64) {
    let start = start_rad.to_degrees();
    (start, start + steps as f64 * step_rad.to_degrees())
}

#[derive(Clone, Copy)]
struct GroundWindow {
    min: f64,
    max: f64,
}

#[derive(Clone, Copy)]
struct Grid {
    psi0: f64,
    dpsi: f64,
    rows: usize,
    rho0: f64,
    drho: f64,
    cols: usize,
    needed_rows: usize,
    needed_cols: usize,
}

impl Grid {
    fn from_plan(plan: &RectificationPlan, requested_step_deg: f64) -> Self {
        let psi_span_deg = (plan.rows - 1) as f64 * plan.dpsi.to_degrees();
        let rho_span_deg = (plan.cols - 1) as f64 * plan.drho.to_degrees();
        Self {
            psi0: plan.psi0,
            dpsi: plan.dpsi,
            rows: plan.rows,
            rho0: plan.rho0,
            drho: plan.drho,
            cols: plan.cols,
            needed_rows: align_up32((psi_span_deg / requested_step_deg).ceil() as usize + 1),
            needed_cols: align_up32((rho_span_deg / requested_step_deg).ceil() as usize + 1),
        }
    }

    fn psi_range_deg(&self) -> (f64, f64) {
        let start = self.psi0.to_degrees();
        (start, start + (self.rows - 1) as f64 * self.dpsi.to_degrees())
    }

    fn rho_range_deg(&self) -> (f64, f64) {
        let start = self.rho0.to_degrees();
        (start, start + (self.cols - 1) as f64 * self.drho.to_degrees())
    }

    fn clamped_rows(&self) -> bool {
        self.needed_rows > self.rows
    }

    fn clamped_cols(&self) -> bool {
        self.needed_cols > self.cols
    }
}

fn align_up32(value: usize) -> usize {
    value.max(2).div_ceil(32) * 32
}

fn circular_arc(flags: &[bool]) -> Option<(usize, usize)> {
    let n = flags.len();
    let valid_count = flags.iter().filter(|v| **v).count();
    if valid_count == 0 {
        return None;
    }
    if valid_count == n {
        return Some((0, n));
    }
    let mut best_start = 0;
    let mut best_len = 0;
    let mut run_start = 0;
    let mut run_len = 0;
    for (k, flag) in flags.iter().cycle().take(2 * n).enumerate() {
        if *flag {
            run_len = 0;
        } else {
            if run_len == 0 {
                run_start = k;
            }
            run_len += 1;
            if run_len > best_len {
                best_len = run_len;
                best_start = run_start;
            }
        }
    }
    Some(((best_start + best_len) % n, n - best_len))
}

struct PairContext<'a> {
    basis: RectificationBasis,
    a: &'a Camera,
    b: &'a Camera,
}

impl<'a> PairContext<'a> {
    fn new(a: &'a Camera, b: &'a Camera) -> Self {
        Self {
            basis: make_rectification_basis(a.extrinsics(), b.extrinsics()),
            a,
            b,
        }
    }

    fn ground_range(&self, dir: Vector3<f64>) -> Option<f64> {
        let dir_cam = camera_direction(&self.basis, dir, CameraSide::First);
        let dir_world = self.a.extrinsics().rotate_camera_to_world(dir_cam);
        let height = self.a.extrinsics().position().z;
        if height <= 0.0 || dir_world.z >= -1e-9 {
            return None;
        }
        Some(height / -dir_world.z)
    }

    fn window_ok(&self, dir: Vector3<f64>, window: Option<GroundWindow>) -> bool {
        match window {
            None => true,
            Some(window) => matches!(
                self.ground_range(dir),
                Some(range) if (window.min..=window.max).contains(&range)
            ),
        }
    }

    fn cell_bits(&self, dir: Vector3<f64>, window: Option<GroundWindow>) -> u8 {
        if !self.window_ok(dir, window) {
            return 0;
        }
        let mut bits = 0u8;
        if direction_visible(self.a, camera_direction(&self.basis, dir, CameraSide::First)) {
            bits |= 1;
        }
        if direction_visible(self.b, camera_direction(&self.basis, dir, CameraSide::Second)) {
            bits |= 2;
        }
        bits
    }

    fn rho_visible(
        &self,
        side: CameraSide,
        psi: f64,
        rho_deg: f64,
        window: Option<GroundWindow>,
    ) -> bool {
        let dir = rectified_grid_direction(psi, rho_deg.to_radians());
        if !self.window_ok(dir, window) {
            return false;
        }
        let camera = match side {
            CameraSide::First => self.a,
            CameraSide::Second => self.b,
        };
        direction_visible(camera, camera_direction(&self.basis, dir, side))
    }

    fn rho_intervals(
        &self,
        side: CameraSide,
        psi: f64,
        window: Option<GroundWindow>,
    ) -> Vec<(f64, f64)> {
        const STEP_DEG: f64 = 1.0;
        const N: usize = 180;
        const BISECT_ITERS: usize = 18;

        let valid = |rho_deg: f64| self.rho_visible(side, psi, rho_deg, window);
        let bisect = |mut lo: f64, mut hi: f64, valid_lo: bool| {
            for _ in 0..BISECT_ITERS {
                let mid = 0.5 * (lo + hi);
                if valid(mid) == valid_lo {
                    lo = mid;
                } else {
                    hi = mid;
                }
            }
            0.5 * (lo + hi)
        };

        let mut intervals = Vec::new();
        let mut run_start: Option<usize> = None;
        for i in 0..=N {
            let rho_deg = i as f64 * STEP_DEG;
            if valid(rho_deg) {
                if run_start.is_none() {
                    run_start = Some(i);
                }
            } else if let Some(start) = run_start.take() {
                let lo = if start == 0 {
                    0.0
                } else {
                    bisect((start - 1) as f64 * STEP_DEG, start as f64 * STEP_DEG, false)
                };
                let last = i - 1;
                let hi = if last == N {
                    180.0
                } else {
                    bisect(last as f64 * STEP_DEG, (last + 1) as f64 * STEP_DEG, true)
                };
                if hi > lo {
                    intervals.push((lo, hi));
                }
            }
        }
        if let Some(start) = run_start {
            let lo = if start == 0 {
                0.0
            } else {
                bisect((start - 1) as f64 * STEP_DEG, start as f64 * STEP_DEG, false)
            };
            intervals.push((lo, 180.0));
        }
        intervals
    }

    fn true_overlap_sr(&self, window: Option<GroundWindow>) -> f64 {
        const PSI_STEP_DEG: f64 = 0.1;
        let steps = (360.0 / PSI_STEP_DEG).round() as usize;
        let dpsi = PSI_STEP_DEG.to_radians();
        let mut area = 0.0;
        for k in 0..steps {
            let psi = k as f64 * dpsi;
            let a_intervals = self.rho_intervals(CameraSide::First, psi, window);
            if a_intervals.is_empty() {
                continue;
            }
            let b_intervals = self.rho_intervals(CameraSide::Second, psi, window);
            if b_intervals.is_empty() {
                continue;
            }
            for &(a_lo, a_hi) in &a_intervals {
                for &(b_lo, b_hi) in &b_intervals {
                    let lo = a_lo.max(b_lo).to_radians();
                    let hi = a_hi.min(b_hi).to_radians();
                    if hi > lo {
                        area += (lo.cos() - hi.cos()) * dpsi;
                    }
                }
            }
        }
        area
    }

    fn clipped_grid(
        &self,
        window: GroundWindow,
        step_deg: f64,
        max_rows: usize,
        max_cols: usize,
    ) -> Option<Grid> {
        const STEP_DEG: f64 = 2.0;
        const PSI_N: usize = 180;
        const RHO_N: usize = 91;

        let mut psi_any = [false; PSI_N];
        let mut rho_any = [false; RHO_N];
        for (i, psi_flag) in psi_any.iter_mut().enumerate() {
            let psi = i as f64 * STEP_DEG.to_radians();
            for (j, rho_flag) in rho_any.iter_mut().enumerate() {
                let rho = j as f64 * STEP_DEG.to_radians();
                let dir = rectified_grid_direction(psi, rho);
                if self.cell_bits(dir, Some(window)) == 3 {
                    *psi_flag = true;
                    *rho_flag = true;
                }
            }
        }

        let (psi_start, psi_valid) = circular_arc(&psi_any)?;
        let rho_first = rho_any.iter().position(|v| *v)?;
        let rho_last = rho_any.iter().rposition(|v| *v)?;

        let psi_span_deg = psi_valid as f64 * STEP_DEG;
        let rho_span_deg = (rho_last - rho_first + 1) as f64 * STEP_DEG;
        let psi_center_deg = (psi_start as f64 + 0.5 * psi_valid as f64) * STEP_DEG;
        let rho_center_deg = (rho_first as f64 + 0.5 * (rho_last - rho_first + 1) as f64) * STEP_DEG;

        let needed_rows = align_up32((psi_span_deg / step_deg).ceil() as usize + 1);
        let needed_cols = align_up32((rho_span_deg / step_deg).ceil() as usize + 1);
        let rows = needed_rows.min(((max_rows / 32) * 32).max(32));
        let cols = needed_cols.min(((max_cols / 32) * 32).max(32));

        let dpsi = psi_span_deg.to_radians() / (rows - 1) as f64;
        let drho = rho_span_deg.to_radians() / (cols - 1) as f64;
        let psi0 = psi_center_deg.to_radians() - 0.5 * (rows - 1) as f64 * dpsi;
        let rho0 = rho_center_deg.to_radians() - 0.5 * (cols - 1) as f64 * drho;

        Some(Grid {
            psi0,
            dpsi,
            rows,
            rho0,
            drho,
            cols,
            needed_rows,
            needed_cols,
        })
    }
}

#[derive(Clone, Copy, Default)]
struct PatchStats {
    patch_sr: f64,
    overlap_sr: f64,
    both: usize,
    a_only: usize,
    b_only: usize,
    both_invalid: usize,
    interior_holes: usize,
}

fn patch_stats(
    ctx: &PairContext,
    grid: &Grid,
    window: Option<GroundWindow>,
) -> PatchStats {
    let mut stats = PatchStats::default();
    let mut states = vec![0u8; grid.rows * grid.cols];
    for r in 0..grid.rows {
        let psi = grid.psi0 + r as f64 * grid.dpsi;
        for c in 0..grid.cols {
            let rho = grid.rho0 + c as f64 * grid.drho;
            let weight = rho.sin() * grid.drho * grid.dpsi;
            stats.patch_sr += weight;
            let dir = rectified_grid_direction(psi, rho);
            let bits = ctx.cell_bits(dir, window);
            states[r * grid.cols + c] = bits;
            match bits {
                3 => {
                    stats.both += 1;
                    stats.overlap_sr += weight;
                }
                1 => stats.a_only += 1,
                2 => stats.b_only += 1,
                _ => stats.both_invalid += 1,
            }
        }
        let row = &states[r * grid.cols..(r + 1) * grid.cols];
        if let (Some(first), Some(last)) = (
            row.iter().position(|b| *b == 3),
            row.iter().rposition(|b| *b == 3),
        ) {
            stats.interior_holes += row[first..=last].iter().filter(|b| **b == 0).count();
        }
    }
    stats
}

struct CoverageRow {
    label: String,
    grid: Grid,
    stats: PatchStats,
    true_sr: f64,
}

impl CoverageRow {
    fn coverage_pct(&self) -> f64 {
        if self.true_sr > 0.0 {
            100.0 * self.stats.overlap_sr / self.true_sr
        } else {
            0.0
        }
    }

    fn efficiency_pct(&self) -> f64 {
        if self.stats.patch_sr > 0.0 {
            100.0 * self.stats.overlap_sr / self.stats.patch_sr
        } else {
            0.0
        }
    }

    fn fill_pct(&self) -> f64 {
        let cells = self.grid.rows * self.grid.cols;
        100.0 * self.stats.both as f64 / cells as f64
    }
}

fn coverage_rows(
    ctx: &PairContext,
    plan: &RectificationPlan,
    options: &DemoOptions,
    defaults: &RectifyOptions,
) -> Vec<CoverageRow> {
    let mut rows = Vec::new();
    let grid = Grid::from_plan(plan, options.step_deg);
    rows.push(CoverageRow {
        label: "none".to_string(),
        stats: patch_stats(ctx, &grid, None),
        true_sr: ctx.true_overlap_sr(None),
        grid,
    });

    for &(min, max) in &options.rho_windows {
        let window = GroundWindow { min, max };
        let Some(grid) = ctx.clipped_grid(window, options.step_deg, defaults.max_rows, defaults.max_cols)
        else {
            continue;
        };
        rows.push(CoverageRow {
            label: format!("z[{min},{max}]"),
            stats: patch_stats(ctx, &grid, Some(window)),
            true_sr: ctx.true_overlap_sr(Some(window)),
            grid,
        });
    }
    rows
}

fn format_coverage_row(pair: &str, names: &str, row: &CoverageRow) -> String {
    let (psi_min, psi_max) = row.grid.psi_range_deg();
    let (rho_min, rho_max) = row.grid.rho_range_deg();
    format!(
        "pair{pair} {names} {} patch {}x{} dpsi_deg {:.4} drho_deg {:.4} needed {}x{} clamp_cols={} clamp_rows={} fill_pct {:.2} true_sr {:.6} patch_sr {:.6} overlap_sr {:.6} coverage_pct {:.2} patch_efficiency_pct {:.2} cells both={} a={} b={} invalid={} interior_holes={} rho_deg [{:.2},{:.2}] psi_deg [{:.2},{:.2}]",
        row.label,
        row.grid.cols,
        row.grid.rows,
        row.grid.dpsi.to_degrees(),
        row.grid.drho.to_degrees(),
        row.grid.needed_cols,
        row.grid.needed_rows,
        row.grid.clamped_cols(),
        row.grid.clamped_rows(),
        row.fill_pct(),
        row.true_sr,
        row.stats.patch_sr,
        row.stats.overlap_sr,
        row.coverage_pct(),
        row.efficiency_pct(),
        row.stats.both,
        row.stats.a_only,
        row.stats.b_only,
        row.stats.both_invalid,
        row.stats.interior_holes,
        rho_min,
        rho_max,
        psi_min,
        psi_max,
    )
}

struct PairReport {
    index: usize,
    names: String,
    plan: RectificationPlan,
    valid_left: usize,
    valid_right: usize,
    overlap: usize,
    left_bbox: String,
    right_bbox: String,
}

fn main() -> Result<(), Box<dyn Error>> {
    let options = parse_options()?;
    let calibration = Calibration::load_from_path(&options.calibration)?;
    let cal_dir = options
        .calibration
        .parent()
        .map(Path::to_path_buf)
        .unwrap_or_else(|| PathBuf::from("."));

    let requested = options.pairs.clone().unwrap_or_default();
    let pairs = resolve_pairs(&calibration, &requested)?;
    fs::create_dir_all(&options.out)?;

    println!(
        "pair  cameras                       baseline  psi[deg]          rho[deg]          patch      A_valid  B_valid  overlap  fill%   A_uv_bbox                 B_uv_bbox"
    );

    let mut reports = Vec::new();
    let mut skipped = Vec::new();
    let mut coverage_lines = Vec::new();
    let mut depth_lines = Vec::new();

    for (index, &(ia, ib)) in pairs.iter().enumerate() {
        let a = &calibration.cameras[ia];
        let b = &calibration.cameras[ib];
        let names = format!("{}-{}", a.name(), b.name());

        let rectify_options = RectifyOptions {
            dpsi_deg: options.step_deg,
            drho_deg: options.step_deg,
            max_rows: options.max_rows,
            max_cols: options.max_cols,
            ..RectifyOptions::default()
        };

        let Some(plan) = plan_pair(a, b, &rectify_options) else {
            println!("{index:<5} {names:<29} no overlapping wedge");
            skipped.push(format!("pair{index} {names}: no overlapping wedge"));
            continue;
        };

        let lut = RectificationLut::build(&plan, a, b);
        let a_image = load_rgb(&cal_dir.join(a.image_file()))?;
        let b_image = load_rgb(&cal_dir.join(b.image_file()))?;
        let rectified = warp(&lut, &a_image, &b_image);

        let stem = format!("pair{index}_{names}");
        save_rgb(&rectified.left, &options.out.join(format!("{stem}_left.png")))?;
        save_rgb(&rectified.right, &options.out.join(format!("{stem}_right.png")))?;
        let anaglyph = anaglyph(&rectified);
        save_rgb(&anaglyph, &options.out.join(format!("{stem}_anaglyph.png")))?;
        save_rgb(
            &upscale2x(&anaglyph),
            &options.out.join(format!("{stem}_anaglyph_2x.png")),
        )?;
        save_rgb(
            &blend(&rectified.left, &rectified.right),
            &options.out.join(format!("{stem}_blend.png")),
        )?;
        save_rgb(
            &grid_overlay(&rectified.left, &rectified.right),
            &options.out.join(format!("{stem}_grid.png")),
        )?;
        save_rgb(
            &valid_mask(&lut),
            &options.out.join(format!("{stem}_valid.png")),
        )?;

        let valid_left = count_valid(&lut, true);
        let valid_right = count_valid(&lut, false);
        let overlap = lut.overlap_count();
        let fill = 100.0 * overlap as f64 / (plan.rows * plan.cols) as f64;
        let left_bbox = format_bbox(uv_bounds(&lut, true));
        let right_bbox = format_bbox(uv_bounds(&lut, false));

        let (psi_min, psi_max) = range_deg(plan.psi0, plan.rows - 1, plan.dpsi);
        let (rho_min, rho_max) = range_deg(plan.rho0, plan.cols - 1, plan.drho);

        println!(
            "{index:<5} {names:<29} {:>8.4}  [{:>7.2},{:>7.2}]  [{:>7.2},{:>7.2}]  {:>4}x{:<4}  {:>8}  {:>7}  {:>7}  {:>5.1}  {:<25} {:<25}",
            plan.baseline,
            psi_min,
            psi_max,
            rho_min,
            rho_max,
            plan.cols,
            plan.rows,
            valid_left,
            valid_right,
            overlap,
            fill,
            left_bbox,
            right_bbox,
        );

        if options.coverage {
            let context = PairContext::new(a, b);
            let defaults = RectifyOptions::default();
            for row in coverage_rows(&context, &plan, &options, &defaults) {
                let line = format_coverage_row(&index.to_string(), &names, &row);
                println!("[coverage] {line}");
                coverage_lines.push(line);
            }
        }

        if options.depth_file.is_some() {
            let line = write_depth_outputs(&options, &plan, a, b, &rectified.left, index, &names)?;
            println!("{line}");
            depth_lines.push(line);
        }

        reports.push(PairReport {
            index,
            names,
            plan,
            valid_left,
            valid_right,
            overlap,
            left_bbox,
            right_bbox,
        });
    }
    let mut report = String::new();
    report.push_str(&format!("calibration: {}\n", options.calibration.display()));
    report.push_str(&format!("out: {}\n", options.out.display()));
    report.push_str(&format!("step_deg: {}\n", options.step_deg));
    report.push_str(&format!("pairs: {}\n\n", pairs.len()));
    report.push_str(
        "pair cameras baseline_m psi_min_deg psi_max_deg rho_min_deg rho_max_deg cols rows A_valid B_valid overlap fill_pct A_uv_bbox B_uv_bbox\n",
    );
    for entry in &reports {
        let (psi_min, psi_max) = range_deg(entry.plan.psi0, entry.plan.rows - 1, entry.plan.dpsi);
        let (rho_min, rho_max) = range_deg(entry.plan.rho0, entry.plan.cols - 1, entry.plan.drho);
        let fill = 100.0 * entry.overlap as f64 / (entry.plan.rows * entry.plan.cols) as f64;
        report.push_str(&format!(
            "pair{} {} {:.4} {:.2} {:.2} {:.2} {:.2} {} {} {} {} {} {:.2} {} {}\n",
            entry.index,
            entry.names,
            entry.plan.baseline,
            psi_min,
            psi_max,
            rho_min,
            rho_max,
            entry.plan.cols,
            entry.plan.rows,
            entry.valid_left,
            entry.valid_right,
            entry.overlap,
            fill,
            entry.left_bbox,
            entry.right_bbox,
        ));
    }
    for line in &skipped {
        report.push_str(&format!("skipped: {line}\n"));
    }
    if !coverage_lines.is_empty() {
        report.push_str("\n[coverage]\n");
        for line in &coverage_lines {
            report.push_str(line);
            report.push('\n');
        }
    }
    if !depth_lines.is_empty() {
        report.push_str("\n[depth]\n");
        for line in &depth_lines {
            report.push_str(line);
            report.push('\n');
        }
    }
    fs::write(options.out.join("report.txt"), report)?;

    println!("\nwrote {} files to {}", reports.len() * 7, options.out.display());
    Ok(())
}
