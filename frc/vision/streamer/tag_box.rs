//! Makes an overlay with a box standing on each AprilTag, from the detector's `TargetMap`.  The box
//! shows the pose that the localizer gets, so a wrong pose is easy to see.
//!
//! The detector's poses are in the frame of an undistorted camera, but the box is drawn on the raw
//! image.  So each point is projected with the camera's intrinsics, and then distorted with the
//! calibration's model.  That is either OpenCV's or Kannala-Brandt's.  ReDistort in
//! frc/orin/distortion.h does the same.  Distortion bends straight lines, so each edge of the box
//! is split into short segments that follow the curve.

use camera_constants_rust_fbs::frc::vision as constants;
use camera_constants_rust_fbs::frc::vision::calibration::DistortionModel;
use detector_calibration_rust_fbs::frc::vision as detector;
use target_map_rust_fbs::frc::vision as target_map;

use crate::overlay::{Lines, Overlay, Rgba};

/// A camera's intrinsics and distortion, from its calibration.
#[derive(Clone, Debug, PartialEq)]
pub struct Intrinsics {
    pub fx: f64,
    pub fy: f64,
    pub cx: f64,
    pub cy: f64,
    /// The distortion coefficients.  For OpenCV's model with 5 or 8 parameters, these are k1, k2,
    /// p1, p2, k3, k4, k5 and k6.  For Kannala-Brandt's, they are k1 to k4.  The unused ones are 0.
    pub dist: [f64; 8],
    /// Which model `dist` is for.
    pub model: DistortionModel,
}

impl Intrinsics {
    /// Returns the calibration of `camera` on `node`, from a `CameraConstants` message.  Returns
    /// `None` if it isn't there, or isn't valid.
    pub fn find(constants_data: &[u8], node: &str, camera: u32) -> Option<Self> {
        let constants = constants::root_as_camera_constants(constants_data).ok()?;
        let calibration = constants.calibration()?.iter().find(|calibration| {
            calibration.node_name() == Some(node)
                && u32::try_from(calibration.camera_number()) == Ok(camera)
        })?;
        Self::from_parts(
            calibration.intrinsics()?.iter(),
            calibration.dist_coeffs().iter().flatten(),
            calibration.distortion_model(),
        )
    }

    /// Returns the calibration a camera's detector says it is using, from its `DetectorCalibration`
    /// message.  Returns `None` if it isn't there, or isn't valid.
    ///
    /// This can be different from the one in the vision constants, because the detector uses the
    /// calibration in the camera's flash if there is one.  The tags' poses are computed with the
    /// detector's calibration.  Drawing them with another one would put the boxes in the wrong
    /// place.
    pub fn of_detector(data: &[u8]) -> Option<Self> {
        let calibration = detector::root_as_detector_calibration(data)
            .ok()?
            .calibration()?;
        Self::from_parts(
            calibration.intrinsics()?.iter(),
            calibration.dist_coeffs().iter().flatten(),
            DistortionModel(calibration.distortion_model().0),
        )
    }

    /// Makes an `Intrinsics`.  `k` is the 3x3 camera matrix, in row-major order.  Returns `None` if
    /// it doesn't have 9 elements.
    fn from_parts(
        k: impl Iterator<Item = f32>,
        dist_coeffs: impl Iterator<Item = f32>,
        model: DistortionModel,
    ) -> Option<Self> {
        let k: Vec<f64> = k.map(f64::from).collect();
        if k.len() != 9 {
            return None;
        }
        let mut dist = [0.0; 8];
        for (d, c) in dist.iter_mut().zip(dist_coeffs) {
            *d = f64::from(c);
        }
        Some(Self {
            fx: k[0],
            cx: k[2],
            fy: k[4],
            cy: k[5],
            dist,
            model,
        })
    }

    /// Projects the point `p`, in meters in the camera's frame, to a pixel in the raw image.
    /// Returns `None` if the point is behind the camera.
    fn project(&self, p: [f64; 3]) -> Option<(f64, f64)> {
        // For p = (X, Y, Z), let (x, y) = (X / Z, Y / Z).  Then the pixel is (fx x' + cx, fy y' +
        // cy), where (x', y') is the distorted (x, y).
        if !(p[2] > 1e-3) {
            return None;
        }
        let (x, y) = (p[0] / p[2], p[1] / p[2]);
        match self.model {
            DistortionModel::KANNALA_BRANDT => {
                // Kannala-Brandt's model distorts the angle from the camera's axis:
                //
                //   r = |(x, y)|, theta = atan(r)
                //   theta' = theta (1 + k1 theta^2 + k2 theta^4 + k3 theta^6 + k4 theta^8)
                //   (x', y') = (x, y) theta' / r
                //
                // On the axis, theta' / r approaches 1.
                let [k1, k2, k3, k4, ..] = self.dist;
                let r = (x * x + y * y).sqrt();
                let scale = if r < 1e-12 {
                    1.0
                } else {
                    let theta = r.atan();
                    let t2 = theta * theta;
                    theta * (1.0 + t2 * (k1 + t2 * (k2 + t2 * (k3 + t2 * k4)))) / r
                };
                Some((self.fx * x * scale + self.cx, self.fy * y * scale + self.cy))
            }
            DistortionModel::OPENCV | DistortionModel::OPENCV_RATIONAL => {
                // OpenCV's model has a radial part and a tangential part:
                //
                //   r^2 = x^2 + y^2
                //   radial = (1 + k1 r^2 + k2 r^4 + k3 r^6) / (1 + k4 r^2 + k5 r^4 + k6 r^6)
                //   x' = x radial + 2 p1 x y + p2 (r^2 + 2 x^2)
                //   y' = y radial + p1 (r^2 + 2 y^2) + 2 p2 x y
                let [k1, k2, p1, p2, k3, k4, k5, k6] = self.dist;
                let r2 = x * x + y * y;
                let radial = (1.0 + r2 * (k1 + r2 * (k2 + r2 * k3)))
                    / (1.0 + r2 * (k4 + r2 * (k5 + r2 * k6)));
                let xd = x * radial + 2.0 * p1 * x * y + p2 * (r2 + 2.0 * x * x);
                let yd = y * radial + p1 * (r2 + 2.0 * y * y) + 2.0 * p2 * x * y;
                Some((self.fx * xd + self.cx, self.fy * yd + self.cy))
            }
            // A model from newer code than this.
            _ => None,
        }
    }
}

/// A tag's pose in the camera's frame.
#[derive(Clone, Copy, Debug)]
struct Pose {
    /// The rotation matrix, in row-major order.
    rotation: [[f64; 3]; 3],
    translation: [f64; 3],
}

impl Pose {
    /// Makes a pose from a quaternion, which doesn't have to be normalized.  Returns `None` if it
    /// is zero.
    fn from_quaternion(w: f64, x: f64, y: f64, z: f64, translation: [f64; 3]) -> Option<Self> {
        let n = (w * w + x * x + y * y + z * z).sqrt();
        if !(n > 0.0) {
            return None;
        }
        let (w, x, y, z) = (w / n, x / n, y / n, z / n);
        Some(Self {
            rotation: [
                [
                    1.0 - 2.0 * (y * y + z * z),
                    2.0 * (x * y - w * z),
                    2.0 * (x * z + w * y),
                ],
                [
                    2.0 * (x * y + w * z),
                    1.0 - 2.0 * (x * x + z * z),
                    2.0 * (y * z - w * x),
                ],
                [
                    2.0 * (x * z - w * y),
                    2.0 * (y * z + w * x),
                    1.0 - 2.0 * (x * x + y * y),
                ],
            ],
            translation,
        })
    }

    /// Transforms the point `p` from the tag's frame to the camera's frame.
    fn apply(&self, p: [f64; 3]) -> [f64; 3] {
        let r = &self.rotation;
        let t = &self.translation;
        [
            r[0][0] * p[0] + r[0][1] * p[1] + r[0][2] * p[2] + t[0],
            r[1][0] * p[0] + r[1][1] * p[1] + r[1][2] * p[2] + t[1],
            r[2][0] * p[0] + r[2][1] * p[1] + r[2][2] * p[2] + t[2],
        ]
    }
}

/// The color of each of the box's edges says which of the tag's axes it is parallel to. x is red, y
/// is green and z is blue, like OpenCV's drawFrameAxes.
const X_COLOR: Rgba = Rgba {
    r: 1.0,
    g: 0.0,
    b: 0.0,
    a: 1.0,
};
const Y_COLOR: Rgba = Rgba {
    r: 0.0,
    g: 1.0,
    b: 0.0,
    a: 1.0,
};
const Z_COLOR: Rgba = Rgba {
    r: 0.0,
    g: 0.0,
    b: 1.0,
    a: 1.0,
};
/// The width of the lines, in image pixels.
const THICKNESS: f64 = 3.0;
/// The number of segments each edge is split into.
const SUBDIVISIONS: usize = 4;

/// One edge of a box, split into segments.
struct Edge {
    /// The distance of the edge's middle from the camera, along the camera's axis, in meters.
    depth: f64,
    lines: Lines,
}

/// Returns the 12 edges of a cube standing on the tag at `pose`.  The cube is `tag_size` meters
/// wide.  Returns `None` if any of it is behind the camera.
///
/// In the detector's tag frame, x points right and y points down across the face of the tag, and z
/// points into it.  So the cube goes from z = 0 to z = -`tag_size`, which is toward the camera.
fn tag_box(pose: &Pose, intrinsics: &Intrinsics, tag_size: f64) -> Option<Vec<Edge>> {
    let h = tag_size / 2.0;
    let mut edges = Vec::with_capacity(12);
    // Projects the edge from `a` to `b`, split into SUBDIVISIONS segments, and adds it to `edges`.
    let mut edge = |color: Rgba, a: [f64; 3], b: [f64; 3]| -> Option<()> {
        let at = |f: f64| {
            [
                a[0] + f * (b[0] - a[0]),
                a[1] + f * (b[1] - a[1]),
                a[2] + f * (b[2] - a[2]),
            ]
        };
        let mut points = Vec::with_capacity(2 * SUBDIVISIONS);
        let mut previous = intrinsics.project(pose.apply(a))?;
        for step in 1..=SUBDIVISIONS {
            let next = intrinsics.project(pose.apply(at(step as f64 / SUBDIVISIONS as f64)))?;
            points.extend([previous, next]);
            previous = next;
        }
        edges.push(Edge {
            depth: pose.apply(at(0.5))[2],
            lines: Lines {
                points,
                color,
                thickness: THICKNESS,
            },
        });
        Some(())
    };
    // The edges of the face on the tag, and of the face toward the camera.
    for z in [0.0, -tag_size] {
        for y in [h, -h] {
            edge(X_COLOR, [-h, y, z], [h, y, z])?;
        }
        for x in [-h, h] {
            edge(Y_COLOR, [x, h, z], [x, -h, z])?;
        }
    }
    // The edges that connect the two faces.
    for (x, y) in [(-h, h), (h, h), (h, -h), (-h, -h)] {
        edge(Z_COLOR, [x, y, 0.0], [x, y, -tag_size])?;
    }
    Some(edges)
}

/// Returns the overlay for a `TargetMap` message, with a box on each tag.  Its capture time is the
/// capture time of the image that the tags were found in.  If `intrinsics` is `None`, the overlay
/// has no boxes.  `tag_size` is in meters.
///
/// Returns an error if `data` isn't a valid `TargetMap`.
pub fn target_map_overlay(
    data: &[u8],
    intrinsics: Option<&Intrinsics>,
    tag_size: f64,
) -> Result<Overlay, flatbuffers::InvalidFlatbuffer> {
    let map = target_map::root_as_target_map(data)?;
    let mut overlay = Overlay {
        capture_ns: map.monotonic_timestamp_ns(),
        lines: vec![],
    };
    let Some(intrinsics) = intrinsics else {
        return Ok(overlay);
    };
    let mut edges = Vec::new();
    for target in map.target_poses().iter().flatten() {
        let (Some(position), Some(orientation)) = (target.position(), target.orientation()) else {
            continue;
        };
        let Some(pose) = Pose::from_quaternion(
            orientation.w(),
            orientation.x(),
            orientation.y(),
            orientation.z(),
            [position.x(), position.y(), position.z()],
        ) else {
            continue;
        };
        if let Some(tag_edges) = tag_box(&pose, intrinsics, tag_size) {
            edges.extend(tag_edges);
        }
    }
    // Draw the farthest edges first, so the nearer ones cover them.
    edges.sort_by(|a, b| b.depth.total_cmp(&a.depth));
    overlay.lines = edges.into_iter().map(|edge| edge.lines).collect();
    Ok(overlay)
}

#[cfg(test)]
mod tests {
    use super::*;
    use flatbuffers::FlatBufferBuilder;

    const CAMERA: Intrinsics = Intrinsics {
        fx: 1000.0,
        fy: 1000.0,
        cx: 800.0,
        cy: 650.0,
        dist: [0.0; 8],
        model: DistortionModel::OPENCV,
    };

    /// Makes a TargetMap of tags, each with a position and a quaternion in w, x, y, z order.
    fn target_map(capture_ns: i64, tags: &[([f64; 3], [f64; 4])]) -> Vec<u8> {
        let mut fbb = FlatBufferBuilder::new();
        let poses: Vec<_> = tags
            .iter()
            .enumerate()
            .map(|(id, &([x, y, z], [qw, qx, qy, qz]))| {
                let position =
                    target_map::Position::create(&mut fbb, &target_map::PositionArgs { x, y, z });
                let orientation = target_map::Quaternion::create(
                    &mut fbb,
                    &target_map::QuaternionArgs {
                        w: qw,
                        x: qx,
                        y: qy,
                        z: qz,
                    },
                );
                target_map::TargetPoseFbs::create(
                    &mut fbb,
                    &target_map::TargetPoseFbsArgs {
                        id: id as u64,
                        position: Some(position),
                        orientation: Some(orientation),
                        ..Default::default()
                    },
                )
            })
            .collect();
        let poses = fbb.create_vector(&poses);
        let map = target_map::TargetMap::create(
            &mut fbb,
            &target_map::TargetMapArgs {
                target_poses: Some(poses),
                monotonic_timestamp_ns: capture_ns,
                ..Default::default()
            },
        );
        fbb.finish_minimal(map);
        fbb.finished_data().to_vec()
    }

    const FACING: [f64; 4] = [1.0, 0.0, 0.0, 0.0];

    fn close(a: (f64, f64), b: (f64, f64)) -> bool {
        (a.0 - b.0).abs() < 1e-6 && (a.1 - b.1).abs() < 1e-6
    }

    /// Returns every edge of `color` as one list of lines.  These are the edges parallel to one of
    /// the tag's axes.
    fn by_color(overlay: &Overlay, color: Rgba) -> Lines {
        let mut all = Lines {
            points: vec![],
            color,
            thickness: THICKNESS,
        };
        for points in overlay.lines.iter().filter(|p| p.color == color) {
            all.points.extend(&points.points);
        }
        all
    }

    /// Returns every point of a list of lines, without duplicates.
    fn corners(points: &Lines) -> Vec<(f64, f64)> {
        let mut unique: Vec<(f64, f64)> = Vec::new();
        for &p in &points.points {
            if !unique.iter().any(|&q| close(p, q)) {
                unique.push(p);
            }
        }
        unique
    }

    fn has(points: &Lines, p: (f64, f64)) -> bool {
        points.points.iter().any(|&q| close(p, q))
    }

    #[test]
    fn a_box_stands_out_of_the_tag_towards_the_camera() {
        // The tag is 0.2 m wide and 2 m straight ahead, facing the camera.
        let data = target_map(123, &[([0.0, 0.0, 2.0], FACING)]);
        let overlay = target_map_overlay(&data, Some(&CAMERA), 0.2).unwrap();
        assert_eq!(overlay.capture_ns, 123);
        assert_eq!(overlay.lines.len(), 12);
        let x = &by_color(&overlay, X_COLOR);
        let y = &by_color(&overlay, Y_COLOR);
        let z = &by_color(&overlay, Z_COLOR);
        for axis in [x, y, z] {
            // There are 4 edges, each with SUBDIVISIONS segments of 2 points.
            assert_eq!(axis.points.len(), 4 * SUBDIVISIONS * 2);
        }
        // The tag's corners are 0.1 m from its center in x and y.  At 2 m, that is 50 pixels.  The
        // box's front face is 0.2 m nearer, at 1.8 m, so it looks bigger.
        let near = 100.0 / 1.8;
        // The x edges are the top and bottom of the tag, and of the front face.
        assert!(has(x, (750.0, 700.0)) && has(x, (850.0, 600.0)));
        assert!(has(x, (775.0, 700.0)), "split into quarters");
        assert!(has(x, (800.0 + near, 650.0 + near)));
        // The z edges go from each corner of the tag to the same corner of the front face.
        assert!(has(z, (750.0, 700.0)) && has(z, (800.0 - near, 650.0 + near)));
        // Without distortion the edge is straight, so all of its points are on one line.
        let bottom: Vec<_> = corners(x)
            .into_iter()
            .filter(|p| (p.1 - 700.0).abs() < 1e-6)
            .collect();
        assert_eq!(bottom.len(), SUBDIVISIONS + 1);
        // The y edges are the left and right of the tag, and of the front face.
        assert!(y.points.iter().all(|p| (p.0 - 750.0).abs() < 1e-6
            || (p.0 - 850.0).abs() < 1e-6
            || (p.0 - (800.0 - near)).abs() < 1e-6
            || (p.0 - (800.0 + near)).abs() < 1e-6));
    }

    #[test]
    fn turning_the_tag_turns_the_box() {
        // The tag is turned 90 degrees about the camera's axis.
        let half = std::f64::consts::FRAC_1_SQRT_2;
        let data = target_map(0, &[([0.0, 0.0, 2.0], [half, 0.0, 0.0, half])]);
        let overlay = target_map_overlay(&data, Some(&CAMERA), 0.2).unwrap();
        // The tag's x axis is the camera's y axis now, so its x edges go down the image.
        let x = &by_color(&overlay, X_COLOR);
        assert!(x
            .points
            .chunks_exact(2)
            .all(|s| (s[0].0 - s[1].0).abs() < 1e-6));
        assert!(has(x, (750.0, 600.0)));
    }

    #[test]
    fn the_box_bends_with_the_lens() {
        // The tag is off to the side, where barrel distortion moves it toward the center of the
        // image.
        let mut barrel = CAMERA.clone();
        barrel.dist[0] = -0.3;
        let data = target_map(0, &[([1.0, 0.0, 2.0], FACING)]);
        let straight = target_map_overlay(&data, Some(&CAMERA), 0.2).unwrap();
        let bent = target_map_overlay(&data, Some(&barrel), 0.2).unwrap();
        let corner = |a: &Overlay| {
            by_color(a, Z_COLOR)
                .points
                .iter()
                .map(|p| p.0)
                .fold(f64::INFINITY, f64::min)
        };
        assert!(corner(&bent) < corner(&straight));
    }

    #[test]
    fn kannala_brandt_projects_by_the_angle() {
        // Without coefficients, the distorted radius is the angle.  So a point 45 degrees off the
        // axis is pi / 4 focal lengths from the center, instead of 1.
        let mut lens = CAMERA.clone();
        lens.model = DistortionModel::KANNALA_BRANDT;
        let (u, v) = lens.project([1.0, 0.0, 1.0]).unwrap();
        assert!((u - (800.0 + 1000.0 * std::f64::consts::FRAC_PI_4)).abs() < 1e-9);
        assert!((v - 650.0).abs() < 1e-9);
        // A positive k1 moves it farther out.
        lens.dist[0] = 0.1;
        assert!(lens.project([1.0, 0.0, 1.0]).unwrap().0 > u);
    }

    #[test]
    fn nearer_edges_are_drawn_over_farther_ones() {
        // There are two tags.  The second is nearer.  It is also tilted, so its edges are at
        // different depths.
        let tilt = (0.3f64 / 2.0).cos();
        let data = target_map(
            0,
            &[
                ([0.0, 0.0, 2.0], FACING),
                ([0.1, 0.0, 1.0], [tilt, (0.3f64 / 2.0).sin(), 0.0, 0.0]),
            ],
        );
        let overlay = target_map_overlay(&data, Some(&CAMERA), 0.2).unwrap();
        assert_eq!(overlay.lines.len(), 24);
        // The edges are drawn in order, so they should be sorted farthest first.  An edge's length
        // in the image gives its depth, because every edge is 0.2 m long and nearer ones look
        // longer.
        let depth = |points: &Lines| {
            let (a, b) = (points.points[0], points.points[points.points.len() - 1]);
            0.2 * CAMERA.fx / ((a.0 - b.0).powi(2) + (a.1 - b.1).powi(2)).sqrt()
        };
        let x_edges: Vec<f64> = overlay
            .lines
            .iter()
            .filter(|p| p.color == X_COLOR)
            .map(depth)
            .collect();
        assert!(
            x_edges.windows(2).all(|w| w[0] >= w[1] - 1e-9),
            "{x_edges:?}"
        );
        // All of the far tag's edges come before the near tag's.
        assert!(x_edges[..4].iter().all(|&d| d > 1.5));
    }

    #[test]
    fn nothing_drawn_without_intrinsics_or_in_front_of_the_lens() {
        let data = target_map(77, &[([0.0, 0.0, 2.0], FACING)]);
        let overlay = target_map_overlay(&data, None, 0.2).unwrap();
        // The overlay still has its capture time, so that the frame doesn't wait until its
        // deadline.
        assert_eq!(overlay.capture_ns, 77);
        assert!(overlay.lines.is_empty());
        // The tag is so close that the box would go behind the camera.
        let data = target_map(0, &[([0.0, 0.0, 0.1], FACING)]);
        assert!(target_map_overlay(&data, Some(&CAMERA), 0.2)
            .unwrap()
            .lines
            .is_empty());
        assert!(target_map_overlay(&[], Some(&CAMERA), 0.2).is_err());
    }

    fn camera_constants(calibrations: &[(&str, i32, [f32; 9], &[f32])]) -> Vec<u8> {
        camera_constants_with_model(
            &calibrations
                .iter()
                .map(|&(node, camera, k, dist)| {
                    (
                        node,
                        camera,
                        k,
                        dist,
                        constants::calibration::DistortionModel::OPENCV,
                    )
                })
                .collect::<Vec<_>>(),
        )
    }

    fn camera_constants_with_model(
        calibrations: &[(
            &str,
            i32,
            [f32; 9],
            &[f32],
            constants::calibration::DistortionModel,
        )],
    ) -> Vec<u8> {
        use constants::calibration as cal;
        let mut fbb = FlatBufferBuilder::new();
        let calibrations: Vec<_> = calibrations
            .iter()
            .map(|&(node, camera, k, dist, model)| {
                let node_name = fbb.create_string(node);
                let intrinsics = fbb.create_vector(&k);
                let dist_coeffs = fbb.create_vector(dist);
                cal::CameraCalibration::create(
                    &mut fbb,
                    &cal::CameraCalibrationArgs {
                        node_name: Some(node_name),
                        camera_number: camera,
                        intrinsics: Some(intrinsics),
                        dist_coeffs: Some(dist_coeffs),
                        distortion_model: model,
                        ..Default::default()
                    },
                )
            })
            .collect();
        let calibrations = fbb.create_vector(&calibrations);
        let root = constants::CameraConstants::create(
            &mut fbb,
            &constants::CameraConstantsArgs {
                calibration: Some(calibrations),
                ..Default::default()
            },
        );
        fbb.finish_minimal(root);
        fbb.finished_data().to_vec()
    }

    #[test]
    fn takes_the_detectors_calibration() {
        use detector::calibration as cal;
        let mut fbb = FlatBufferBuilder::new();
        let intrinsics =
            fbb.create_vector(&[1110.0f32, 0.0, 966.0, 0.0, 1111.0, 570.0, 0.0, 0.0, 1.0]);
        let dist_coeffs = fbb.create_vector(&[-0.12f32, 0.035, -0.018, 0.003]);
        let calibration = cal::CameraCalibration::create(
            &mut fbb,
            &cal::CameraCalibrationArgs {
                intrinsics: Some(intrinsics),
                dist_coeffs: Some(dist_coeffs),
                distortion_model: cal::DistortionModel::KANNALA_BRANDT,
                ..Default::default()
            },
        );
        let root = detector::DetectorCalibration::create(
            &mut fbb,
            &detector::DetectorCalibrationArgs {
                source: detector::CalibrationSource::CAMERA_FLASH,
                calibration: Some(calibration),
                ..Default::default()
            },
        );
        fbb.finish_minimal(root);
        let own = Intrinsics::of_detector(fbb.finished_data()).unwrap();
        assert_eq!(
            (own.fx, own.fy, own.cx, own.cy),
            (1110.0, 1111.0, 966.0, 570.0)
        );
        assert_eq!(own.model, DistortionModel::KANNALA_BRANDT);
        assert_eq!(own.dist[1], f64::from(0.035f32));

        let mut empty = FlatBufferBuilder::new();
        let root = detector::DetectorCalibration::create(&mut empty, &Default::default());
        empty.finish_minimal(root);
        assert_eq!(Intrinsics::of_detector(empty.finished_data()), None);
        assert_eq!(Intrinsics::of_detector(&[]), None);
    }

    #[test]
    fn finds_each_cameras_calibration() {
        let k = |f: f32| [f, 0.0, 800.0, 0.0, f, 650.0, 0.0, 0.0, 1.0];
        let data = camera_constants(&[
            ("orin", 0, k(1000.0), &[0.1, 0.2, 0.3, 0.4, 0.5]),
            ("orin", 1, k(1100.0), &[]),
            ("imu", 0, k(1200.0), &[]),
        ]);
        let zero = Intrinsics::find(&data, "orin", 0).unwrap();
        assert_eq!(zero.fx, 1000.0);
        assert_eq!(zero.cy, 650.0);
        assert_eq!(zero.dist[..5], [0.1f32, 0.2, 0.3, 0.4, 0.5].map(f64::from));
        assert_eq!(zero.dist[5..], [0.0; 3]);
        assert_eq!(Intrinsics::find(&data, "orin", 1).unwrap().fx, 1100.0);
        assert_eq!(Intrinsics::find(&data, "imu", 0).unwrap().fx, 1200.0);
        assert_eq!(Intrinsics::find(&data, "orin", 2), None);
        assert_eq!(Intrinsics::find(&[], "orin", 0), None);
        assert_eq!(zero.model, DistortionModel::OPENCV);

        let fisheye = camera_constants_with_model(&[(
            "orin",
            0,
            k(650.0),
            &[0.025, 0.001, 0.004, -0.002],
            constants::calibration::DistortionModel::KANNALA_BRANDT,
        )]);
        let lens = Intrinsics::find(&fisheye, "orin", 0).unwrap();
        assert_eq!(lens.model, DistortionModel::KANNALA_BRANDT);
        assert_eq!(
            lens.dist[..4],
            [0.025f32, 0.001, 0.004, -0.002].map(f64::from)
        );
    }
}
