use super::rig::Rig;

#[derive(Clone, Copy, Debug)]
pub struct Keyframe {
    pub time: f64,
    pub angle_degrees: f64,
}

#[derive(Clone, Debug)]
pub struct JointRotationTrack {
    pub joint: usize,
    pub axis: [f64; 3],
    pub keys: Vec<Keyframe>,
}

#[derive(Clone, Debug)]
pub struct AnimationClip {
    pub name: &'static str,
    pub duration: f64,
    pub tracks: Vec<JointRotationTrack>,
}

#[derive(Clone, Debug)]
pub struct Pose {
    pub local_rotations: Vec<[f64; 4]>,
}

fn rotation(axis: [f64; 3], degrees: f64) -> [f64; 4] {
    let magnitude = axis.iter().map(|v| v * v).sum::<f64>().sqrt();
    if magnitude <= f64::EPSILON || !magnitude.is_finite() {
        return [0.0, 0.0, 0.0, 1.0];
    }
    let half = degrees.to_radians() * 0.5;
    let s = half.sin() / magnitude;
    [axis[0] * s, axis[1] * s, axis[2] * s, half.cos()]
}

impl AnimationClip {
    pub fn sample(&self, rig: &Rig, time: f64) -> Pose {
        let mut local_rotations = vec![[0.0, 0.0, 0.0, 1.0]; rig.joints.len()];
        let t = if self.duration > 0.0 && time.is_finite() {
            time.rem_euclid(self.duration)
        } else {
            0.0
        };
        for track in &self.tracks {
            if track.joint >= local_rotations.len() || track.keys.is_empty() {
                continue;
            }
            let mut degrees = track.keys[0].angle_degrees;
            for pair in track.keys.windows(2) {
                if t >= pair[0].time && t <= pair[1].time {
                    let span = pair[1].time - pair[0].time;
                    let blend = if span > 0.0 {
                        (t - pair[0].time) / span
                    } else {
                        0.0
                    };
                    degrees = pair[0].angle_degrees + blend
                        * (pair[1].angle_degrees - pair[0].angle_degrees);
                    break;
                }
                if t > pair[1].time {
                    degrees = pair[1].angle_degrees;
                }
            }
            local_rotations[track.joint] = rotation(track.axis, degrees);
        }
        Pose { local_rotations }
    }
}

fn track(joint: usize, axis: [f64; 3], angles: [f64; 5]) -> JointRotationTrack {
    let keys = angles
        .into_iter()
        .enumerate()
        .map(|(i, angle_degrees)| Keyframe {
            time: i as f64 / 4.0,
            angle_degrees,
        })
        .collect();
    JointRotationTrack { joint, axis, keys }
}

pub fn default_clips() -> Vec<AnimationClip> {
    vec![
        AnimationClip {
            name: "idle_breath_1s",
            duration: 1.0,
            tracks: vec![
                track(3, [1.0, 0.0, 0.0], [0.0, 1.0, 2.0, 1.0, 0.0]),
                track(5, [0.0, 0.0, 1.0], [0.0, 0.4, 0.0, -0.4, 0.0]),
                track(2, [1.0, 0.0, 0.0], [0.0, 0.3, 0.6, 0.3, 0.0]),
            ],
        },
        AnimationClip {
            name: "walk_cycle_1s",
            duration: 1.0,
            tracks: vec![
                track(17, [1.0, 0.0, 0.0], [0.0, 25.0, 0.0, -25.0, 0.0]),
                track(21, [1.0, 0.0, 0.0], [0.0, -25.0, 0.0, 25.0, 0.0]),
                track(18, [1.0, 0.0, 0.0], [10.0, 2.0, 10.0, 40.0, 10.0]),
                track(22, [1.0, 0.0, 0.0], [10.0, 40.0, 10.0, 2.0, 10.0]),
                track(8, [0.0, 0.0, 1.0], [0.0, -15.0, 0.0, 15.0, 0.0]),
                track(13, [0.0, 0.0, 1.0], [0.0, 15.0, 0.0, -15.0, 0.0]),
            ],
        },
        AnimationClip {
            name: "raise_arms_1s",
            duration: 1.0,
            tracks: vec![
                track(8, [0.0, 0.0, 1.0], [0.0, 20.0, 45.0, 65.0, 85.0]),
                track(13, [0.0, 0.0, 1.0], [0.0, -20.0, -45.0, -65.0, -85.0]),
                track(9, [0.0, 0.0, 1.0], [0.0, 0.0, 5.0, 8.0, 10.0]),
                track(14, [0.0, 0.0, 1.0], [0.0, 0.0, -5.0, -8.0, -10.0]),
            ],
        },
    ]
}
