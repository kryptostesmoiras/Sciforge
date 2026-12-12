use super::rig::{Rig, standard_humanoid};
use super::constraints::{constrain_rotation, multiply};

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
        self.sample_at(rig, time, true)
    }

    pub fn sample_clamped(&self, rig: &Rig, time: f64) -> Pose {
        self.sample_at(rig, time, false)
    }

    pub(crate) fn sample_at(&self, rig: &Rig, time: f64, looping: bool) -> Pose {
        let mut local_rotations = vec![[0.0, 0.0, 0.0, 1.0]; rig.joints.len()];
        let t = if self.duration > 0.0 && time.is_finite() {
            if looping { time.rem_euclid(self.duration) } else { time.clamp(0.0,self.duration) }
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
            if degrees.is_finite() {
                local_rotations[track.joint] = multiply(local_rotations[track.joint], rotation(track.axis, degrees));
            }
        }
        for (joint,q) in rig.joints.iter().zip(&mut local_rotations) {
            *q = constrain_rotation(joint.name,*q).unwrap_or([0.,0.,0.,1.]);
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
        {
            let rig = standard_humanoid();
            walking_clip(&rig, 1.3).unwrap_or(AnimationClip { name: "walk_cycle_1s", duration: 1.0, tracks: Vec::new() })
        },
        AnimationClip {
            name: "raise_arms_1s",
            duration: 1.0,
            tracks: vec![
                track(8, [0.0, 0.0, 1.0], [0.0, 20.0, 45.0, 65.0, 85.0]),
                track(13, [0.0, 0.0, 1.0], [0.0, -20.0, -45.0, -65.0, -85.0]),
                track(9, [0.0, 1.0, 0.0], [0.0, 0.0, -5.0, -8.0, -10.0]),
                track(14, [0.0, 1.0, 0.0], [0.0, 0.0, 5.0, 8.0, 10.0]),
            ],
        },
    ]
}

pub fn walking_clip(rig: &Rig, speed_m_s: f64) -> Result<AnimationClip, &'static str> {
    rig.validate()?;
    if !speed_m_s.is_finite() || speed_m_s <= 0.0 { return Err("invalid walking speed"); }
    let joint = |name: &str| rig.joint_index(name).ok_or("missing walking joint");
    let hip=rig.joints[joint("hip_L")?].position;
    let ankle=rig.joints[joint("ankle_L")?].position;
    let length=hip.iter().zip(ankle.iter()).map(|(a,b)|(a-b).powi(2)).sum::<f64>().sqrt();
    if !length.is_finite() || length <= 1e-6 { return Err("invalid leg length"); }
    let froude=super::super::gait::froude_number(speed_m_s,length);
    if froude > 0.5 { return Err("speed outside walking model"); }
    let step_length=super::super::gait::stride_length_walking(length,froude);
    let duration=2.0*step_length/speed_m_s;
    if !duration.is_finite() || duration <= 0.0 { return Err("invalid gait duration"); }
    let amplitude=(0.5*step_length/length).clamp(0.,0.95).asin().to_degrees();
    let mut tracks=Vec::new();
    for (side,phase,sign) in [("L",0.0,1.0),("R",0.5,-1.0)] {
        for (part,axis) in [("hip",[1.,0.,0.]),("knee",[1.,0.,0.]),("ankle",[1.,0.,0.]),("shoulder",[0.,1.,0.]),("shoulder",[0.,0.,1.]),("elbow",[0.,1.,0.])] {
            let index=joint(&format!("{part}_{side}"))?;
            let keys=(0..=48).map(|i| {
                let t=i as f64/48.0;
                let p=(t+phase).rem_euclid(1.0);
                let wave=(std::f64::consts::TAU*p).cos();
                let swing=if p>=0.60 { (std::f64::consts::PI*(p-0.60)/0.40).sin() } else { 0.0 };
                let stance=if p<0.20 { (std::f64::consts::PI*p/0.20).sin() } else { 0.0 };
                let angle_degrees=match part {
                    "hip"=>-amplitude*wave,
                    "knee"=>5.0+12.0*stance+55.0*swing,
                    "ankle"=>8.0*wave-18.0*swing,
                    "shoulder" if axis[2]!=0.0=>-sign*75.0,
                    "shoulder"=>sign*amplitude*0.55*wave,
                    _=>-sign*(12.0+8.0*swing),
                };
                Keyframe { time:t*duration, angle_degrees }
            }).collect();
            tracks.push(JointRotationTrack { joint:index,axis,keys });
        }
    }
    Ok(AnimationClip { name:"walk_cycle_1s", duration, tracks })
}
