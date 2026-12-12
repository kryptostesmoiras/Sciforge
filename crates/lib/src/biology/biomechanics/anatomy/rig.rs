#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum AnatomicalLayer { Bones, Muscles, Nerves, Organs, Skin }

#[derive(Clone, Debug)]
pub struct AnatomyMesh {
    pub name: String,
    pub layer: AnatomicalLayer,
    pub positions: Vec<[f64; 3]>,
    pub indices: Vec<u32>,
}

#[derive(Clone, Copy, Debug)]
pub struct Joint {
    pub name: &'static str,
    pub parent: Option<usize>,
    pub position: [f64; 3],
}

#[derive(Clone, Debug)]
pub struct Rig { pub joints: Vec<Joint> }

impl Rig {
    pub fn validate(&self) -> Result<(), &'static str> {
        if self.joints.is_empty() || self.joints.len() > u16::MAX as usize { return Err("invalid joint count"); }
        if self.joints[0].parent.is_some() || self.joints.iter().skip(1).any(|j| j.parent.is_none()) { return Err("rig must have one root"); }
        for (i, joint) in self.joints.iter().enumerate() {
            if joint.parent.is_some_and(|parent| parent >= i) { return Err("joint parents must precede children"); }
            if !joint.position.iter().all(|v| v.is_finite()) { return Err("non-finite joint position"); }
        }
        Ok(())
    }
}

pub fn standard_humanoid() -> Rig {
    let data: [(&str, Option<usize>, [f64; 3]); 25] = [
        ("pelvis", None, [0.0, -0.02, 0.0]),
        ("spine_low", Some(0), [0.0, 0.12, 0.0]),
        ("spine_mid", Some(1), [0.0, 0.30, 0.0]),
        ("chest", Some(2), [0.0, 0.46, 0.0]),
        ("neck", Some(3), [0.0, 0.60, 0.0]),
        ("head", Some(4), [0.0, 0.75, 0.0]),
        ("head_top", Some(5), [0.0, 0.89, 0.0]),
        ("clavicle_L", Some(3), [0.12, 0.53, 0.0]),
        ("shoulder_L", Some(7), [0.24, 0.51, 0.0]),
        ("elbow_L", Some(8), [0.45, 0.49, 0.0]),
        ("wrist_L", Some(9), [0.64, 0.48, 0.0]),
        ("hand_L", Some(10), [0.73, 0.48, 0.0]),
        ("clavicle_R", Some(3), [-0.12, 0.53, 0.0]),
        ("shoulder_R", Some(12), [-0.24, 0.51, 0.0]),
        ("elbow_R", Some(13), [-0.45, 0.49, 0.0]),
        ("wrist_R", Some(14), [-0.64, 0.48, 0.0]),
        ("hand_R", Some(15), [-0.73, 0.48, 0.0]),
        ("hip_L", Some(0), [0.16, -0.11, 0.0]),
        ("knee_L", Some(17), [0.17, -0.46, 0.0]),
        ("ankle_L", Some(18), [0.17, -0.82, 0.0]),
        ("foot_L", Some(19), [0.17, -0.93, 0.035]),
        ("hip_R", Some(0), [-0.16, -0.11, 0.0]),
        ("knee_R", Some(21), [-0.17, -0.46, 0.0]),
        ("ankle_R", Some(22), [-0.17, -0.82, 0.0]),
        ("foot_R", Some(23), [-0.17, -0.93, 0.035]),
    ];
    let mut rig = Rig { joints: data.into_iter().map(|(name, parent, position)| Joint { name, parent, position }).collect() };
    append_digits(&mut rig, 11, 1.0, false, &HAND_L);
    append_digits(&mut rig, 16, -1.0, false, &HAND_R);
    append_digits(&mut rig, 20, 1.0, true, &FOOT_L);
    append_digits(&mut rig, 24, -1.0, true, &FOOT_R);
    rig.joints.push(Joint { name: "jaw", parent: Some(5), position: [0.0, 0.72, 0.035] });
    rig
}

const HAND_L: [&[&str]; 5] = [&["finger_1_1_L", "finger_1_2_L"], &["finger_2_1_L", "finger_2_2_L", "finger_2_3_L"], &["finger_3_1_L", "finger_3_2_L", "finger_3_3_L"], &["finger_4_1_L", "finger_4_2_L", "finger_4_3_L"], &["finger_5_1_L", "finger_5_2_L", "finger_5_3_L"]];

const HAND_R: [&[&str]; 5] = [&["finger_1_1_R", "finger_1_2_R"], &["finger_2_1_R", "finger_2_2_R", "finger_2_3_R"], &["finger_3_1_R", "finger_3_2_R", "finger_3_3_R"], &["finger_4_1_R", "finger_4_2_R", "finger_4_3_R"], &["finger_5_1_R", "finger_5_2_R", "finger_5_3_R"]];

const FOOT_L: [&[&str]; 5] = [&["toe_1_1_L", "toe_1_2_L"], &["toe_2_1_L", "toe_2_2_L", "toe_2_3_L"], &["toe_3_1_L", "toe_3_2_L", "toe_3_3_L"], &["toe_4_1_L", "toe_4_2_L", "toe_4_3_L"], &["toe_5_1_L", "toe_5_2_L", "toe_5_3_L"]];

const FOOT_R: [&[&str]; 5] = [&["toe_1_1_R", "toe_1_2_R"], &["toe_2_1_R", "toe_2_2_R", "toe_2_3_R"], &["toe_3_1_R", "toe_3_2_R", "toe_3_3_R"], &["toe_4_1_R", "toe_4_2_R", "toe_4_3_R"], &["toe_5_1_R", "toe_5_2_R", "toe_5_3_R"]];

fn append_digits(rig: &mut Rig, root: usize, side: f64, foot: bool, names: &[&[&'static str]; 5]) {
    let origin = rig.joints[root].position;
    for (digit, chain) in names.iter().enumerate() {
        let mut parent = root;
        for (segment, &name) in chain.iter().enumerate() {
            let d = digit as f64;
            let s = segment as f64;
            let position = if foot {
                [origin[0] + side * (d - 2.0) * 0.021, origin[1] - 0.012, origin[2] + 0.055 + s * (0.025 - d * 0.002)]
            } else {
                [origin[0] + side * (if digit == 0 { 0.012 + s * 0.025 } else { 0.035 + s * (0.030 - (d - 2.0).abs() * 0.004) }), origin[1] - if digit == 0 { 0.025 + s * 0.016 } else { 0.0 }, origin[2] + (d - 2.0) * 0.021]
            };
            let index = rig.joints.len();
            rig.joints.push(Joint { name, parent: Some(parent), position });
            parent = index;
        }
    }
}

impl Rig {
    pub fn joint_index(&self, name: &str) -> Option<usize> {
        self.joints.iter().position(|joint| joint.name == name)
    }
}
