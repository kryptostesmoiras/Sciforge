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
    Rig { joints: data.into_iter().map(|(name, parent, position)| Joint { name, parent, position }).collect() }
}
