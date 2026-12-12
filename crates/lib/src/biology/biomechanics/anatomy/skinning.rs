use super::animation::Pose;
use super::constraints::{constrain_pose, multiply, normalize};
use super::rig::{AnatomyMesh, Rig};

#[derive(Clone, Copy, Debug)]
pub struct VertexWeights {
    pub joints: [u16; 4],
    pub weights: [f64; 4],
}

#[derive(Clone, Debug)]
pub struct SkinnedMesh {
    pub mesh: AnatomyMesh,
    pub influences: Vec<VertexWeights>,
}

fn subtract(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

fn add(a: [f64; 3], b: [f64; 3]) -> [f64; 3] {
    [a[0] + b[0], a[1] + b[1], a[2] + b[2]]
}

fn rotate(q: [f64; 4], p: [f64; 3]) -> [f64; 3] {
    let u = [q[0], q[1], q[2]];
    let cross = [
        u[1] * p[2] - u[2] * p[1],
        u[2] * p[0] - u[0] * p[2],
        u[0] * p[1] - u[1] * p[0],
    ];
    let cross2 = [
        u[1] * cross[2] - u[2] * cross[1],
        u[2] * cross[0] - u[0] * cross[2],
        u[0] * cross[1] - u[1] * cross[0],
    ];
    [
        p[0] + 2.0 * (q[3] * cross[0] + cross2[0]),
        p[1] + 2.0 * (q[3] * cross[1] + cross2[1]),
        p[2] + 2.0 * (q[3] * cross[2] + cross2[2]),
    ]
}

impl SkinnedMesh {
    pub fn validate(&self, rig: &Rig) -> Result<(), &'static str> {
        rig.validate()?;
        if self.mesh.positions.len() != self.influences.len() {
            return Err("one weight set required for each vertex");
        }
        if self.mesh.indices.iter().any(|&i| i as usize >= self.mesh.positions.len()) {
            return Err("mesh index outside vertex range");
        }
        if self.mesh.positions.iter().flatten().any(|v| !v.is_finite()) {
            return Err("non-finite vertex");
        }
        for influence in &self.influences {
            if influence.weights.iter().any(|v| !v.is_finite() || *v < 0.0) {
                return Err("invalid vertex weight");
            }
            let sum: f64 = influence.weights.iter().sum();
            if (sum - 1.0).abs() > 1e-6 {
                return Err("weights must sum to one");
            }
            for &joint in &influence.joints {
                if joint as usize >= rig.joints.len() {
                    return Err("joint index outside rig");
                }
            }
        }
        Ok(())
    }

    pub fn deform(&self, rig: &Rig, pose: &Pose) -> Result<AnatomyMesh, &'static str> {
        self.validate(rig)?;
        if pose.local_rotations.len() != rig.joints.len() {
            return Err("pose joint count mismatch");
        }
        let mut rotations = pose.local_rotations.clone();
        constrain_pose(rig, &mut rotations)?;
        let mut global_rotation = vec![[0.0, 0.0, 0.0, 1.0]; rig.joints.len()];
        let mut global_position = vec![[0.0; 3]; rig.joints.len()];
        for (i, joint) in rig.joints.iter().enumerate() {
            let q = rotations[i];
            if q.iter().any(|v| !v.is_finite()) {
                return Err("non-finite rotation");
            }
            if let Some(parent) = joint.parent {
                global_rotation[i] = normalize(multiply(global_rotation[parent], q)).ok_or("invalid global rotation")?;
                let local_offset = subtract(joint.position, rig.joints[parent].position);
                global_position[i] = add(
                    global_position[parent],
                    rotate(global_rotation[parent], local_offset),
                );
            } else {
                global_rotation[i] = q;
                global_position[i] = joint.position;
            }
        }
        let mut result = self.mesh.clone();
        for (i, vertex) in result.positions.iter_mut().enumerate() {
            let rest = self.mesh.positions[i];
            let mut real = [0.0; 4];
            let mut dual = [0.0; 4];
            let mut reference = None;
            for (&joint, &weight) in self.influences[i].joints.iter().zip(self.influences[i].weights.iter()) {
                if weight == 0.0 { continue; }
                let j = joint as usize;
                let q = global_rotation[j];
                let t = subtract(global_position[j], rotate(q, rig.joints[j].position));
                let d = multiply([t[0], t[1], t[2], 0.0], q);
                let r = reference.get_or_insert(q);
                let sign = if q.iter().zip(r.iter()).map(|(a,b)| a*b).sum::<f64>() < 0.0 { -1.0 } else { 1.0 };
                for k in 0..4 {
                    real[k] += sign * weight * q[k];
                    dual[k] += 0.5 * sign * weight * d[k];
                }
            }
            let n = real.iter().map(|v| v*v).sum::<f64>().sqrt();
            if n <= 1e-12 || !n.is_finite() { return Err("degenerate dual quaternion"); }
            real = real.map(|v| v/n);
            dual = dual.map(|v| v/n);
            let dot = real.iter().zip(dual.iter()).map(|(a,b)| a*b).sum::<f64>();
            for k in 0..4 { dual[k] -= dot * real[k]; }
            let t = multiply(dual, [-real[0],-real[1],-real[2],real[3]]);
            *vertex = add(rotate(real, rest), [2.0*t[0],2.0*t[1],2.0*t[2]]);
        }
        Ok(result)
    }
}

pub fn nearest_four_weights(
    rig: &Rig,
    positions: &[[f64; 3]],
) -> Result<Vec<VertexWeights>, &'static str> {
    rig.validate()?;
    let regions: Vec<_> = positions.iter().map(|&v| anatomical_region(rig,v)).collect();
    regional_weights(rig, positions, &regions)
}

#[derive(Clone, Copy, Debug, Eq, PartialEq)]
pub enum BindingRegion { Unrestricted, Torso, ArmLeft, ArmRight, LegLeft, LegRight }

fn anatomical_region(rig: &Rig, v: [f64;3]) -> BindingRegion {
    use BindingRegion::*;
    let (Some(hip),Some(shoulder),Some(pelvis)) = (rig.joint_index("hip_L"),rig.joint_index("shoulder_L"),rig.joint_index("pelvis")) else { return Unrestricted; };
    let hip = rig.joints[hip].position;
    let shoulder = rig.joints[shoulder].position;
    let pelvis = rig.joints[pelvis].position;
    if v[1] < (hip[1]+pelvis[1])*0.5 {
        if v[0] >= pelvis[0] { LegLeft } else { LegRight }
    } else if (v[0]-pelvis[0]).abs() > (shoulder[0]-pelvis[0]).abs()*0.8 && v[1] >= pelvis[1]+0.55*(shoulder[1]-pelvis[1]) && v[1] <= shoulder[1]+0.25*(shoulder[1]-pelvis[1]) {
        if v[0] >= pelvis[0] { ArmLeft } else { ArmRight }
    } else { Torso }
}

fn region_allows(rig: &Rig, mut index: usize, region: BindingRegion) -> bool {
    use BindingRegion::*;
    if region == Unrestricted { return true; }
    let mut limb = Torso;
    loop {
        let j = &rig.joints[index];
        match j.name {
            "hip_L" => { limb=LegLeft; break; },
            "hip_R" => { limb=LegRight; break; },
            "clavicle_L" => { limb=ArmLeft; break; },
            "clavicle_R" => { limb=ArmRight; break; },
            _ => {}
        }
        match j.parent { Some(p) if p < index => index=p, _=>break }
    }
    limb == region || limb == Torso
}

pub fn rigid_weights(rig: &Rig, joint: usize, count: usize) -> Result<Vec<VertexWeights>, &'static str> {
    rig.validate()?;
    if joint >= rig.joints.len() { return Err("joint index outside rig"); }
    Ok(vec![VertexWeights { joints: [joint as u16,0,0,0], weights: [1.,0.,0.,0.] }; count])
}

pub fn regional_weights(rig: &Rig, positions: &[[f64; 3]], regions: &[BindingRegion]) -> Result<Vec<VertexWeights>, &'static str> {
    rig.validate()?;
    if positions.len()!=regions.len() { return Err("one region required per vertex"); }
    let mut result = Vec::with_capacity(positions.len());
    for (&vertex, &region) in positions.iter().zip(regions) {
        if vertex.iter().any(|v| !v.is_finite()) {
            return Err("non-finite vertex position");
        }
        let mut closest = [(f64::INFINITY, 0usize); 4];
        for (index, joint) in rig.joints.iter().enumerate() {
            if !region_allows(rig, index, region) { continue; }
            let diff = subtract(vertex, joint.position);
            let d2 = diff.iter().map(|v| v * v).sum::<f64>();
            for slot in 0..4 {
                if d2 < closest[slot].0 {
                    for following in (slot + 1..4).rev() {
                        closest[following] = closest[following - 1];
                    }
                    closest[slot] = (d2, index);
                    break;
                }
            }
        }
        let mut weights = [0.0; 4];
        let mut joints = [0u16; 4];
        if closest[0].0 <= 1e-20 {
            weights[0] = 1.0;
            joints[0] = closest[0].1 as u16;
        } else {
            let mut sum = 0.0;
            for (slot, (d2, index)) in closest.iter().enumerate() {
                if d2.is_finite() {
                    weights[slot] = 1.0 / d2.max(1e-20);
                    joints[slot] = *index as u16;
                    sum += weights[slot];
                }
            }
            if !sum.is_finite() || sum <= 0.0 { return Err("no finite binding candidates"); }
            for weight in &mut weights {
                *weight /= sum;
            }
        }
        result.push(VertexWeights { joints, weights });
    }
    Ok(result)
}
