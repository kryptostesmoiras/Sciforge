use super::animation::Pose;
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

fn multiply(q: [f64; 4], p: [f64; 4]) -> [f64; 4] {
    [
        q[3] * p[0] + q[0] * p[3] + q[1] * p[2] - q[2] * p[1],
        q[3] * p[1] - q[0] * p[2] + q[1] * p[3] + q[2] * p[0],
        q[3] * p[2] + q[0] * p[1] - q[1] * p[0] + q[2] * p[3],
        q[3] * p[3] - q[0] * p[0] - q[1] * p[1] - q[2] * p[2],
    ]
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
            for (&joint, &weight) in influence.joints.iter().zip(influence.weights.iter()) {
                if weight > 0.0 && joint as usize >= rig.joints.len() {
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
        let mut global_rotation = vec![[0.0, 0.0, 0.0, 1.0]; rig.joints.len()];
        let mut global_position = vec![[0.0; 3]; rig.joints.len()];
        for (i, joint) in rig.joints.iter().enumerate() {
            let q = pose.local_rotations[i];
            if q.iter().any(|v| !v.is_finite()) {
                return Err("non-finite rotation");
            }
            if let Some(parent) = joint.parent {
                global_rotation[i] = multiply(global_rotation[parent], q);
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
            let mut posed = [0.0; 3];
            for (&joint, &weight) in self.influences[i]
                .joints
                .iter()
                .zip(self.influences[i].weights.iter())
            {
                if weight == 0.0 { continue; }
                let j = joint as usize;
                let transformed = add(
                    global_position[j],
                    rotate(global_rotation[j], subtract(rest, rig.joints[j].position)),
                );
                for k in 0..3 {
                    posed[k] += weight * transformed[k];
                }
            }
            *vertex = posed;
        }
        Ok(result)
    }
}

pub fn nearest_four_weights(
    rig: &Rig,
    positions: &[[f64; 3]],
) -> Result<Vec<VertexWeights>, &'static str> {
    rig.validate()?;
    let mut result = Vec::with_capacity(positions.len());
    for &vertex in positions {
        if vertex.iter().any(|v| !v.is_finite()) {
            return Err("non-finite vertex position");
        }
        let mut closest = [(f64::INFINITY, 0usize); 4];
        for (index, joint) in rig.joints.iter().enumerate() {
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
            for weight in &mut weights {
                *weight /= sum;
            }
        }
        result.push(VertexWeights { joints, weights });
    }
    Ok(result)
}
