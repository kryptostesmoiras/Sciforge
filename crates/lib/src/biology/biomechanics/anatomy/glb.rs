use super::animation::AnimationClip;
use super::rig::Rig;
use super::skinning::SkinnedMesh;
use std::fmt::Write as _;
use std::path::Path;

struct BinaryDocument {
    bytes: Vec<u8>,
    views: Vec<String>,
    accessors: Vec<String>,
}

impl BinaryDocument {
    fn new() -> Self {
        Self { bytes: Vec::new(), views: Vec::new(), accessors: Vec::new() }
    }

    fn accessor(
        &mut self,
        contents: &[u8],
        component: u32,
        value_type: &str,
        count: usize,
        target: Option<u32>,
        limits: Option<([f64; 3], [f64; 3])>,
    ) -> usize {
        while !self.bytes.len().is_multiple_of(4) {
            self.bytes.push(0);
        }
        let offset = self.bytes.len();
        self.bytes.extend_from_slice(contents);
        let view = self.views.len();
        let target_json = target.map_or(String::new(), |v| format!(",\"target\":{v}"));
        self.views.push(format!(
            "{{\"buffer\":0,\"byteOffset\":{offset},\"byteLength\":{}{} }}",
            contents.len(), target_json
        ));
        let limits_json = if let Some((min, max)) = limits {
            format!(
                ",\"min\":[{},{},{}],\"max\":[{},{},{}]",
                min[0], min[1], min[2], max[0], max[1], max[2]
            )
        } else {
            String::new()
        };
        let index = self.accessors.len();
        self.accessors.push(format!(
            "{{\"bufferView\":{view},\"componentType\":{component},\"count\":{count},\"type\":\"{value_type}\"{limits_json}}}"
        ));
        index
    }
}

fn strings(items: &[String]) -> String {
    format!("[{}]", items.join(","))
}

fn json_string(input: &str) -> String {
    let mut out = String::from("\"");
    for character in input.chars() {
        match character {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if c < ' ' => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
    out
}

fn f32_values(values: impl IntoIterator<Item = f64>) -> Result<Vec<u8>, &'static str> {
    let mut bytes = Vec::new();
    for value in values {
        let v = value as f32;
        if !v.is_finite() {
            return Err("unrepresentable float32 value in glTF");
        }
        bytes.extend_from_slice(&v.to_le_bytes());
    }
    Ok(bytes)
}

pub fn encode_glb(
    rig: &Rig,
    meshes: &[SkinnedMesh],
    clips: &[AnimationClip],
) -> Result<Vec<u8>, &'static str> {
    rig.validate()?;
    if meshes.is_empty() {
        return Err("at least one mesh required");
    }
    let mut binary = BinaryDocument::new();
    let mut mesh_entries = Vec::new();
    for mesh in meshes {
        mesh.validate(rig)?;
        if mesh.mesh.positions.is_empty() {
            return Err("empty mesh");
        }
        let mut min = [f64::INFINITY; 3];
        let mut max = [f64::NEG_INFINITY; 3];
        for point in &mesh.mesh.positions {
            for axis in 0..3 {
                min[axis] = min[axis].min(point[axis]);
                max[axis] = max[axis].max(point[axis]);
            }
        }
        let position_bytes = f32_values(mesh.mesh.positions.iter().flat_map(|point| point.iter().copied()))?;
        let pos = binary.accessor(
            &position_bytes, 5126, "VEC3", mesh.mesh.positions.len(), Some(34962),
            Some((min, max)),
        );
        let joints = mesh.influences.iter().flat_map(|influence| influence.joints)
            .flat_map(u16::to_le_bytes).collect::<Vec<_>>();
        let joints_accessor = binary.accessor(
            &joints, 5123, "VEC4", mesh.mesh.positions.len(), Some(34962), None
        );
        let weight_bytes = f32_values(
            mesh.influences.iter().flat_map(|influence| influence.weights)
        )?;
        let weights_accessor = binary.accessor(
            &weight_bytes, 5126, "VEC4", mesh.mesh.positions.len(), Some(34962), None
        );
        let indices = mesh.mesh.indices.iter().flat_map(|index| index.to_le_bytes())
            .collect::<Vec<_>>();
        let index_accessor = binary.accessor(
            &indices, 5125, "SCALAR", mesh.mesh.indices.len(), Some(34963), None
        );
        mesh_entries.push(format!(
            "{{\"name\":{},\"primitives\":[{{\"attributes\":{{\"POSITION\":{pos},\"JOINTS_0\":{joints_accessor},\"WEIGHTS_0\":{weights_accessor}}},\"indices\":{index_accessor},\"mode\":4}}]}}",
            json_string(&mesh.mesh.name)
        ));
    }
    let mut inverse_bind = Vec::new();
    for joint in &rig.joints {
        let matrix = [
            1.0, 0.0, 0.0, 0.0,
            0.0, 1.0, 0.0, 0.0,
            0.0, 0.0, 1.0, 0.0,
            -joint.position[0], -joint.position[1], -joint.position[2], 1.0,
        ];
        inverse_bind.extend(f32_values(matrix)?);
    }
    let inverse_bind_accessor = binary.accessor(
        &inverse_bind, 5126, "MAT4", rig.joints.len(), None, None
    );
    let mut nodes = Vec::new();
    for (index, joint) in rig.joints.iter().enumerate() {
        let position = if let Some(parent) = joint.parent {
            [
                joint.position[0] - rig.joints[parent].position[0],
                joint.position[1] - rig.joints[parent].position[1],
                joint.position[2] - rig.joints[parent].position[2],
            ]
        } else {
            joint.position
        };
        let children = rig.joints.iter().enumerate()
            .filter_map(|(child, item)| (item.parent == Some(index)).then_some(child.to_string()))
            .collect::<Vec<_>>();
        let child_json = if children.is_empty() {
            String::new()
        } else {
            format!(",\"children\":[{}]", children.join(","))
        };
        nodes.push(format!(
            "{{\"name\":{},\"translation\":[{},{},{}]{} }}",
            json_string(joint.name), position[0], position[1], position[2], child_json
        ));
    }
    for (i, mesh) in meshes.iter().enumerate() {
        nodes.push(format!(
            "{{\"name\":{},\"mesh\":{i},\"skin\":0}}",
            json_string(&mesh.mesh.name)
        ));
    }
    let mut animation_entries = Vec::new();
    for clip in clips {
        if clip.duration <= 0.0 || !clip.duration.is_finite() {
            return Err("invalid animation duration");
        }
        let mut samplers = Vec::new();
        let mut channels = Vec::new();
        let mut targets = std::collections::BTreeSet::new();
        let mut sample_times = vec![0.0, clip.duration];
        for track in &clip.tracks {
            if track.joint >= rig.joints.len() || track.keys.is_empty()
                || track.axis.iter().any(|v| !v.is_finite())
                || track.axis.iter().map(|v| v*v).sum::<f64>() <= f64::EPSILON
                || track.keys.iter().any(|k| !k.time.is_finite() || k.time<0.0 || k.time>clip.duration || !k.angle_degrees.is_finite())
                || track.keys.windows(2).any(|p| p[0].time>=p[1].time) {
                return Err("invalid animation track");
            }
            targets.insert(track.joint);
            sample_times.extend(track.keys.iter().map(|k| k.time));
        }
        if targets.is_empty() { continue; }
        let count = (clip.duration*60.0).ceil().clamp(1.0,36000.0) as usize;
        sample_times.extend((1..count).map(|i| clip.duration*i as f64/count as f64));
        sample_times.sort_by(f64::total_cmp);
        sample_times.dedup_by(|a,b| (*a as f32)==(*b as f32));
        let times = f32_values(sample_times.iter().copied())?;
        let times_accessor = binary.accessor(&times,5126,"SCALAR",sample_times.len(),None,None);
        let poses: Vec<_> = sample_times.iter().map(|&t| clip.sample_at(rig,t,false)).collect();
        for joint in targets {
            let mut values = Vec::with_capacity(poses.len()*4);
            let mut previous: Option<[f64;4]> = None;
            for pose in &poses {
                let mut q = pose.local_rotations[joint];
                if previous.is_some_and(|p| p.iter().zip(q.iter()).map(|(a,b)| a*b).sum::<f64>()<0.0) {
                    q=q.map(|v|-v);
                }
                values.extend(q);
                previous=Some(q);
            }
            let rotations=f32_values(values)?;
            let rotations_accessor=binary.accessor(&rotations,5126,"VEC4",poses.len(),None,None);
            let sampler_index=samplers.len();
            samplers.push(format!("{{\"input\":{times_accessor},\"output\":{rotations_accessor},\"interpolation\":\"LINEAR\"}}"));
            channels.push(format!("{{\"sampler\":{sampler_index},\"target\":{{\"node\":{joint},\"path\":\"rotation\"}}}}"));
        }
        animation_entries.push(format!(
            "{{\"name\":{},\"samplers\":{},\"channels\":{}}}",
            json_string(clip.name), strings(&samplers), strings(&channels)
        ));
    }
    let mut scene_nodes = vec!["0".to_string()];
    scene_nodes.extend((rig.joints.len()..nodes.len()).map(|index| index.to_string()));
    while !binary.bytes.len().is_multiple_of(4) {
        binary.bytes.push(0);
    }
    let json = format!(
        "{{\"asset\":{{\"version\":\"2.0\",\"generator\":\"SciForge anatomy\"}},\"scene\":0,\"scenes\":[{{\"nodes\":[{}]}}],\"nodes\":{},\"meshes\":{},\"skins\":[{{\"name\":\"humanoid\",\"joints\":[{}],\"skeleton\":0,\"inverseBindMatrices\":{inverse_bind_accessor}}}],\"animations\":{},\"buffers\":[{{\"byteLength\":{}}}],\"bufferViews\":{},\"accessors\":{}}}",
        scene_nodes.join(","),
        strings(&nodes), strings(&mesh_entries),
        (0..rig.joints.len()).map(|v| v.to_string()).collect::<Vec<_>>().join(","),
        strings(&animation_entries), binary.bytes.len(),
        strings(&binary.views), strings(&binary.accessors)
    );
    let mut json_bytes = json.into_bytes();
    while !json_bytes.len().is_multiple_of(4) {
        json_bytes.push(b' ');
    }
    let length = 12usize + 8 + json_bytes.len() + 8 + binary.bytes.len();
    let total = u32::try_from(length).map_err(|_| "GLB exceeds 4 GiB")?;
    let json_length = u32::try_from(json_bytes.len()).map_err(|_| "JSON exceeds 4 GiB")?;
    let binary_length = u32::try_from(binary.bytes.len()).map_err(|_| "binary exceeds 4 GiB")?;
    let mut result = Vec::with_capacity(length);
    result.extend_from_slice(b"glTF");
    result.extend_from_slice(&2u32.to_le_bytes());
    result.extend_from_slice(&total.to_le_bytes());
    result.extend_from_slice(&json_length.to_le_bytes());
    result.extend_from_slice(b"JSON");
    result.extend_from_slice(&json_bytes);
    result.extend_from_slice(&binary_length.to_le_bytes());
    result.extend_from_slice(b"BIN\0");
    result.extend_from_slice(&binary.bytes);
    Ok(result)
}

pub fn write_glb(
    path: impl AsRef<Path>,
    rig: &Rig,
    meshes: &[SkinnedMesh],
    clips: &[AnimationClip],
) -> Result<(), Box<dyn std::error::Error>> {
    let bytes = encode_glb(rig, meshes, clips)?;
    std::fs::write(path, bytes)?;
    Ok(())
}
