
use super::rig::Rig;

pub(crate) fn normalize(q: [f64; 4]) -> Option<[f64; 4]> {
    let scale = q.iter().fold(0.0_f64, |a, b| a.max(b.abs()));
    if !q.iter().all(|v| v.is_finite()) || scale <= 0.0 { return None; }
    let p = q.map(|v| v / scale);
    let n = p.iter().map(|v| v * v).sum::<f64>().sqrt();
    Some(p.map(|v| v / n))
}

pub(crate) fn multiply(q: [f64; 4], p: [f64; 4]) -> [f64; 4] {
    [
        q[3]*p[0] + q[0]*p[3] + q[1]*p[2] - q[2]*p[1],
        q[3]*p[1] - q[0]*p[2] + q[1]*p[3] + q[2]*p[0],
        q[3]*p[2] + q[0]*p[1] - q[1]*p[0] + q[2]*p[3],
        q[3]*p[3] - q[0]*p[0] - q[1]*p[1] - q[2]*p[2],
    ]
}

#[derive(Clone, Copy, Debug)]
pub struct JointLimits {
    pub min_degrees: [f64; 3],
    pub max_degrees: [f64; 3],
}

pub fn limits(name: &str) -> Option<JointLimits> {
    let left = name.ends_with("_L");
    let (min, max) = if name.starts_with("knee_") {
        ([0., 0., 0.], [145., 0., 0.])
    } else if name.starts_with("elbow_") {
        if left { ([0., -150., 0.], [0., 0., 0.]) } else { ([0., 0., 0.], [0., 150., 0.]) }
    } else if name.starts_with("hip_") {
        ([-120., -45., -45.], [30., 45., 45.])
    } else if name.starts_with("shoulder_") {
        ([-90., -90., -175.], [90., 90., 175.])
    } else if name.starts_with("clavicle_") {
        ([-15., -25., -30.], [15., 25., 30.])
    } else if name.starts_with("ankle_") {
        ([-50., -10., -20.], [25., 10., 20.])
    } else if name.starts_with("foot_") {
        ([-30., -10., -15.], [45., 10., 15.])
    } else if name.starts_with("wrist_") {
        ([-80., -35., -80.], [80., 35., 80.])
    } else if name.starts_with("finger_") {
        if left { ([0., -100., 0.], [0., 10., 0.]) } else { ([0., -10., 0.], [0., 100., 0.]) }
    } else if name.starts_with("toe_") {
        ([-50., -10., -10.], [70., 10., 10.])
    } else if name.starts_with("spine_") || name == "chest" {
        ([-25., -20., -20.], [25., 20., 20.])
    } else if name == "neck" || name == "head" {
        ([-45., -65., -35.], [45., 65., 35.])
    } else if name == "jaw" {
        ([-5., -5., -5.], [35., 5., 5.])
    } else if name == "head_top" || name.starts_with("hand_") {
        ([0.; 3], [0.; 3])
    } else { return None; };
    Some(JointLimits { min_degrees: min, max_degrees: max })
}

pub fn constrain_rotation(name: &str, q: [f64; 4]) -> Result<[f64; 4], &'static str> {
    let q = normalize(q).ok_or("invalid quaternion")?;
    let Some(limit) = limits(name) else { return Ok(q); };
    let [x,y,z,w] = q;
    if name.starts_with("knee_") {
        let a = (2.0 * x.atan2(w)).to_degrees();
        let a = ((a + 180.0).rem_euclid(360.0) - 180.0).clamp(0.0,145.0).to_radians() * 0.5;
        return Ok([a.sin(), 0., 0., a.cos()]);
    }
    if name.starts_with("elbow_") || name.starts_with("finger_") {
        let a = (2.0 * y.atan2(w)).to_degrees();
        let a = ((a + 180.0).rem_euclid(360.0) - 180.0).clamp(limit.min_degrees[1],limit.max_degrees[1]).to_radians() * 0.5;
        return Ok([0., a.sin(), 0., a.cos()]);
    }
    let angles = [
        (2.0*(w*x+y*z)).atan2(1.0-2.0*(x*x+y*y)),
        (2.0*(w*y-z*x)).clamp(-1.0,1.0).asin(),
        (2.0*(w*z+x*y)).atan2(1.0-2.0*(y*y+z*z)),
    ];
    let a: [f64; 3] = std::array::from_fn(|i| angles[i].to_degrees().clamp(limit.min_degrees[i],limit.max_degrees[i]).to_radians()*0.5);
    let (sx,cx)=a[0].sin_cos();
    let (sy,cy)=a[1].sin_cos();
    let (sz,cz)=a[2].sin_cos();
    Ok(multiply([0.,0.,sz,cz],multiply([0.,sy,0.,cy],[sx,0.,0.,cx])))
}

pub fn constrain_pose(rig: &Rig, rotations: &mut [[f64;4]]) -> Result<(), &'static str> {
    rig.validate()?;
    if rotations.len() != rig.joints.len() { return Err("pose joint count mismatch"); }
    for (joint, q) in rig.joints.iter().zip(rotations) { *q = constrain_rotation(joint.name,*q)?; }
    Ok(())
}

#[derive(Clone, Copy, Debug)]
pub struct HingeState {
    pub angle_rad: f64,
    pub velocity_rad_s: f64,
}

pub fn advance_hinge(
    name: &str,
    state: HingeState,
    muscle_torque_nm: f64,
    external_torque_nm: f64,
    inertia_kg_m2: f64,
    damping_nm_s: f64,
    dt_s: f64,
) -> Result<(HingeState, [f64;4]), &'static str> {
    let limit=limits(name).ok_or("unknown anatomical joint")?;
    let axis=if name.starts_with("knee_") { 0 } else if name.starts_with("elbow_") || name.starts_with("finger_") { 1 } else { return Err("joint is not a supported hinge"); };
    if [state.angle_rad,state.velocity_rad_s,muscle_torque_nm,external_torque_nm,inertia_kg_m2,damping_nm_s,dt_s].iter().any(|v|!v.is_finite()) || inertia_kg_m2<=0. || damping_nm_s<0. || dt_s<=0. || dt_s>0.02 { return Err("invalid hinge integration parameters"); }
    let low=limit.min_degrees[axis].to_radians();
    let high=limit.max_degrees[axis].to_radians();
    let mut velocity=(state.velocity_rad_s+dt_s*(muscle_torque_nm+external_torque_nm)/inertia_kg_m2)/(1.0+dt_s*damping_nm_s/inertia_kg_m2);
    let angle=(state.angle_rad.clamp(low,high)+dt_s*velocity).clamp(low,high);
    if !velocity.is_finite() || !angle.is_finite() { return Err("non-finite hinge integration"); }
    if (angle<=low && velocity<0.) || (angle>=high && velocity>0.) { velocity=0.; }
    let mut q=[0.,0.,0.,(angle*0.5).cos()];
    q[axis]=(angle*0.5).sin();
    Ok((HingeState{angle_rad:angle,velocity_rad_s:velocity},q))
}
