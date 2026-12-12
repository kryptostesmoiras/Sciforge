
use super::animation::Pose;
use super::rig::{AnatomicalLayer, AnatomyMesh, Rig};
use super::skinning::SkinnedMesh;
use super::super::muscle::HillMuscle;
use std::collections::BTreeMap;

type V = [f64;3];
fn add(a:V,b:V)->V { std::array::from_fn(|i|a[i]+b[i]) }
fn sub(a:V,b:V)->V { std::array::from_fn(|i|a[i]-b[i]) }
fn mul(a:V,s:f64)->V { a.map(|v|v*s) }
fn dot(a:V,b:V)->f64 { a.iter().zip(b).map(|(x,y)|x*y).sum() }
fn cross(a:V,b:V)->V { [a[1]*b[2]-a[2]*b[1],a[2]*b[0]-a[0]*b[2],a[0]*b[1]-a[1]*b[0]] }
fn norm(a:V)->f64 { dot(a,a).sqrt() }

fn triangle_indices(mesh:&AnatomyMesh)->impl Iterator<Item=[usize;3]>+'_ {
    mesh.indices.chunks_exact(3).map(|t|[t[0] as usize,t[1] as usize,t[2] as usize])
}

fn validate_closed(mesh:&AnatomyMesh)->Result<(), &'static str> {
    if mesh.indices.is_empty() || mesh.indices.len()%3!=0 || mesh.indices.iter().any(|&i|i as usize>=mesh.positions.len()) || mesh.positions.iter().flatten().any(|v|!v.is_finite()) { return Err("invalid triangle mesh"); }
    let mut edges=BTreeMap::new();
    for [a,b,c] in triangle_indices(mesh) {
        if a==b || b==c || c==a || norm(cross(sub(mesh.positions[b],mesh.positions[a]),sub(mesh.positions[c],mesh.positions[a])))<=1e-18 { return Err("degenerate triangle"); }
        for (u,v) in [(a,b),(b,c),(c,a)] {
            let entry=edges.entry((u.min(v),u.max(v))).or_insert((0usize,0i32));
            entry.0+=1;
            entry.1+=if u<v {1} else {-1};
        }
    }
    if edges.values().any(|&(n,s)|n!=2 || s!=0) { return Err("closed consistently oriented mesh required"); }
    Ok(())
}

pub fn signed_volume(mesh:&AnatomyMesh)->Result<f64,&'static str> {
    validate_closed(mesh)?;
    Ok(volume(mesh))
}

fn volume(mesh:&AnatomyMesh)->f64 {
    let origin=mesh.positions[0];
    triangle_indices(mesh).map(|[a,b,c]|dot(sub(mesh.positions[a],origin),cross(sub(mesh.positions[b],origin),sub(mesh.positions[c],origin)))/6.0).sum()
}

fn project_volume(mesh:&mut AnatomyMesh,target:f64,relaxation:f64) {
    let current=volume(mesh);
    let origin=mesh.positions[0];
    let mut gradients=vec![[0.;3];mesh.positions.len()];
    for [a,b,c] in triangle_indices(mesh) {
        let [p,q,r]=[a,b,c].map(|i|sub(mesh.positions[i],origin));
        for (i,g) in [(a,cross(q,r)),(b,cross(r,p)),(c,cross(p,q))] { gradients[i]=add(gradients[i],mul(g,1.0/6.0)); }
    }
    let denominator: f64=gradients.iter().map(|&g|dot(g,g)).sum();
    if denominator>1e-30 && current.is_finite() {
        let factor=relaxation*(target-current)/denominator;
        for (p,g) in mesh.positions.iter_mut().zip(gradients) { *p=add(*p,mul(g,factor)); }
    }
}

fn closest_segment(p:V,a:V,b:V)->V {
    let d=sub(b,a);
    let den=dot(d,d);
    if den<=1e-30 { a } else { add(a,mul(d,(dot(sub(p,a),d)/den).clamp(0.,1.))) }
}

fn closest_triangle(p:V,a:V,b:V,c:V)->V {
    let ab=sub(b,a); let ac=sub(c,a);
    let n=cross(ab,ac); let den=dot(n,n);
    if den>1e-30 {
        let q=sub(p,mul(n,dot(sub(p,a),n)/den));
        let u=dot(cross(sub(b,a),sub(q,a)),n);
        let v=dot(cross(sub(c,b),sub(q,b)),n);
        let w=dot(cross(sub(a,c),sub(q,c)),n);
        if u>=0. && v>=0. && w>=0. { return q; }
    }
    [closest_segment(p,a,b),closest_segment(p,b,c),closest_segment(p,c,a)].into_iter().min_by(|a,b|dot(sub(p,*a),sub(p,*a)).total_cmp(&dot(sub(p,*b),sub(p,*b)))).unwrap_or(a)
}

fn surface_query(p:V, mesh:&AnatomyMesh, orientation:f64)->(f64,V,V) {
    let mut nearest=[0.;3]; let mut normal=[0.;3]; let mut d2=f64::INFINITY; let mut winding=0.;
    for [a,b,c] in triangle_indices(mesh) {
        let [a,b,c]=[a,b,c].map(|i|mesh.positions[i]);
        let q=closest_triangle(p,a,b,c);
        let d=dot(sub(p,q),sub(p,q));
        if d<d2 {
            d2=d; nearest=q;
            let n=cross(sub(b,a),sub(c,a)); let l=norm(n);
            if l>1e-15 { normal=mul(n,orientation/l); }
        }
        let [a,b,c]=[a,b,c].map(|v|sub(v,p));
        let den=norm(a)*norm(b)*norm(c)+dot(a,b)*norm(c)+dot(b,c)*norm(a)+dot(c,a)*norm(b);
        winding+=2.0*dot(a,cross(b,c)).atan2(den);
    }
    let distance=d2.sqrt();
    let signed=if distance<=1e-12 { 0.0 } else if winding.abs()>2.0*std::f64::consts::PI { -distance } else { distance };
    let direction=if distance>1e-12 { mul(sub(p,nearest),signed.signum()/distance) } else { normal };
    (signed,nearest,direction)
}

#[derive(Clone,Copy,Debug)]
pub enum ContactSide { Outside, Inside }
#[derive(Clone,Copy,Debug)]
pub struct TissueContact {
    pub moving: usize,
    pub collider: usize,
    pub side: ContactSide,
    pub clearance_m: f64,
}
#[derive(Clone,Copy,Debug)]
pub struct VolumeConstraint {
    pub mesh: usize,
    pub relaxation: f64,
}
#[derive(Clone,Debug)]
pub struct TissueReport {
    pub meshes: Vec<AnatomyMesh>,
    pub max_relative_volume_error: f64,
    pub max_vertex_contact_error_m: f64,
}

fn violation(distance:f64,c:TissueContact)->f64 {
    match c.side { ContactSide::Outside=>(c.clearance_m-distance).max(0.), ContactSide::Inside=>(c.clearance_m+distance).max(0.) }
}

pub fn deform_layers(rig:&Rig, pose:&Pose, layers:&[SkinnedMesh], volumes:&[VolumeConstraint], contacts:&[TissueContact], iterations:usize)->Result<TissueReport,&'static str> {
    if iterations==0 || iterations>256 { return Err("invalid solver iterations"); }
    let mut meshes=layers.iter().map(|m|m.deform(rig,pose)).collect::<Result<Vec<_>,_>>()?;
    let mut targets=Vec::new();
    for c in volumes {
        let m=layers.get(c.mesh).ok_or("volume mesh out of range")?;
        if m.mesh.layer==AnatomicalLayer::Bones || !c.relaxation.is_finite() || c.relaxation<=0. || c.relaxation>1. { return Err("invalid volume constraint"); }
        let target=signed_volume(&m.mesh)?;
        if !target.is_finite() || target.abs()<=1e-18 { return Err("zero rest volume"); }
        targets.push((c.mesh,target,c.relaxation));
    }
    let mut orientations=Vec::new();
    for &c in contacts {
        if c.moving==c.collider || c.moving>=meshes.len() || c.collider>=meshes.len() || meshes[c.moving].layer==AnatomicalLayer::Bones || !c.clearance_m.is_finite() || c.clearance_m<0. { return Err("invalid tissue contact"); }
        let v=signed_volume(&layers[c.collider].mesh)?;
        if !v.is_finite() || v.abs()<=1e-18 { return Err("zero collider volume"); }
        orientations.push(v.signum());
    }
    for _ in 0..iterations {
        for &(i,target,relaxation) in &targets { project_volume(&mut meshes[i],target,relaxation); }
        for (&c,&orientation) in contacts.iter().zip(&orientations) {
            let (moving,collider)=if c.moving<c.collider { let (a,b)=meshes.split_at_mut(c.collider); (&mut a[c.moving],&b[0]) } else { let (a,b)=meshes.split_at_mut(c.moving); (&mut b[0],&a[c.collider]) };
            for p in &mut moving.positions {
                let (d,q,n)=surface_query(*p,collider,orientation);
                if violation(d,c)>0. {
                    let s=match c.side {ContactSide::Outside=>1.,ContactSide::Inside=>-1.};
                    *p=add(q,mul(n,s*c.clearance_m));
                }
            }
        }
    }
    if meshes.iter().flat_map(|m|m.positions.iter().flatten()).any(|x|!x.is_finite()) { return Err("non-finite tissue solution"); }
    let mut max_relative_volume_error=0.0_f64;
    for &(i,target,_) in &targets { max_relative_volume_error=max_relative_volume_error.max(((volume(&meshes[i])-target)/target).abs()); }
    let mut max_vertex_contact_error_m=0.0_f64;
    for (&c,&orientation) in contacts.iter().zip(&orientations) {
        for &p in &meshes[c.moving].positions {
            let (d,_,_)=surface_query(p,&meshes[c.collider],orientation);
            max_vertex_contact_error_m=max_vertex_contact_error_m.max(violation(d,c));
        }
    }
    Ok(TissueReport { meshes,max_relative_volume_error,max_vertex_contact_error_m })
}

pub fn muscle_force_and_radius_scale(muscle:&HillMuscle,length_m:f64,velocity_m_s:f64)->Result<(f64,f64),&'static str> {
    if !length_m.is_finite() || length_m<=0. || !velocity_m_s.is_finite() || !muscle.l_opt.is_finite() || muscle.l_opt<=0. || !muscle.f_max.is_finite() || muscle.f_max<=0. || !muscle.v_max.is_finite() || muscle.v_max<=0. || !muscle.activation.is_finite() || !(0.0..=1.0).contains(&muscle.activation) { return Err("invalid muscle parameters"); }
    let force=muscle.total_force(length_m,velocity_m_s);
    let scale=(muscle.l_opt/length_m).sqrt();
    if !force.is_finite() || !scale.is_finite() { return Err("invalid muscle result"); }
    Ok((force.max(0.),scale))
}

pub fn muscle_joint_torque(muscle:&HillMuscle,length_m:f64,velocity_m_s:f64,moment_arm_m:f64)->Result<f64,&'static str> {
    if !moment_arm_m.is_finite() { return Err("invalid moment arm"); }
    let (force,_)=muscle_force_and_radius_scale(muscle,length_m,velocity_m_s)?;
    let torque=super::super::muscle::joint_torque(force,moment_arm_m);
    if !torque.is_finite() { return Err("non-finite muscle torque"); }
    Ok(torque)
}
