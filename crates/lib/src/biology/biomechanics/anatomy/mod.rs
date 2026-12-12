pub mod animation;
pub mod rig;
pub mod skinning;
pub mod glb;
pub mod constraints;
pub mod tissues;

#[cfg(test)]
mod tests {
    use super::{animation, constraints, rig, skinning, tissues};

    fn identity(rig: &rig::Rig) -> animation::Pose {
        animation::Pose { local_rotations: vec![[0.,0.,0.,1.];rig.joints.len()] }
    }

    fn tetra(layer:rig::AnatomicalLayer, vertices:Vec<[f64;3]>) -> rig::AnatomyMesh {
        rig::AnatomyMesh { name:String::from("tetra"),layer,positions:vertices,indices:vec![0,2,1,0,1,3,0,3,2,1,2,3] }
    }

    #[test]
    fn regional_weights_exclude_opposite_leg() {
        let r=rig::standard_humanoid();
        assert_eq!(r.joints.len(),82);
        r.validate().unwrap();
        let w=skinning::nearest_four_weights(&r,&[[0.04,-0.46,0.0],[-0.04,-0.46,0.0]]).unwrap();
        for (i,weights) in w.iter().enumerate() {
            assert!((weights.weights.iter().sum::<f64>()-1.).abs()<1e-12);
            let opposite=if i==0 {"_R"} else {"_L"};
            assert!(weights.joints.iter().zip(weights.weights).all(|(&j,x)|x==0. || !r.joints[j as usize].name.ends_with(opposite)));
        }
    }

    #[test]
    fn hinge_constraints_and_dynamics() {
        let q=constraints::constrain_rotation("knee_L",[-0.5,0.,0.,0.8660254037844386]).unwrap();
        assert!(q[0].abs()<1e-12);
        let q=constraints::constrain_rotation("knee_L",[(85.0_f64.to_radians()).sin(),0.,0.,(85.0_f64.to_radians()).cos()]).unwrap();
        assert!((2.0*q[0].atan2(q[3]).to_degrees()-145.).abs()<1e-10);
        let state=constraints::HingeState{angle_rad:0.,velocity_rad_s:0.};
        let (s,_)=constraints::advance_hinge("knee_L",state,-10.,0.,1.,0.,0.01).unwrap();
        assert_eq!(s.angle_rad,0.);
        assert_eq!(s.velocity_rad_s,0.);
    }

    #[test]
    fn dual_quaternion_avoids_blend_collapse() {
        let r=rig::Rig { joints:vec![rig::Joint{name:"root",parent:None,position:[0.;3]},rig::Joint{name:"child",parent:Some(0),position:[0.;3]}] };
        let m=skinning::SkinnedMesh {
            mesh:rig::AnatomyMesh {name:"point".into(),layer:rig::AnatomicalLayer::Skin,positions:vec![[1.,0.,0.]],indices:vec![]},
            influences:vec![skinning::VertexWeights{joints:[0,1,0,0],weights:[0.5,0.5,0.,0.]}],
        };
        let pose=animation::Pose{local_rotations:vec![[0.,0.,0.,1.],[0.,0.,1.,0.]]};
        let v=m.deform(&r,&pose).unwrap().positions[0];
        assert!((v.iter().map(|x|x*x).sum::<f64>()-1.).abs()<1e-12);
        assert!((v[1]-1.).abs()<1e-12);
    }

    #[test]
    fn tissue_contact_preserves_separate_meshes() {
        let r=rig::Rig{joints:vec![rig::Joint{name:"root",parent:None,position:[0.;3]}]};
        let outer=tetra(rig::AnatomicalLayer::Bones,vec![[0.,0.,0.],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]]);
        let inner=tetra(rig::AnatomicalLayer::Muscles,vec![[0.1,0.1,0.1],[0.2,0.1,0.1],[0.1,0.2,0.1],[0.1,0.1,0.2]]);
        assert!((tissues::signed_volume(&outer).unwrap()-1./6.).abs()<1e-12);
        let layers=[outer,inner].map(|mesh|skinning::SkinnedMesh{influences:skinning::rigid_weights(&r,0,mesh.positions.len()).unwrap(),mesh});
        let c=tissues::TissueContact{moving:1,collider:0,side:tissues::ContactSide::Outside,clearance_m:0.01};
        let report=tissues::deform_layers(&r,&identity(&r),&layers,&[],&[c],4).unwrap();
        assert_eq!(report.meshes.len(),2);
        assert_eq!(report.meshes[0].positions,layers[0].mesh.positions);
        assert!(report.max_vertex_contact_error_m<1e-10);
    }

    #[test]
    fn volume_projection_corrects_deformed_closed_tissue() {
        let r=rig::Rig{joints:vec![rig::Joint{name:"root",parent:None,position:[0.;3]},rig::Joint{name:"child",parent:Some(0),position:[0.;3]}]};
        let m=tetra(rig::AnatomicalLayer::Muscles,vec![[0.,0.,0.],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]]);
        let mut influences=skinning::rigid_weights(&r,0,4).unwrap();
        influences[1]=skinning::rigid_weights(&r,1,1).unwrap()[0];
        let layer=skinning::SkinnedMesh{mesh:m,influences};
        let pose=animation::Pose{local_rotations:vec![[0.,0.,0.,1.],[0.,0.,0.5,0.8660254037844386]]};
        let initial=tissues::signed_volume(&layer.deform(&r,&pose).unwrap()).unwrap();
        assert!((initial-1./12.).abs()<1e-12);
        let report=tissues::deform_layers(&r,&pose,&[layer],&[tissues::VolumeConstraint{mesh:0,relaxation:1.}],&[],12).unwrap();
        assert!(report.max_relative_volume_error<1e-9);
    }

    #[test]
    fn rest_volume_and_gait() {
        let r=rig::standard_humanoid();
        let clip=animation::walking_clip(&r,1.3).unwrap();
        assert!(clip.duration>0. && clip.duration.is_finite());
        for i in 0..=100 {
            let pose=clip.sample_clamped(&r,clip.duration*i as f64/100.);
            let q=pose.local_rotations[18];
            let angle=2.0*q[0].atan2(q[3]).to_degrees();
            assert!((0.0..=145.0).contains(&angle));
        }
        let m=tetra(rig::AnatomicalLayer::Muscles,vec![[0.,0.,0.],[1.,0.,0.],[0.,1.,0.],[0.,0.,1.]]);
        let layer=skinning::SkinnedMesh{influences:skinning::rigid_weights(&r,0,4).unwrap(),mesh:m};
        let report=tissues::deform_layers(&r,&identity(&r),&[layer],&[tissues::VolumeConstraint{mesh:0,relaxation:1.}],&[],4).unwrap();
        assert!(report.max_relative_volume_error<1e-12);
    }
}
