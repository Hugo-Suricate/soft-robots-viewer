// Cmd line parser
//use clap::Parser;

// 3d rendering and window
use bevy::prelude::*;
use bevy_obj::ObjPlugin;
use bevy_panorbit_camera::{PanOrbitCameraPlugin, PanOrbitCamera};

// kinematics library
use k::prelude::*;
use k::link::Geometry;

use core::f32;
use std::f32::consts::TAU;

#[derive(Resource)]
struct RobotChain(k::Chain<f32>);

#[derive(Component)]
struct RobotPart{link_idx: usize, visual_idx: usize}

fn main() {
    App::new()
        .add_plugins(DefaultPlugins)
        .add_plugins(ObjPlugin)
        .add_plugins(PanOrbitCameraPlugin)
        .add_systems(Startup, setup)
        .add_systems(Update, update)
        .run();
}

fn setup(
    mut commands: Commands,
    mut meshes: ResMut<Assets<Mesh>>,
    mut materials: ResMut<Assets<StandardMaterial>>,
    asset_server: Res<AssetServer>,
) {
    // Add ground
    commands.spawn((
        Mesh3d(meshes.add(Plane3d::default().mesh().size(25.0, 25.0))),
        MeshMaterial3d(materials.add(Color::srgb(0.3, 0.5, 0.3))),
    ));

    // Load urdf file
    let chain = k::Chain::<f32>::from_urdf_file("assets/urdf/kr5sixx_r650wp_description.urdf").unwrap();
    println!("chain: {chain}");

    // Set initial joint angles
    let angles = vec![0.4, 0.2, 0.5, -0.2, 0.1, 0.0];

    chain.set_origin(k::Isometry3::new(k::Vector3::zeros(), k::Vector3::x() * -f32::consts::FRAC_PI_2));
    chain.set_joint_positions(&angles).unwrap();
    chain.update_link_transforms();

    println!("initial target pos = {}", chain.find("wrist_roll").unwrap().world_transform().unwrap());

    // println!("Joints:");
    // for joint in chain.iter_joints() {
    //     println!("{}: {:?}", &joint.name, &joint.world_transform().unwrap());
    // }
    // println!("Links:");
    // for link in chain.iter_links() {
    //     let opt = &link.visuals.first().unwrap().world_transform();
    //     println!("{}: {:?}", link.name, opt);
    // }

    for (link_index, link) in chain.iter_links().enumerate() {
        for (visual_index, visual) in link.visuals.iter().enumerate() {
            let transform = convert_nalgebra_transform(visual.world_transform().unwrap_or(k::Isometry3::default()));
            match &visual.geometry {
                Geometry::Mesh {filename, ..} => {
                    let col = match link_index%2 { 0 => Color::srgb(0.3, 0.5, 0.3), _ => Color::srgb(0.5, 0.3, 0.3) };
                    commands.spawn((
                        WorldAssetRoot(asset_server.load(filename)),
                        transform,
                        RobotPart{link_idx : link_index, visual_idx : visual_index},
                        Name::new(format!("{}_mesh", link.name)),
                        MeshMaterial3d(materials.add(col))
                    ));
                },
                _ => {}
            };
        }
    }

    commands.insert_resource(RobotChain(chain));

    commands.spawn((
        PanOrbitCamera {
            focus: Vec3::new(0.0, 1.0, 0.0),
            yaw: Some(TAU / 8.0),
            pitch: Some(TAU / 8.0),
            radius: Some(5.0),
            ..default()
        },
        Name::new("MainCamera"),
    ));

    commands.spawn((
        DirectionalLight {
            color: Color::WHITE,
            illuminance: 12000.0,
            shadow_maps_enabled: true,
            contact_shadows_enabled: true,
            shadow_depth_bias: 0.02,
            shadow_normal_bias: 0.02,
            ..default()
        },
        Transform::from_xyz(5.0, 10.0, 5.0).looking_at(Vec3::ZERO, Dir3::Y),
        Name::new("SunLight"),
    ));

}

fn update(
    chain_res: Option<Res<RobotChain>>,
    mut robot_parts: Query<(&mut RobotPart, &mut Transform)>,
    timer: Res<Time>
) {
    let t = timer.elapsed_secs();

    // let solved_pose = target_link.world_transform().unwrap();
    // println!("solved target pos = {}", solved_pose.translation);


    if let Some(chain_res) = chain_res {
        let chain = &chain_res.0;

        // let angles = vec![f32::sin(0.2*t), 
        //                   f32::sin(0.23*t + 1.0), 
        //                   f32::sin(0.37*t + 0.2), 
        //                   f32::sin(0.51*t + 0.4), 
        //                   f32::sin(0.53*t + 0.1), 
        //                   f32::sin(0.57*t)];
        // chain.set_joint_positions_clamped(&angles);
        // chain.update_link_transforms();

        let target_link = chain.find("wrist_roll").unwrap();
        let arm = k::SerialChain::from_end(target_link);
        let mut solver = k::JacobianIkSolver::default();
        // let target = k::Isometry3::from_parts(
        //     k::Translation3::new(0.6*f32::sin(0.3*t), 
        //     0.7 + 0.2*f32::sin(0.17*t + 0.2),
        //     0.6*f32::cos(0.3*t),
        //     ),
        //     k::UnitQuaternion::identity()
        // );
        let target = k::Isometry3::from_parts(
            k::Translation3::new(0.35 + 0.1*f32::sin(1.0*t), 0.55 + 0.05*f32::sin(0.3*t + 0.5), -0.223 + 0.1*f32::cos(1.5*t)),
            k::UnitQuaternion::identity());

        solver.allowable_target_angle = 5.0;

        // solve and move the manipulator angles
        match solver.solve(&arm, &target) {
            Ok(_) => {
                // println!("solved angles={:?}", chain.joint_positions());
                chain.update_link_transforms();
            },
            Err(err) => {error!("{}", err);}
        }

        let links: Vec<k::node::LinkRefGuard<'_, f32>> = chain.iter_links().collect();
        for (part_id, mut part_transform) in &mut robot_parts {
            let visual: Option<&k::link::Visual<f32>> = {
                links.get(part_id.link_idx).map(|l| {
                    l.visuals.get(part_id.visual_idx).unwrap()
                })
            };
            
            if let Some(visual) = visual {
                let new_transform = convert_nalgebra_transform(visual.world_transform().unwrap_or(k::Isometry3::default()));
                part_transform.translation = new_transform.translation;
                part_transform.rotation = new_transform.rotation;
            }
        }
    }
}

fn convert_nalgebra_transform(t: k::Isometry3<f32>) -> Transform {
    let m = t.to_homogeneous();
    let translation = Vec3::new(m[(0, 3)], m[(1, 3)], m[(2, 3)]);
    
    // Extract rotation matrix
    let rotation = Quat::from_mat3(&Mat3::from_cols(
        Vec3::new(m[(0, 0)], m[(1, 0)], m[(2, 0)]),
        Vec3::new(m[(0, 1)], m[(1, 1)], m[(2, 1)]),
        Vec3::new(m[(0, 2)], m[(1, 2)], m[(2, 2)]),
    ));
    
    let scale = Vec3::splat(1.0);
    
    Transform { translation, rotation, scale }
}