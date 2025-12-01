mod user;
use bevy::input::common_conditions::input_toggle_active;
use bevy::{color::palettes::css::WHITE, prelude::*};
use bevy_infinite_grid::{InfiniteGridBundle, InfiniteGridPlugin};
use bevy_inspector_egui::bevy_egui::{
    egui, EguiContexts, EguiPrimaryContextPass, PrimaryEguiContext,
};
use bevy_inspector_egui::bevy_egui::{EguiContext, EguiPlugin};
use bevy_inspector_egui::prelude::*;
use bevy_inspector_egui::quick::WorldInspectorPlugin;
use bevy_panorbit_camera::*;
use bevy_rapier3d::prelude::*;
use bevy_stl::StlPlugin;
use bevy_urdf::control::{ControlMotors, MotorProps, SensorsRead};
use bevy_urdf::plugin::{RobotType, URDFRobot};
use bevy_urdf::spawn::{LoadRobot, RapierOption, RobotLoaded, SpawnRobot};
use bevy_urdf::urdf_asset_loader::UrdfAsset;
use bevy_urdf::URDFPlugin;
use std::f32::consts::PI;
use bevy_file_dialog::prelude::*;
use bevy_mesh_outline::{MeshOutline, MeshOutlinePlugin, OutlineCamera};

use k::nalgebra;

#[derive(Resource)]
struct UrdfRobotHandle(Option<Handle<UrdfAsset>>);

#[derive(Resource)]
struct UrdfTransforms(Option<Transforms>);

struct Transforms {
    local_transforms: Vec<nalgebra::Isometry<f32, nalgebra::UnitQuaternion<f32>, 3>>,
}

struct MotorAngle {
    angle: f32,
    velocity: f32,
    upper_limit: f32,
    lower_limit: f32,
    name: String,
}

#[derive(Resource, Default)]
struct MotorAngles {
    angles: Vec<MotorAngle>,
    initialized: bool,
}

struct UrdfSelection;

#[derive(Default, Resource, Clone, Debug, PartialEq)]
struct LastJointData {
    angles: Vec<f32>,
    velocities: Vec<f32>,
}

#[derive(Resource, Clone)]
struct PreviousReadMotorAngles(Option<ReadMotorAngles>);

#[derive(Clone)]
struct ReadMotorAngles {
    positions: Vec<f32>,
    velocities: Vec<f32>,
}

fn main() {
    App::new()
        .add_plugins((
            DefaultPlugins.set::<AssetPlugin>(AssetPlugin {
                unapproved_path_mode: bevy::asset::UnapprovedPathMode::Allow,
                ..Default::default()
            }),
            URDFPlugin {
                default_system_setup: false,
                ..default()
            },
            MeshOutlinePlugin,
            StlPlugin,
            PanOrbitCameraPlugin,
            RapierPhysicsPlugin::<NoUserData>::default(),
            EguiPlugin::default(),
            InfiniteGridPlugin,
            WorldInspectorPlugin::default().run_if(input_toggle_active(false, KeyCode::Escape)),
            FileDialogPlugin::new().with_pick_file::<UrdfSelection>(),
        ))
        .init_state::<AppState>()
        .insert_resource(ClearColor(Color::linear_rgb(1.0, 1.0, 1.0)))
        .insert_resource(PreviousReadMotorAngles(None))
        .insert_resource(UrdfRobotHandle(None))
        .insert_resource(UrdfTransforms(None))
        .insert_resource(MotorAngles::default())
        .insert_resource(LastJointData::default())
        .add_systems(Startup, setup)
        .add_systems(OnEnter(AppState::Simulation), setup_urdf_joints)
        .add_systems(Update, start_simulation.run_if(in_state(AppState::Loading).or(in_state(AppState::LoadingUrdf))))
        .add_systems(
            Update,
            (
                URDFPlugin::<NoUserData>::get_systems(PhysicsSet::SyncBackend)
                    .in_set(PhysicsSet::SyncBackend),
                URDFPlugin::<NoUserData>::get_systems(PhysicsSet::StepSimulation)
                    .in_set(PhysicsSet::StepSimulation),
                URDFPlugin::<NoUserData>::get_systems(PhysicsSet::Writeback)
                    .in_set(PhysicsSet::Writeback),
            ),
        )
        .add_systems(
            Update,
            (
                initialize_motors,
                control_motors.after(PhysicsSet::Writeback),
            )
                .run_if(in_state(AppState::Simulation)),
        )
        .add_systems(EguiPrimaryContextPass, (ui_motor_control.run_if(in_state(AppState::Simulation)), ui_select_urdf.run_if(in_state(AppState::Loading)), ui_loading_urdf.run_if(in_state(AppState::LoadingUrdf))))
        .run();
}


fn setup_urdf_joints(mut commands: Commands, robot_handle: Res<UrdfRobotHandle>, urdf_assets: Res<Assets<UrdfAsset>>, mut meshes: ResMut<Assets<Mesh>>, mut images: ResMut<Assets<Image>>, mut materials: ResMut<Assets<StandardMaterial>>) {
    let Some(handle) = robot_handle.0.clone() else {
        info!("could not find robot handle");
        return;
    };
    
    let Some(urdf_asset) = urdf_assets.get(handle.id()) else {
            info!("could not find robot!");
            return;
    };

    let robot: k::Chain<f32> = urdf_asset.robot.clone().into();
    let local_transforms = robot.iter_joints().map(|joint| joint.local_transform()).collect::<Vec<_>>();
    let joint_count = local_transforms.len();

    commands.insert_resource(UrdfTransforms(Some(Transforms {local_transforms})));

    let debug_material = materials.add(StandardMaterial {
        base_color_texture: Some(images.add(uv_debug_texture())),
        ..default()
    });

    for shape in (0..joint_count).map(|_| meshes.add(Sphere::new(0.01).mesh().ico(5).unwrap())) {
        commands.spawn((
                Mesh3d(shape),
                MeshMaterial3d(debug_material.clone()),
                Transform::from_xyz(0.,0.,0.).with_rotation(Quat::from_rotation_x(-PI/2.)),
                MeshOutline::new(10.).with_color(Color::from(bevy::color::palettes::css::WHITE)),
                UserJoint,
           ));
    }
}

fn uv_debug_texture() -> Image {
    const TEXTURE_SIZE: usize = 8;

    let mut palette: [u8; 32] = [
        255, 102, 159, 255, 255, 159, 102, 255, 236, 255, 102, 255, 121, 255, 102, 255, 102, 255,
        198, 255, 102, 198, 255, 255, 121, 102, 255, 255, 236, 102, 255, 255,
    ];

    let mut texture_data = [0; TEXTURE_SIZE * TEXTURE_SIZE * 4];
    for y in 0..TEXTURE_SIZE {
        let offset = TEXTURE_SIZE * y * 4;
        texture_data[offset..(offset + TEXTURE_SIZE * 4)].copy_from_slice(&palette);
        palette.rotate_right(4);
    }

    use bevy::render::render_resource::{Extent3d, TextureDimension, TextureFormat};
    use bevy::asset::RenderAssetUsages;
    Image::new_fill(
        Extent3d {
            width: TEXTURE_SIZE as u32,
            height: TEXTURE_SIZE as u32,
            depth_or_array_layers: 1,
        },
        TextureDimension::D2,
        &texture_data,
        TextureFormat::Rgba8UnormSrgb,
        RenderAssetUsages::RENDER_WORLD,
    )
}

fn start_simulation(
    mut commands: Commands,
    mut er_robot_loaded: MessageReader<RobotLoaded>,
    mut ew_spawn_robot: MessageWriter<SpawnRobot>,
    mut er_robot_spawned: MessageReader<bevy_urdf::RobotSpawned>,
    mut state: ResMut<NextState<AppState>>,
    mut ew_load_robot: MessageWriter<LoadRobot>,
    mut ev_picked: MessageReader<DialogFilePicked<UrdfSelection>>
) {
    for event in ev_picked.read() {
        info!("chose {:?}", event.path);

        let mesh_dir = {
            let mut components = event.path.components();
            let _ = components.next_back();
            components.as_path().to_string_lossy().to_string()
        };

        ew_load_robot.write(LoadRobot {
                robot_type: RobotType::Manipulator,
                urdf_path: event.path.to_string_lossy().to_string(),
                mesh_dir: mesh_dir,
                rapier_options: RapierOption {
                    interaction_groups: None,
                    translation_shift: None,
                    create_colliders_from_visual_shapes: false,
                    create_colliders_from_collision_shapes: true,
                    make_roots_fixed: true,
                },
                marker: None,
                uav_descriptor: None,
                uuv_descriptor: None,
            });
    }

    for event in er_robot_loaded.read() {
        ew_spawn_robot.write(SpawnRobot {
            handle: event.handle.clone(),
            mesh_dir: event.mesh_dir.clone(),
            parent_entity: None,
            robot_type: RobotType::Manipulator,
            uav_descriptor: None,
            uuv_descriptor: None,
        });
        state.set(AppState::LoadingUrdf);
        info!("robot loaaded!");
        commands.insert_resource(UrdfRobotHandle(Some(event.handle.clone())));
    }

    for _ in er_robot_spawned.read() {
        info!("robot spawned!");
        state.set(AppState::Simulation);
    }
}

#[derive(Debug, Clone, Copy, Default, Eq, PartialEq, Hash, States)]
enum AppState {
    #[default]
    Loading,
    LoadingUrdf,
    Simulation,
}

#[allow(deprecated)]
fn setup(mut commands: Commands, /*mut ew_load_robot: MessageWriter<LoadRobot>*/) {
    commands.insert_resource(AmbientLight {
        color: WHITE.into(),
        brightness: 300.0,
        ..default()
    });

    commands.spawn((
        InfiniteGridBundle {
            transform: Transform::from_xyz(0.0, -1.0, 0.0),
            ..default()
        },
        RigidBody::Fixed,
        Collider::cuboid(900., 0.05, 900.),
    ));

    commands.spawn((
        Camera3d { ..default() },
        Transform::from_xyz(-0.019, 0.32, -0.793).looking_at(Vec3::ZERO, Vec3::Y),
        PanOrbitCamera {
            focus: Vec3::new(0.0, 0.0, 0.0),
            button_orbit: MouseButton::Right,
            button_pan: MouseButton::Right,
            modifier_pan: Some(KeyCode::ShiftLeft),
            ..Default::default()
        },
        OutlineCamera,
        bevy::core_pipeline::prepass::DepthPrepass,
        Msaa::Off,
    ));
}

fn initialize_motors(
    mut motor_angles: ResMut<MotorAngles>,
    q_urdf_robots: Query<&URDFRobot>,
    urdf_assets: Res<Assets<UrdfAsset>>,
) {
    if motor_angles.initialized {
        return;
    }

    for urdf_robot in q_urdf_robots.iter() {
        if let Some(urdf_asset) = urdf_assets.get(&urdf_robot.handle) {
            motor_angles.angles.clear();

            for joint in urdf_asset.robot.joints.iter() {
                match &joint.joint_type {
                    urdf_rs::JointType::Revolute
                    | urdf_rs::JointType::Continuous
                    | urdf_rs::JointType::Prismatic => {
                        let limit = &joint.limit;
                        let mut lower = limit.lower as f32;
                        let mut upper = limit.upper as f32;

                        if (lower - upper).abs() < 0.001 {
                            lower = -PI;
                            upper = PI;
                        }

                        let mut sum = 0.;

                        for (o, a) in joint.origin.rpy.iter().zip(joint.axis.xyz.iter()) {
                            sum += o * a;
                        }

                        let angle = sum as _;

                        info!("{} {} rad(type: {:?})", joint.name, angle, joint.joint_type);
                        motor_angles.angles.push(MotorAngle {
                            velocity: 0.,
                            angle,
                            lower_limit: lower,
                            upper_limit: upper,
                            name: joint.name.clone(),
                        })
                    }
                    _ => {
                        info!(
                            "Skipping joint: {} (type: {:?})",
                            joint.name, joint.joint_type
                        );
                        continue;
                    }
                }
            }

            motor_angles.initialized = true;
            break;
        }
    }
}

fn ui_select_urdf(world: &mut World) {
    let Ok(ctx) = world
        .query_filtered::<&mut EguiContext, With<PrimaryEguiContext>>()
        .single_mut(world)
    else {
        return;
    };
    let mut egui_context = ctx.clone();

    egui::Window::new("Select URDF")
        .default_pos(egui::pos2(20.0, 20.0))
        .default_size(egui::vec2(400.0, 500.0))
        .resizable(true)
        .collapsible(true)
        .show(egui_context.get_mut(), |ui| {
            ui.heading("Select URDF FILE");

            if ui.button("choose file").clicked() {
                world.commands().dialog().add_filter("select URDF file", &["urdf"]).pick_file_path::<UrdfSelection>();
            }
        });
}

fn ui_loading_urdf(world: &mut World) {
    let Ok(ctx) = world
        .query_filtered::<&mut EguiContext, With<PrimaryEguiContext>>()
        .single_mut(world)
    else {
        return;
    };
    let mut egui_context = ctx.clone();

    egui::Window::new("LOADING URDF")
        .default_pos(egui::pos2(20.0, 20.0))
        .default_size(egui::vec2(400.0, 500.0))
        .resizable(true)
        .collapsible(true)
        .show(egui_context.get_mut(), |ui| {
            ui.heading("Loading URDF");
        });
}

fn ui_motor_control(world: &mut World) {
    let Ok(ctx) = world
        .query_filtered::<&mut EguiContext, With<PrimaryEguiContext>>()
        .single_mut(world)
    else {
        return;
    };
    let mut egui_context = ctx.clone();

    let read_motors = world.resource::<PreviousReadMotorAngles>().clone();
    let mut motor_angles = world.resource_mut::<MotorAngles>();

    if !motor_angles.initialized || motor_angles.angles.is_empty() {

        return;
    }

    let mut angles_changed = false;

    egui::Window::new("Motor Control")
        .default_pos(egui::pos2(20.0, 20.0))
        .default_size(egui::vec2(400.0, 500.0))
        .resizable(true)
        .collapsible(true)
        .show(egui_context.get_mut(), |ui| {
            let motor_count = motor_angles.angles.len();
            ui.heading(format!("Motor Control ({} motors)", motor_count));

            for (idx, MotorAngle {
                name,
                lower_limit,
                upper_limit,
                angle,
                velocity,
            }) in motor_angles.angles.iter_mut().enumerate()
            {
                let min_limit = *lower_limit;
                let max_limit = *upper_limit;
                let old_value = *angle;

                ui.horizontal(|ui| {
                    ui.label(format!("{}: ", name));
                    let response1 = ui.add(
                        egui::Slider::new(angle, min_limit..=max_limit)
                            .text("rad")
                            .step_by(0.01),
                    );
                    ui.label(format!("{:.3}", angle));

                    if let Some(data) = &read_motors.0 {
                        if let Some(angle) = data.positions.get(idx) {
                            ui.label(format!("({:.3})", angle));
                        }
                    }

                    let response2 = ui.add(
                        egui::Slider::new(velocity, -10. ..=10.)
                            .text("rad/s")
                            .step_by(0.01),
                    );
                    ui.label(format!("{:.3}", velocity));

                    if let Some(data) = &read_motors.0 {
                        if let Some(velocity) = data.velocities.get(idx) {
                            ui.label(format!("({:.3})", velocity));
                        }
                    }

                    if response1.changed() || response2.changed() || (old_value - *angle).abs() > 0.001 {
                        angles_changed = true;
                    }
                });
            }

            if angles_changed {
                motor_angles.set_changed();
            }
        });
}

#[derive(Component)]
struct UserJoint;

struct UserJointData {
    positions: Vec<Vec3>,
    velocities: Vec<Vec3>,
}

fn control_motors(
    robot_handle: Res<UrdfRobotHandle>,
    mut ew_control_motors: MessageWriter<ControlMotors>,
    motor_angles: Res<MotorAngles>,
    robot_transforms: Res<UrdfTransforms>,
    mut er_sensors_read: MessageReader<SensorsRead>,
    mut last_joint_data: ResMut<LastJointData>,
    mut previous_read_angles: ResMut<PreviousReadMotorAngles>,
    mut query_user_joints: Query<&mut Transform, With<UserJoint>>,
) {
    if !motor_angles.initialized || motor_angles.angles.is_empty() {
        return;
    }

    if let Some(handle) = robot_handle.0.clone() {
        for ev in er_sensors_read.read() {
            if ev.handle != handle {
                continue;
            }
            previous_read_angles.0 = Some(ReadMotorAngles {
                positions: ev.joint_angles.clone(),
                velocities: ev.joint_velocities.clone(),
            })
        }

        let Some(read_angles) = &previous_read_angles.0 else {
            return;
        };

        let Some(transforms) = &robot_transforms.0 else {
            return;
        };

        let mut current_angles = motor_angles
            .angles
            .iter()
            .map(|a| a.angle)
            .collect::<Vec<_>>();
        let mut current_velocities = motor_angles
            .angles
            .iter()
            .map(|a| a.velocity)
            .collect::<Vec<_>>();

        if let Some(joint_data) = user::update_joints(transforms, &mut current_angles, &mut current_velocities, &read_angles.positions, &read_angles.velocities) {
            for (idx, mut transform) in query_user_joints.iter_mut().enumerate() {
                if let Some(pos) = joint_data.positions.get(idx) {
                    transform.translation = *pos;
                }
            }
        }

        let should_send = {
            if last_joint_data.angles != current_angles && last_joint_data.velocities != current_velocities {
                last_joint_data.angles = current_angles.clone();
                last_joint_data.velocities = current_velocities.clone();
                true
            } else if last_joint_data.angles != current_angles {
                last_joint_data.angles = current_angles.clone();
                true
            } else if last_joint_data.velocities != current_velocities {
                last_joint_data.velocities = current_velocities.clone();
                true
            } else {
                false
            } 
        };

        if should_send {
            let positions = current_angles;
            let velocities = current_velocities;
            let motor_props = vec![
                MotorProps {
                    stiffness: 17.8,
                    damping: 0.6,
                };
                positions.len()
            ];

            ew_control_motors.write(ControlMotors {
                handle,
                positions,
                motor_props,
                velocities,
            });
        }
    }
}
