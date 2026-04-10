use bevy::prelude::*;
use bevy_egui::{egui, EguiContexts, EguiPlugin};
use bevy_panorbit_camera::{PanOrbitCamera, PanOrbitCameraPlugin};
use nalgebra::Vector3;

type V3 = Vector3<f64>;

#[derive(Resource)]
pub struct Trajectory(pub Vec<V3>);

#[derive(Resource)]
pub struct RtkTrajectory(pub Vec<V3>);

pub struct TrajectoryPlugin(pub Vec<V3>, pub Vec<V3>);  // (ekf, rtk)

impl Plugin for TrajectoryPlugin {
    fn build(&self, app: &mut App) {
        app.add_plugins(EguiPlugin)
            .add_plugins(PanOrbitCameraPlugin)
            .insert_resource(Trajectory(self.0.clone()))
            .insert_resource(RtkTrajectory(self.1.clone()))
            .add_systems(Startup, setup)
            .add_systems(Update, (draw_scene, draw_status_bar));
    }
}

fn setup(mut commands: Commands) {
    commands.insert_resource(AmbientLight {
        color: Color::WHITE,
        brightness: 1.0,
    });

    commands.spawn((
        Transform::from_translation(Vec3::new(0.0, 300.0, 400.0))
            .looking_at(Vec3::ZERO, Vec3::Y),
        PanOrbitCamera {
            radius: Some(500.0),
            focus:  Vec3::ZERO,
            ..default()
        },
    ));
}

fn draw_scene(
    ekf_traj: Res<Trajectory>,
    rtk_traj: Res<RtkTrajectory>,
    mut gizmos: Gizmos,
) {
    draw_grid(&mut gizmos);
    draw_axes(&mut gizmos);
    draw_rtk(&rtk_traj, &mut gizmos);
    draw_ekf(&ekf_traj, &mut gizmos);
}

fn draw_grid(gizmos: &mut Gizmos) {
    let half  = 2000.0_f32;
    let step  = 50.0_f32;
    let color = Color::srgba(0.35, 0.35, 0.35, 0.25);
    let n     = (half / step) as i32;
    for i in -n..=n {
        let t = i as f32 * step;
        gizmos.line(Vec3::new(t, 0.0, -half), Vec3::new(t, 0.0, half), color);
        gizmos.line(Vec3::new(-half, 0.0, t), Vec3::new(half, 0.0, t), color);
    }
}

fn draw_axes(gizmos: &mut Gizmos) {
    let o = Vec3::ZERO;
    let l = 100.0;
    gizmos.line(o, Vec3::new( l, 0.0,  0.0), Color::srgb(0.9, 0.2, 0.2));
    gizmos.line(o, Vec3::new( 0.0, l,  0.0), Color::srgb(0.2, 0.9, 0.2));
    gizmos.line(o, Vec3::new( 0.0, 0.0, -l), Color::srgb(0.2, 0.4, 0.9));
}

fn draw_rtk(trajectory: &RtkTrajectory, gizmos: &mut Gizmos) {
    for window in trajectory.0.windows(2) {
        let a = enu_to_bevy(&window[0]);
        let b = enu_to_bevy(&window[1]);
        if a.distance(b) < 25.0 {
            gizmos.line(a, b, Color::srgb(1.0, 0.84, 0.0));
        }
    }
}
fn draw_ekf(trajectory: &Trajectory, gizmos: &mut Gizmos) {
    for window in trajectory.0.windows(2) {
        let a = enu_to_bevy(&window[0]);
        let b = enu_to_bevy(&window[1]);
        gizmos.line(a, b, Color::srgb(0.6, 0.2, 0.9));
    }
}

fn draw_status_bar(
    ekf_traj: Res<Trajectory>,
    mut ctx:  EguiContexts,
) {
    let last = ekf_traj.0.last().copied().unwrap_or_default();

    egui::TopBottomPanel::bottom("status_bar")
        .exact_height(28.0)
        .frame(egui::Frame {
            fill: egui::Color32::from_rgb(30, 30, 30),
            inner_margin: egui::Margin { left: 12.0, right: 12.0, top: 4.0, bottom: 4.0 },
            ..default()
        })
        .show(ctx.ctx_mut(), |ui| {
            ui.horizontal(|ui| {
                ui.style_mut().override_text_style = Some(egui::TextStyle::Monospace);

                let sep = || egui::Label::new(
                    egui::RichText::new("│").color(egui::Color32::from_rgb(60, 60, 60))
                );

                // 图例
                ui.label(egui::RichText::new("RTK").color(egui::Color32::from_rgb(255, 214, 0)));
                ui.label(egui::RichText::new("EKF").color(egui::Color32::from_rgb(153, 51, 230)));

                ui.add(sep());

                // 坐标轴
                ui.label(egui::RichText::new("E").color(egui::Color32::RED));
                ui.label(egui::RichText::new("N").color(egui::Color32::GREEN));
                ui.label(egui::RichText::new("U").color(egui::Color32::BLUE));

                ui.add(sep());

                // 当前位置
                ui.colored_label(
                    egui::Color32::from_rgb(200, 200, 200),
                    format!("E {:.2}  N {:.2}  U {:.2} m", last.x, last.y, last.z),
                );

                ui.add(sep());

                // 点数
                ui.colored_label(
                    egui::Color32::from_rgb(160, 160, 160),
                    format!("{} pts", ekf_traj.0.len()),
                );

                ui.add(sep());

            });
        });
}

fn enu_to_bevy(v: &V3) -> Vec3 {
    Vec3::new(v.x as f32, v.z as f32, -v.y as f32)
}