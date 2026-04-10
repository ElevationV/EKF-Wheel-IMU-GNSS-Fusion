mod ekf;
mod load_csv;
mod app;
mod visualization;

use bevy::prelude::*;
use app::EKFRunner;
use visualization::TrajectoryPlugin;

fn main() {
    let result = EKFRunner::run("ms25.csv", "gps_rtk.csv", "wheels.csv");
    App::new()
        .add_plugins(DefaultPlugins.set(WindowPlugin {
            primary_window: Some(Window {
                title: "IMU-EKF".to_string(),
                ..default()
            }),
            ..default()
        }))
        .add_plugins(TrajectoryPlugin(result.trajectory, result.rtk_trajectory))
        .run();
}
