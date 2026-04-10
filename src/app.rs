use nalgebra::Vector3;
use crate::ekf::EKF;
use crate::load_csv::{load_imu, load_rtk, load_wheels, lla_to_enu};

type V3 = Vector3<f64>;

pub struct EKFRunner {
    pub trajectory: Vec<V3>,
    pub rtk_trajectory: Vec<V3>,
}

impl EKFRunner {
    pub fn run(imu_path: &str, rtk_path: &str, wheel_path: &str) -> Self {
        let imu_data = load_imu(imu_path);
        let rtk_data = load_rtk(rtk_path);
        let wheel_data = load_wheels(wheel_path);
        let (lat0, lon0, alt0) = (rtk_data[0].lat, rtk_data[0].lon, rtk_data[0].alt);
        
        let rtk_trajectory: Vec<V3> = rtk_data.iter()
            .map(|r| lla_to_enu(r.lat, r.lon, r.alt, lat0, lon0, alt0))
            .filter(|p| p.x.is_finite() && p.y.is_finite() && p.z.is_finite())
            .collect();
        
        // 利用前200帧标定静止段偏置
        let n = 200.0_f64;
        let bg = imu_data.iter().take(200)
            .fold(V3::zeros(), |s, d| s + d.w) / n;
        let ba_raw = imu_data.iter().take(200)
            .fold(V3::zeros(), |s, d| s + d.a) / n;
        let ba = ba_raw - V3::new(0.0, 0.0, -9.81);

        // 用第一个位移的RTK对估计偏航角
        let p0 = lla_to_enu(rtk_data[0].lat, rtk_data[0].lon, rtk_data[0].alt, lat0, lon0, alt0);
        
        let p1 = rtk_data.iter().skip(1)
            .map(|r| lla_to_enu(r.lat, r.lon, r.alt, lat0, lon0, alt0))
            .find(|p| (p - p0).norm() > 1.0)
            .unwrap_or(p0);
        let yaw0 = (p1 - p0).y.atan2((p1 - p0).x);

        // EKF mainloop
        let mut ekf = EKF::new(ba, bg, yaw0);
        let mut trajectory = Vec::new();
        let mut rtk_iter = rtk_data.iter().peekable();
        let mut wheel_iter = wheel_data.iter().peekable();

        for i in 1..imu_data.len() {
            let dt = imu_data[i].t - imu_data[i - 1].t;
            if dt <= 0.0 || dt > 1.0 { continue; }

            // 预测步
            ekf.predict(imu_data[i].a, imu_data[i].w, dt);

            // 轮速更新
            while let Some(w) = wheel_iter.peek() {
                if w.t <= imu_data[i].t {
                    ekf.update_wheel(w.vl, w.vr);
                    wheel_iter.next();
                } else {
                    break;
                }
            }

            // RTK更新
            while let Some(rtk) = rtk_iter.peek() {
                if rtk.t <= imu_data[i].t {
                    let pos = lla_to_enu(rtk.lat, rtk.lon, rtk.alt, lat0, lon0, alt0);
                    if pos.x.is_finite() && pos.y.is_finite() && pos.z.is_finite() {
                        ekf.update_rtk(pos);
                        // 固定高度和垂直速度
                        ekf.x[2] = pos.z;
                        ekf.x[5] = 0.0;
                    }
                    rtk_iter.next();
                } else {
                    break;
                }
            }

            let p = ekf.position();
            if p.x.is_finite() && p.y.is_finite() && p.z.is_finite() {
                trajectory.push(p);
            }
        }

        EKFRunner { trajectory, rtk_trajectory }
    }
}