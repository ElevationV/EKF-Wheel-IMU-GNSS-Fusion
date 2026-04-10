#![allow(non_snake_case, clippy::upper_case_acronyms)]


type V3        = nalgebra::Vector3<f64>;
type M3        = nalgebra::Matrix3<f64>;
type State     = nalgebra::SVector<f64, 9>;
type CovMatrix = nalgebra::SMatrix<f64, 9, 9>;
type ObsMatrix = nalgebra::SMatrix<f64, 3, 9>;


pub struct EKF {
    pub x:  State,
    pub P:  CovMatrix,
    pub Q:  CovMatrix,
    pub R:  M3,
    pub ba: V3,
    pub bg: V3,
}

impl EKF {
    pub fn new(ba: V3, bg: V3, yaw0: f64) -> Self {
        let mut x = State::zeros();
        x[8] = yaw0;

        let mut P = CovMatrix::identity() * 100.0;
        P[(6, 6)] = 0.1;
        P[(7, 7)] = 0.1;
        P[(8, 8)] = 1.0;

        let mut Q = CovMatrix::zeros();
        Q.fixed_view_mut::<3, 3>(0, 0).copy_from(&(M3::identity() * 1e-4));
        Q.fixed_view_mut::<3, 3>(3, 3).copy_from(&(M3::identity() * 1e-2));
        Q.fixed_view_mut::<3, 3>(6, 6).copy_from(&(M3::identity() * 1e-4));

        let R = M3::identity() * 0.05_f64.powi(2);

        EKF { x, P, Q, R, ba, bg }
    }

    pub fn predict(&mut self, a_m: V3, w_m: V3, dt: f64) {
        let roll  = self.x[6];
        let pitch = self.x[7];
        let yaw   = self.x[8];

        let a   = a_m - self.ba;
        let w   = w_m - self.bg;
        let R_bw = rot(roll, pitch, yaw);
        let g   = V3::new(0.0, 0.0, -9.81);
        let acc = R_bw * a - g;

        self.x[0] += self.x[3] * dt + 0.5 * acc[0] * dt * dt;
        self.x[1] += self.x[4] * dt + 0.5 * acc[1] * dt * dt;
        self.x[2] += self.x[5] * dt + 0.5 * acc[2] * dt * dt;
        self.x[3] += acc[0] * dt;
        self.x[4] += acc[1] * dt;
        self.x[5] += acc[2] * dt;

        let d_euler = euler_rate_matrix(roll, pitch) * w;
        self.x[6] += d_euler[0] * dt;
        self.x[7] += d_euler[1] * dt;
        self.x[8] += d_euler[2] * dt;
        self.x[6] = wrap(self.x[6]);
        self.x[7] = wrap(self.x[7]);
        self.x[8] = wrap(self.x[8]);

        let F  = self.jacobian_F(&a, dt);
        self.P = F * self.P * F.transpose() + self.Q;
    }

    pub fn update_rtk(&mut self, z: V3) {
        let mut H = ObsMatrix::zeros();
        H.fixed_view_mut::<3, 3>(0, 0).copy_from(&M3::identity());

        let S   = H * self.P * H.transpose() + self.R;
        let K   = self.P * H.transpose() * S.try_inverse().expect("S not invertible");
        let inn = z - V3::new(self.x[0], self.x[1], self.x[2]);
        self.x += K * inn;
        self.x[6] = wrap(self.x[6]);
        self.x[7] = wrap(self.x[7]);
        self.x[8] = wrap(self.x[8]);

        let I   = CovMatrix::identity();
        let IKH = I - K * H;
        self.P  = IKH * self.P * IKH.transpose() + K * self.R * K.transpose();
    }

    pub fn update_wheel(&mut self, vl: f64, vr: f64) {
        let v_forward = (vl + vr) / 2.0;
        let yaw = self.x[8];

        let z = V3::new(
            v_forward * yaw.cos(),
            v_forward * yaw.sin(),
            0.0,
        );

        let mut H = ObsMatrix::zeros();
        H.fixed_view_mut::<3, 3>(0, 3).copy_from(&M3::identity());

        let R_w = M3::identity() * 0.1;
        let S   = H * self.P * H.transpose() + R_w;
        let K   = self.P * H.transpose() * S.try_inverse().expect("S not invertible");
        let inn = z - V3::new(self.x[3], self.x[4], self.x[5]);
        self.x += K * inn;
        self.x[6] = wrap(self.x[6]);
        self.x[7] = wrap(self.x[7]);
        self.x[8] = wrap(self.x[8]);

        let I   = CovMatrix::identity();
        let IKH = I - K * H;
        self.P  = IKH * self.P * IKH.transpose() + K * R_w * K.transpose();
    }

    pub fn position(&self) -> V3 {
        V3::new(self.x[0], self.x[1], self.x[2])
    }

    fn jacobian_F(&self, a: &V3, dt: f64) -> CovMatrix {
        let roll  = self.x[6];
        let pitch = self.x[7];
        let yaw   = self.x[8];

        let mut F = CovMatrix::identity();
        F.fixed_view_mut::<3, 3>(0, 3).copy_from(&(M3::identity() * dt));

        let mut A = M3::zeros();
        A.set_column(0, &(drot_droll(roll, pitch, yaw)  * a));
        A.set_column(1, &(drot_dpitch(roll, pitch, yaw) * a));
        A.set_column(2, &(drot_dyaw(roll, pitch, yaw)   * a));
        F.fixed_view_mut::<3, 3>(3, 6).copy_from(&(A * dt));

        F
    }
}

pub fn rot(roll: f64, pitch: f64, yaw: f64) -> M3 {
    let (sr, cr) = (roll.sin(),  roll.cos());
    let (sp, cp) = (pitch.sin(), pitch.cos());
    let (sy, cy) = (yaw.sin(),   yaw.cos());
    M3::new(
        cy*cp, cy*sp*sr - sy*cr, cy*sp*cr + sy*sr,
        sy*cp, sy*sp*sr + cy*cr, sy*sp*cr - cy*sr,
        -sp,   cp*sr,            cp*cr,
    )
}

fn euler_rate_matrix(roll: f64, pitch: f64) -> M3 {
    let (sr, cr) = (roll.sin(), roll.cos());
    let tp = pitch.sin() / pitch.cos();
    let cp = pitch.cos();
    M3::new(
        1.0, sr*tp, cr*tp,
        0.0, cr,    -sr,
        0.0, sr/cp, cr/cp,
    )
}

fn drot_droll(roll: f64, pitch: f64, yaw: f64) -> M3 {
    let (sr, cr) = (roll.sin(), roll.cos());
    let (sp, cp) = (pitch.sin(), pitch.cos());
    let (sy, cy) = (yaw.sin(),   yaw.cos());
    M3::new(
        0.0, cy*sp*cr + sy*sr, -cy*sp*sr + sy*cr,
        0.0, sy*sp*cr - cy*sr, -sy*sp*sr - cy*cr,
        0.0, cp*cr,            -cp*sr,
    )
}

fn drot_dpitch(roll: f64, pitch: f64, yaw: f64) -> M3 {
    let (sr, cr) = (roll.sin(), roll.cos());
    let (sp, cp) = (pitch.sin(), pitch.cos());
    let (sy, cy) = (yaw.sin(),   yaw.cos());
    M3::new(
        -cy*sp, cy*cp*sr, cy*cp*cr,
        -sy*sp, sy*cp*sr, sy*cp*cr,
        -cp,    -sp*sr,   -sp*cr,
    )
}

fn drot_dyaw(roll: f64, pitch: f64, yaw: f64) -> M3 {
    let (sr, cr) = (roll.sin(), roll.cos());
    let (sp, cp) = (pitch.sin(), pitch.cos());
    let (sy, cy) = (yaw.sin(),   yaw.cos());
    M3::new(
        -sy*cp, -sy*sp*sr - cy*cr, -sy*sp*cr + cy*sr,
        cy*cp,  cy*sp*sr - sy*cr,  cy*sp*cr + sy*sr,
        0.0,    0.0,               0.0,
    )
}

fn wrap(a: f64) -> f64 {
    let pi = std::f64::consts::PI;
    let x  = a % (2.0 * pi);
    
    if x > pi { 
        x - 2.0 * pi 
    } else if x < -pi {
        x + 2.0 * pi 
    } else { 
        x 
    }
}