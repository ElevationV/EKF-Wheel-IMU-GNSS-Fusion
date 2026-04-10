#![allow(non_snake_case)]

use csv::ReaderBuilder;

type V3 = nalgebra::Vector3<f64>;

pub struct ImuData {
    pub t: f64,
    pub a: V3,
    pub w: V3,
}

pub struct RtkData {
    pub t:   f64,
    pub lat: f64,
    pub lon: f64,
    pub alt: f64,
}

pub struct WheelData {
    pub t:  f64,
    pub vl: f64, // v_left
    pub vr: f64, // v_right
}

pub fn load_imu(path: &str) -> Vec<ImuData> {
    let mut rdr = ReaderBuilder::new()
        .has_headers(false)
        .from_path(path)
        .unwrap();

    rdr.records()
        .filter_map(|r| r.ok())
        .filter_map(|r| {
            let t  = r[0].parse::<f64>().ok()? / 1e6;
            
            let wx = r[7].parse::<f64>().ok()?;
            let wy = r[8].parse::<f64>().ok()?;
            let wz = r[9].parse::<f64>().ok()?;
            
            let ax = r[4].parse::<f64>().ok()?;
            let ay = r[5].parse::<f64>().ok()?;
            let az = r[6].parse::<f64>().ok()?;

            let a = V3::new(ax, ay, az);
            let w = V3::new(wx, wy, wz);

            // 过滤NaN和离谱值
            if !a.iter().all(|v| v.is_finite() && v.abs() < 50.0) { return None; }
            if !w.iter().all(|v| v.is_finite() && v.abs() < 10.0) { return None; }

            Some(ImuData { t, a, w })
        })
        .collect()
}

pub fn load_rtk(path: &str) -> Vec<RtkData> {
    let mut rdr = ReaderBuilder::new()
        .has_headers(false)
        .from_path(path)
        .unwrap();

    let raw: Vec<RtkData> = rdr.records()
        .filter_map(|r| r.ok())
        .filter(|r| r[1].parse::<i32>().unwrap_or(0) == 3)
        .filter_map(|r| {
            let t   = r[0].parse::<f64>().ok()? / 1e6;
            let lat = r[3].parse::<f64>().ok()?;
            let lon = r[4].parse::<f64>().ok()?;
            let alt = r[5].parse::<f64>().ok()?;
            if !lat.is_finite() || !lon.is_finite() || !alt.is_finite() { return None; }
            Some(RtkData { t, lat, lon, alt })
        })
        .collect();

    // 过滤速度超过50m/s的跳变点
    let mut filtered: Vec<RtkData> = Vec::with_capacity(raw.len());
    for point in raw {
        if let Some(prev) = filtered.last() {
            let dt   = point.t - prev.t;
            let de   = 6_378_137.0 * (point.lon - prev.lon).abs() * prev.lat.cos();
            let dn   = 6_378_137.0 * (point.lat - prev.lat).abs();
            let dist = de.hypot(dn);
            if dt <= 0.0 || dist / dt > 50.0 {
                continue;
            }
        }
        filtered.push(point);
    }
    filtered
}

pub fn load_wheels(path: &str) -> Vec<WheelData> {
    let mut rdr = ReaderBuilder::new()
        .has_headers(false)
        .from_path(path)
        .unwrap();

    rdr.records()
        .filter_map(|r| r.ok())
        .filter_map(|r| {
            let t  = r[0].parse::<f64>().ok()? / 1e6;
            let vl = r[1].parse::<f64>().ok()?;
            let vr = r[2].parse::<f64>().ok()?;
            if !vl.is_finite() || !vr.is_finite() { return None; }
            Some(WheelData { t, vl, vr })
        })
        .collect()
}

pub fn lla_to_enu(lat: f64, lon: f64, alt: f64,
                  lat0: f64, lon0: f64, alt0: f64) -> V3 {
    let r = 6_378_137.0_f64;
    V3::new(
        r * (lon - lon0) * lat0.cos(),
        r * (lat - lat0),
        alt - alt0,
    )
}
