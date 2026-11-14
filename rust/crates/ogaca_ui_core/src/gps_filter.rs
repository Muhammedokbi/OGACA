//! Fixed-size constant-velocity GPS Kalman filter translated from navigation/gps_filter.py.

use std::f64::consts::PI;

const EARTH_R: f64 = 6_371_000.0;

#[derive(Clone, Copy)]
struct LocalFrame { lat0: f64, lon0: f64, m_per_deg_lat: f64, m_per_deg_lon: f64 }

impl LocalFrame {
    fn new(lat0: f64, lon0: f64) -> Self {
        let m_per_deg_lat = EARTH_R * PI / 180.0;
        Self { lat0, lon0, m_per_deg_lat, m_per_deg_lon: m_per_deg_lat * lat0.to_radians().cos().max(1e-6) }
    }
    fn to_en(self, lat: f64, lon: f64) -> (f64, f64) {
        ((lon - self.lon0) * self.m_per_deg_lon, (lat - self.lat0) * self.m_per_deg_lat)
    }
    fn to_latlon(self, east: f64, north: f64) -> (f64, f64) {
        (self.lat0 + north / self.m_per_deg_lat, self.lon0 + east / self.m_per_deg_lon)
    }
}

#[derive(Clone, Debug)]
pub struct FilterResult {
    pub accepted: bool,
    pub latitude: f64,
    pub longitude: f64,
    pub speed: f64,
    pub course: Option<f64>,
    pub jump_m: f64,
    pub mahalanobis_squared: f64,
    pub reason_code: i32,
    pub reinitialized: bool,
}

pub struct GpsKalman {
    accel_noise: f64,
    pos_noise: f64,
    max_jump_m: f64,
    gate_chi2: f64,
    max_speed: f64,
    reinit_after_s: f64,
    reinit_after_rejects: usize,
    frame: Option<LocalFrame>,
    x: Option<[f64; 4]>,
    covariance: Option<[[f64; 4]; 4]>,
    last_t: f64,
    reject_streak: usize,
    first_reject_t: Option<f64>,
    accepted_count: usize,
}

impl GpsKalman {
    pub fn new(accel_noise: f64, pos_noise: f64, max_jump_m: f64, gate_chi2: f64, max_speed: f64, reinit_after_s: f64, reinit_after_rejects: usize) -> Self {
        Self { accel_noise, pos_noise, max_jump_m, gate_chi2, max_speed, reinit_after_s, reinit_after_rejects,
            frame: None, x: None, covariance: None, last_t: 0.0, reject_streak: 0, first_reject_t: None, accepted_count: 0 }
    }

    pub fn ready(&self) -> bool { self.x.is_some() }
    pub fn accepted_count(&self) -> usize { self.accepted_count }
    pub fn speed(&self) -> f64 { self.x.map_or(0.0, |x| x[2].hypot(x[3])) }
    pub fn course(&self) -> Option<f64> {
        let x = self.x?;
        let speed = x[2].hypot(x[3]);
        if speed < 0.3 { None } else { Some((x[2].atan2(x[3]).to_degrees() + 360.0) % 360.0) }
    }
    pub fn position(&self) -> Option<(f64, f64)> {
        Some(self.frame?.to_latlon(self.x?[0], self.x?[1]))
    }
    pub fn pos_sigma(&self) -> f64 {
        self.covariance.map_or(f64::INFINITY, |p| (0.5 * (p[0][0] + p[1][1])).max(0.0).sqrt())
    }

    fn reset(&mut self, lat: f64, lon: f64, t: f64, sigma: f64) {
        let frame = *self.frame.get_or_insert_with(|| LocalFrame::new(lat, lon));
        let (east, north) = frame.to_en(lat, lon);
        self.x = Some([east, north, 0.0, 0.0]);
        self.covariance = Some([
            [sigma * sigma, 0.0, 0.0, 0.0],
            [0.0, sigma * sigma, 0.0, 0.0],
            [0.0, 0.0, 4.0, 0.0],
            [0.0, 0.0, 0.0, 4.0],
        ]);
        self.last_t = t;
        self.reject_streak = 0;
        self.first_reject_t = None;
    }

    fn predict(&self, dt_in: f64) -> ([f64; 4], [[f64; 4]; 4]) {
        let dt = dt_in.clamp(0.01, 2.0);
        let x = self.x.unwrap();
        let p = self.covariance.unwrap();
        let x_pred = [x[0] + dt * x[2], x[1] + dt * x[3], x[2], x[3]];
        let mut fp = [[0.0; 4]; 4];
        for j in 0..4 {
            fp[0][j] = p[0][j] + dt * p[2][j];
            fp[1][j] = p[1][j] + dt * p[3][j];
            fp[2][j] = p[2][j];
            fp[3][j] = p[3][j];
        }
        let dt2 = dt * dt;
        let dt3 = dt2 * dt;
        let dt4 = dt2 * dt2;
        let q = self.accel_noise * self.accel_noise;
        let mut pp = [[0.0; 4]; 4];
        for i in 0..4 {
            pp[i][0] = fp[i][0] + dt * fp[i][2];
            pp[i][1] = fp[i][1] + dt * fp[i][3];
            pp[i][2] = fp[i][2];
            pp[i][3] = fp[i][3];
        }
        pp[0][0] += q * dt4 / 4.0; pp[1][1] += q * dt4 / 4.0;
        pp[0][2] += q * dt3 / 2.0; pp[2][0] += q * dt3 / 2.0;
        pp[1][3] += q * dt3 / 2.0; pp[3][1] += q * dt3 / 2.0;
        pp[2][2] += q * dt2; pp[3][3] += q * dt2;
        (x_pred, pp)
    }

    pub fn predict_to(&mut self, t: f64) {
        if self.x.is_none() { return; }
        let (x, p) = self.predict(t - self.last_t);
        self.x = Some(x); self.covariance = Some(p); self.last_t = t;
    }

    pub fn update(&mut self, lat: f64, lon: f64, t: f64, sigma_in: f64) -> FilterResult {
        let sigma = if sigma_in == 0.0 { self.pos_noise } else { sigma_in }.max(0.05);
        if self.x.is_none() {
            self.reset(lat, lon, t, sigma);
            self.accepted_count = 1;
            let (latitude, longitude) = self.position().unwrap();
            return self.result(true, latitude, longitude, 0.0, 0.0, 0, true);
        }
        let (east, north) = self.frame.unwrap().to_en(lat, lon);
        let (mut x_pred, p_pred) = self.predict(t - self.last_t);
        let y0 = east - x_pred[0];
        let y1 = north - x_pred[1];
        let jump = y0.hypot(y1);
        let r = sigma * sigma;
        let s00 = p_pred[0][0] + r;
        let s01 = p_pred[0][1];
        let s11 = p_pred[1][1] + r;
        let det = s00 * s11 - s01 * s01;
        let (d2, inv00, inv01, inv11) = if det.abs() > f64::EPSILON {
            let i00 = s11 / det; let i01 = -s01 / det; let i11 = s00 / det;
            (y0 * (i00 * y0 + i01 * y1) + y1 * (i01 * y0 + i11 * y1), i00, i01, i11)
        } else { (0.0, 0.0, 0.0, 0.0) };
        let reason_code = if jump > self.max_jump_m { 1 } else if d2 > self.gate_chi2 { 2 } else { 0 };
        if reason_code != 0 {
            self.x = Some(x_pred); self.covariance = Some(p_pred); self.last_t = t;
            self.reject_streak += 1;
            let first = *self.first_reject_t.get_or_insert(t);
            if self.reject_streak >= self.reinit_after_rejects || t - first >= self.reinit_after_s {
                self.reset(lat, lon, t, sigma);
                let (latitude, longitude) = self.position().unwrap();
                return self.result(true, latitude, longitude, jump, d2, 3, true);
            }
            let (latitude, longitude) = self.position().unwrap();
            return self.result(false, latitude, longitude, jump, d2, reason_code, false);
        }

        let mut k = [[0.0; 2]; 4];
        for i in 0..4 {
            k[i][0] = p_pred[i][0] * inv00 + p_pred[i][1] * inv01;
            k[i][1] = p_pred[i][0] * inv01 + p_pred[i][1] * inv11;
            x_pred[i] += k[i][0] * y0 + k[i][1] * y1;
        }
        let mut a = [[0.0; 4]; 4];
        for i in 0..4 { for j in 0..4 { a[i][j] = if i == j { 1.0 } else { 0.0 } - if j < 2 { k[i][j] } else { 0.0 }; } }
        let mut ap = [[0.0; 4]; 4];
        for i in 0..4 { for j in 0..4 { for m in 0..4 { ap[i][j] += a[i][m] * p_pred[m][j]; } } }
        let mut p_new = [[0.0; 4]; 4];
        for i in 0..4 { for j in 0..4 {
            for m in 0..4 { p_new[i][j] += ap[i][m] * a[j][m]; }
            p_new[i][j] += r * (k[i][0] * k[j][0] + k[i][1] * k[j][1]);
        } }
        let speed = x_pred[2].hypot(x_pred[3]);
        if speed > self.max_speed { x_pred[2] *= self.max_speed / speed; x_pred[3] *= self.max_speed / speed; }
        self.x = Some(x_pred); self.covariance = Some(p_new); self.last_t = t;
        self.reject_streak = 0; self.first_reject_t = None; self.accepted_count += 1;
        let (latitude, longitude) = self.position().unwrap();
        self.result(true, latitude, longitude, jump, d2, 0, false)
    }

    fn result(&self, accepted: bool, latitude: f64, longitude: f64, jump_m: f64, mahalanobis_squared: f64, reason_code: i32, reinitialized: bool) -> FilterResult {
        FilterResult { accepted, latitude, longitude, speed: self.speed(), course: self.course(), jump_m, mahalanobis_squared, reason_code, reinitialized }
    }
}

pub fn smooth_heading(previous: Option<f64>, new: Option<f64>, alpha: f64) -> Option<f64> {
    let new = new?;
    let Some(previous) = previous else { return Some(new.rem_euclid(360.0)); };
    let difference = (new - previous + 540.0) % 360.0 - 180.0;
    Some((previous + alpha * difference).rem_euclid(360.0))
}
