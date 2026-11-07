//! WGS84 ECEF and local ENU conversion, matching the former Python helper.

pub const WGS84_A: f64 = 6_378_137.0;
pub const WGS84_B: f64 = 6_356_752.314_245_18;

pub fn lla_to_ecef(latitude_deg: f64, longitude_deg: f64, altitude_m: f64) -> (f64, f64, f64) {
    let latitude = latitude_deg.to_radians();
    let longitude = longitude_deg.to_radians();
    let earth_radius = WGS84_A * WGS84_A
        / ((WGS84_A * latitude.cos()).powi(2) + (WGS84_B * latitude.sin()).powi(2)).sqrt();
    (
        (earth_radius + altitude_m) * latitude.cos() * longitude.cos(),
        (earth_radius + altitude_m) * latitude.cos() * longitude.sin(),
        ((WGS84_B / WGS84_A).powi(2) * earth_radius + altitude_m) * latitude.sin(),
    )
}

pub fn ecef_to_lla(x: f64, y: f64, z: f64) -> (f64, f64, f64) {
    let eccentricity = ((WGS84_A.powi(2) - WGS84_B.powi(2)) / WGS84_A.powi(2)).sqrt();
    let second_eccentricity = ((WGS84_A.powi(2) - WGS84_B.powi(2)) / WGS84_B.powi(2)).sqrt();
    let p = x.hypot(y);
    let theta = (z * WGS84_A).atan2(p * WGS84_B);
    let longitude = y.atan2(x);
    let latitude = (z + second_eccentricity.powi(2) * WGS84_B * theta.sin().powi(3))
        .atan2(p - eccentricity.powi(2) * WGS84_A * theta.cos().powi(3));
    let earth_radius = WGS84_A.powi(2)
        / ((WGS84_A * latitude.cos()).powi(2) + (WGS84_B * latitude.sin()).powi(2)).sqrt();
    let altitude = p / latitude.cos() - earth_radius;
    (latitude.to_degrees(), longitude.to_degrees(), altitude)
}

pub fn enu_offset_to_lla(east: f64, north: f64, up: f64, origin: (f64, f64, f64)) -> (f64, f64, f64) {
    let (lat0_deg, lon0_deg, altitude0) = origin;
    let lat0 = lat0_deg.to_radians();
    let lon0 = lon0_deg.to_radians();
    let (ox, oy, oz) = lla_to_ecef(lat0_deg, lon0_deg, altitude0);
    let x = -lon0.sin() * east - lon0.cos() * lat0.sin() * north
        + lon0.cos() * lat0.cos() * up + ox;
    let y = lon0.cos() * east - lon0.sin() * lat0.sin() * north
        + lon0.sin() * lat0.cos() * up + oy;
    let z = lat0.cos() * north + lat0.sin() * up + oz;
    ecef_to_lla(x, y, z)
}

/// Convert an absolute fix to ENU at a WGS84 origin using the same ECEF delta
/// and tangent-plane rotation as the GPS odometry bridge.
pub fn lla_to_enu(latitude_deg: f64, longitude_deg: f64, altitude_m: f64,
    origin: (f64, f64, f64)) -> (f64, f64, f64) {
    let (x, y, z) = lla_to_ecef(latitude_deg, longitude_deg, altitude_m);
    let (ox, oy, oz) = lla_to_ecef(origin.0, origin.1, origin.2);
    let dx = x - ox;
    let dy = y - oy;
    let dz = z - oz;
    let lat = origin.0.to_radians();
    let lon = origin.1.to_radians();
    let (slat, clat) = lat.sin_cos();
    let (slon, clon) = lon.sin_cos();
    (-slon * dx + clon * dy,
     -slat * clon * dx - slat * slon * dy + clat * dz,
     clat * clon * dx + clat * slon * dy + slat * dz)
}
