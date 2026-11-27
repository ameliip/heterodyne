//! CPR (Compact Position Reporting) positions of airborne position messages.
//!
//! Latitude and longitude arrive as 17-bit fractions of a zone: a pair of close even and odd
//! messages is enough for the absolute position (global decoding); afterwards, each message
//! on its own gives the position relative to the previous one (local decoding).

/// Latitude zones between the equator and the pole.
const NZ: f64 = 15.0;
const SCALE: f64 = 131_072.0;

/// An encoded position.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
pub struct Cpr {
    pub odd: bool,
    pub lat: u32,
    pub lon: u32,
}

/// Number of longitude zones at the given latitude.
pub fn nl(lat: f64) -> u32 {
    let lat = lat.abs();
    if lat < 1e-9 {
        return 59;
    }
    if (lat - 87.0).abs() < 1e-9 {
        return 2;
    }
    if lat > 87.0 {
        return 1;
    }
    let a = 1.0 - (std::f64::consts::PI / (2.0 * NZ)).cos();
    let b = (std::f64::consts::PI / 180.0 * lat).cos().powi(2);
    (2.0 * std::f64::consts::PI / (1.0 - a / b).acos()).floor() as u32
}

fn modulo(a: f64, b: f64) -> f64 {
    a - b * (a / b).floor()
}

fn dlat(odd: bool) -> f64 {
    360.0 / if odd { 59.0 } else { 60.0 }
}

/// Global decoding from an even-odd pair; the position is that of the most recent message
/// (`latest_odd`). `None` if the two messages fall in different longitude zones.
pub fn global(even: Cpr, odd: Cpr, latest_odd: bool) -> Option<(f64, f64)> {
    let (lat_e, lat_o) = (f64::from(even.lat) / SCALE, f64::from(odd.lat) / SCALE);
    let (lon_e, lon_o) = (f64::from(even.lon) / SCALE, f64::from(odd.lon) / SCALE);
    let j = (59.0 * lat_e - 60.0 * lat_o + 0.5).floor();
    let fix = |lat: f64| if lat >= 270.0 { lat - 360.0 } else { lat };
    let rlat_e = fix(dlat(false) * (modulo(j, 60.0) + lat_e));
    let rlat_o = fix(dlat(true) * (modulo(j, 59.0) + lat_o));
    if !(-90.0..=90.0).contains(&rlat_e) || !(-90.0..=90.0).contains(&rlat_o) {
        return None;
    }
    if nl(rlat_e) != nl(rlat_o) {
        return None;
    }
    let lat = if latest_odd { rlat_o } else { rlat_e };
    let n = nl(lat) as f64;
    let m = (lon_e * (n - 1.0) - lon_o * n + 0.5).floor();
    let (ni, lon_cpr) = if latest_odd {
        ((n - 1.0).max(1.0), lon_o)
    } else {
        (n.max(1.0), lon_e)
    };
    let mut lon = 360.0 / ni * (modulo(m, ni) + lon_cpr);
    if lon >= 180.0 {
        lon -= 360.0;
    }
    Some((lat, lon))
}

/// Local decoding relative to a known position within about 180 nautical miles.
pub fn local(cpr: Cpr, ref_lat: f64, ref_lon: f64) -> (f64, f64) {
    let d_lat = dlat(cpr.odd);
    let lat_cpr = f64::from(cpr.lat) / SCALE;
    let j = (ref_lat / d_lat).floor() + (0.5 + modulo(ref_lat, d_lat) / d_lat - lat_cpr).floor();
    let lat = d_lat * (j + lat_cpr);
    let ni = (f64::from(nl(lat)) - f64::from(u8::from(cpr.odd))).max(1.0);
    let d_lon = 360.0 / ni;
    let lon_cpr = f64::from(cpr.lon) / SCALE;
    let m = (ref_lon / d_lon).floor() + (0.5 + modulo(ref_lon, d_lon) / d_lon - lon_cpr).floor();
    (lat, d_lon * (m + lon_cpr))
}

/// Approximate distance in kilometres between two positions (haversine formula).
pub fn distance_km(a: (f64, f64), b: (f64, f64)) -> f64 {
    let (la1, lo1, la2, lo2) = (
        a.0.to_radians(),
        a.1.to_radians(),
        b.0.to_radians(),
        b.1.to_radians(),
    );
    let h = ((la2 - la1) / 2.0).sin().powi(2)
        + la1.cos() * la2.cos() * ((lo2 - lo1) / 2.0).sin().powi(2);
    2.0 * 6371.0 * h.sqrt().asin()
}

#[cfg(test)]
mod tests {
    use super::*;

    // 8D40621D58C382D690C8AC2863A7 (even) and 8D40621D58C386435CC412692AD6 (odd):
    // the classic example, 52.2572° N 3.9194° E with the even message being the latest.
    const EVEN: Cpr = Cpr {
        odd: false,
        lat: 93000,
        lon: 51372,
    };
    const ODD: Cpr = Cpr {
        odd: true,
        lat: 74158,
        lon: 50194,
    };

    #[test]
    fn number_of_longitude_zones() {
        assert_eq!(nl(0.0), 59);
        assert_eq!(nl(52.2572), 36);
        assert_eq!(nl(87.0), 2);
        assert_eq!(nl(-88.0), 1);
        assert_eq!(nl(10.47), 59);
        assert_eq!(nl(10.48), 58);
    }

    #[test]
    fn global_and_local_decoding_match_the_reference_example() {
        let (lat, lon) = global(EVEN, ODD, false).unwrap();
        assert!((lat - 52.257_202).abs() < 1e-5, "{lat}");
        assert!((lon - 3.919_372).abs() < 1e-5, "{lon}");
        let (lat, lon) = local(EVEN, 52.258, 3.918);
        assert!((lat - 52.257_202).abs() < 1e-5, "{lat}");
        assert!((lon - 3.919_372).abs() < 1e-5, "{lon}");
    }

    #[test]
    fn measures_distances() {
        let d = distance_km((0.0, 0.0), (1.0, 1.0));
        assert!((d - 157.4).abs() < 3.0, "{d}");
    }
}
