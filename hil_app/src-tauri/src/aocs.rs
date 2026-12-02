//! THEOS-2 over the TT&C station, the Rust port of `AOCS_package/Thoes2.m`.
//!
//! SGP4 gives the orbit in TEME; turning it by GMST gives it Earth-fixed.
//! The first pass above `MIN_ELEVATION_DEG` after the start is tracked:
//! roll and pitch from the nadir frame (z to Earth centre, y = -orbit
//! normal, x ~ along-track; pitch about y, then roll about x, yaw 0) that
//! point body +z at the station, with cubic Hermite slews from nadir before
//! AOS and back after LOS. The page feeds the angles to the rig as MoveTo
//! goals at their own UTC second (nodes/pass.ts), so the rig is where
//! THEOS-2 is at that moment.
//!
//! Not ported: the ECI quaternion (MATLAB's is GCRF, the rig does not use
//! it), the CSV / JSON export, the plots and the viewer.

use std::sync::Arc;
use std::time::Duration;

use rustls::pki_types::ServerName;
use serde::Serialize;
use sgp4::chrono::DateTime;
use tokio::io::{AsyncReadExt, AsyncWriteExt};
use tokio::net::TcpStream;
use tokio_rustls::TlsConnector;

const NORAD_ID: u64 = 58016;
const CELESTRAK: &str = "celestrak.org";
const CELESTRAK_PATH: &str = "/NORAD/elements/gp.php?CATNR=58016&FORMAT=tle";
const FETCH_TIMEOUT: Duration = Duration::from_secs(10);
/// built in, epoch 2026-11-03; the page sends a fresher one from CelesTrak or pasted
const TLE: [&str; 2] = [
    "1 58016U 23155A   26307.97273824  .00000416  00000-0  59540-4 0  9994",
    "2 58016  97.9066  16.9530 0001280  99.7167 260.4190 14.81633102166120",
];
const GS_LAT_DEG: f64 = 13.101491536209627;
const GS_LON_DEG: f64 = 100.9302021144367;
const GS_ALT_KM: f64 = 0.054;
const MIN_ELEVATION_DEG: f64 = 50.0;
const SLEW_S: i64 = 60;
/// nadir before the slew in and after the slew out, the rig settles there
const MARGIN_S: i64 = 60;
/// how far after the start a pass is looked for
const SEARCH_S: i64 = 7 * 86_400;

type V3 = [f64; 3];
fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}
fn cross(a: V3, b: V3) -> V3 {
    [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]]
}
fn unit(a: V3) -> V3 {
    let n = dot(a, a).sqrt();
    a.map(|x| x / n)
}

// WGS84
const A_KM: f64 = 6378.137;
const E2: f64 = (2.0 - 1.0 / 298.257223563) / 298.257223563;

fn lla_to_ecef(lat: f64, lon: f64, alt: f64) -> V3 {
    let n = A_KM / (1.0 - E2 * lat.sin().powi(2)).sqrt();
    [
        (n + alt) * lat.cos() * lon.cos(),
        (n + alt) * lat.cos() * lon.sin(),
        (n * (1.0 - E2) + alt) * lat.sin(),
    ]
}

/// geodetic lat, lon [rad], alt [km]
fn ecef_to_lla(r: V3) -> V3 {
    let p = r[0].hypot(r[1]);
    let mut lat = r[2].atan2(p * (1.0 - E2));
    let mut alt = 0.0;
    for _ in 0..5 {
        let n = A_KM / (1.0 - E2 * lat.sin().powi(2)).sqrt();
        alt = p / lat.cos() - n;
        lat = r[2].atan2(p * (1.0 - E2 * n / (n + alt)));
    }
    [lat, r[1].atan2(r[0]), alt]
}

#[derive(Serialize, Clone, Copy, PartialEq, Debug)]
#[serde(rename_all = "lowercase")]
pub enum Mode {
    Nadir,
    Slew,
    Track,
}

/// One second of the pass, angles in degrees
#[derive(Serialize, Debug)]
pub struct Sample {
    /// unix s, UTC
    t: i64,
    mode: Mode,
    roll: f64,
    pitch: f64,
    off_nadir: f64,
    /// of THEOS-2 seen from the station
    elevation: f64,
    range_km: f64,
    lat: f64,
    lon: f64,
    alt_km: f64,
}

#[derive(Serialize, Debug)]
pub struct Pass {
    /// unix s, the first and last second above MIN_ELEVATION_DEG
    aos: i64,
    los: i64,
    samples: Vec<Sample>,
    /// unix s, of the TLE used
    tle_epoch: i64,
    norad_id: u64,
}

/// Where THEOS-2 is at one second, angles in degrees
#[derive(Serialize, Debug)]
pub struct Where {
    elevation: f64,
    range_km: f64,
    lat: f64,
    lon: f64,
    alt_km: f64,
}

/// Two TLE lines from the page, None: the built-in TLE
pub type Tle = Option<[String; 2]>;

struct Orbit {
    elements: sgp4::Elements,
    constants: sgp4::Constants,
    gs: V3,
    up: V3,
}

/// THEOS-2 at one second, seen from the station
struct Look {
    elevation: f64,
    range_km: f64,
    /// the station in the nadir frame, unit
    los_body: V3,
    lla: V3,
}

fn tle_elements(line1: &str, line2: &str) -> Result<sgp4::Elements, String> {
    let elements = sgp4::Elements::from_tle(None, line1.as_bytes(), line2.as_bytes())
        .map_err(|e| format!("THEOS-2 TLE: {e}"))?;
    if elements.norad_id != NORAD_ID {
        return Err(format!(
            "TLE of NORAD {}, expected THEOS-2 ({NORAD_ID})",
            elements.norad_id
        ));
    }
    Ok(elements)
}

impl Orbit {
    fn new(tle: &Tle) -> Result<Self, String> {
        let [line1, line2] = match tle {
            Some([a, b]) => [a.trim(), b.trim()],
            None => TLE,
        };
        let elements = tle_elements(line1, line2)?;
        let constants =
            sgp4::Constants::from_elements(&elements).map_err(|e| format!("THEOS-2 TLE: {e}"))?;
        let (lat, lon) = (GS_LAT_DEG.to_radians(), GS_LON_DEG.to_radians());
        Ok(Orbit {
            elements,
            constants,
            gs: lla_to_ecef(lat, lon, GS_ALT_KM),
            up: [lat.cos() * lon.cos(), lat.cos() * lon.sin(), lat.sin()],
        })
    }

    fn look(&self, t: i64) -> Result<Look, String> {
        let time = DateTime::from_timestamp(t, 0)
            .ok_or_else(|| format!("time {t} out of range"))?
            .naive_utc();
        let minutes = self
            .elements
            .datetime_to_minutes_since_epoch(&time)
            .map_err(|e| e.to_string())?;
        let p = self.constants.propagate(minutes).map_err(|e| format!("SGP4: {e}"))?;
        // TEME -> Earth-fixed axes; the velocity stays inertial, as Thoes2.m's
        // vel_ecef + omega x r
        let gmst = sgp4::iau_epoch_to_sidereal_time(sgp4::julian_years_since_j2000(&time));
        let (s, c) = gmst.sin_cos();
        let turn = |v: V3| [c * v[0] + s * v[1], -s * v[0] + c * v[1], v[2]];
        let (r, v) = (turn(p.position), turn(p.velocity));

        let los = [self.gs[0] - r[0], self.gs[1] - r[1], self.gs[2] - r[2]];
        let range_km = dot(los, los).sqrt();
        let los = unit(los);
        // nadirDCM
        let z = unit(r.map(|x| -x));
        let y = unit(cross(z, v));
        let x = cross(y, z);
        Ok(Look {
            // the station looks up at r - gs = -los
            elevation: (-dot(los, self.up)).asin().to_degrees(),
            range_km,
            los_body: [dot(x, los), dot(y, los), dot(z, los)],
            lla: ecef_to_lla(r),
        })
    }
}

/// The first pass above MIN_ELEVATION_DEG, one sample a second. Fly needs a
/// future lead-in. Orbit also includes a pass whose tracking or recovery is underway.
fn pass_after(start: i64, tle: &Tle, require_lead_in: bool) -> Result<Pass, String> {
    let orbit = Orbit::new(tle)?;
    let above = |t: i64| Ok::<_, String>(orbit.look(t)?.elevation >= MIN_ELEVATION_DEG);
    let padding = SLEW_S + MARGIN_S;
    let mut scan = start.saturating_add(if require_lead_in { padding } else { -padding });
    let mut was = above(scan)?;
    // Recover the original AOS if the lookback lands inside a pass.
    while !require_lead_in && was {
        scan -= 1;
        was = above(scan)?;
    }
    let mut aos = None;
    for t in scan + 1..start + SEARCH_S {
        let now = above(t)?;
        if now && !was {
            aos = Some(t);
            break;
        }
        was = now;
    }
    let aos = aos.ok_or_else(|| {
        format!("no THEOS-2 pass above {MIN_ELEVATION_DEG}° within {} days", SEARCH_S / 86_400)
    })?;
    let mut los = aos;
    while above(los + 1)? {
        los += 1;
    }

    let first = aos - padding;
    let mut samples = (first..=los + padding)
        .map(|t| {
            let look = orbit.look(t)?;
            let tracking = (aos..=los).contains(&t);
            let b = look.los_body;
            Ok(Sample {
                t,
                mode: if tracking { Mode::Track } else { Mode::Nadir },
                roll: if tracking { (-b[1]).asin().to_degrees() } else { 0.0 },
                pitch: if tracking { b[0].atan2(b[2]).to_degrees() } else { 0.0 },
                off_nadir: 0.0,
                elevation: look.elevation,
                range_km: look.range_km,
                lat: look.lla[0].to_degrees(),
                lon: look.lla[1].to_degrees(),
                alt_km: look.lla[2],
            })
        })
        .collect::<Result<Vec<_>, String>>()?;

    // Hermite slews: the angle and rate at AOS / LOS, 0 and 0 at nadir.
    // Rates as MATLAB's gradient: one-sided at the ends of the pass.
    let k_aos = (aos - first) as usize;
    let k_los = (los - first) as usize;
    let rate = |k0: usize, k1: usize, f: fn(&Sample) -> f64| {
        if aos == los {
            0.0
        } else {
            f(&samples[k1]) - f(&samples[k0])
        }
    };
    let roll = |s: &Sample| s.roll;
    let pitch = |s: &Sample| s.pitch;
    let (d_roll_in, d_pitch_in) = (rate(k_aos, k_aos + 1, roll), rate(k_aos, k_aos + 1, pitch));
    let (d_roll_out, d_pitch_out) = (rate(k_los - 1, k_los, roll), rate(k_los - 1, k_los, pitch));
    let (roll_in, pitch_in) = (samples[k_aos].roll, samples[k_aos].pitch);
    let (roll_out, pitch_out) = (samples[k_los].roll, samples[k_los].pitch);
    let slew = SLEW_S as f64;
    for k in 1..=SLEW_S as usize {
        // in: s = 0 .. 59/60 before AOS
        let s = (SLEW_S as usize - k) as f64 / slew;
        let h = |p: f64, dp: f64| (3.0 * s * s - 2.0 * s.powi(3)) * p + (s.powi(3) - s * s) * slew * dp;
        let sample = &mut samples[k_aos - k];
        sample.mode = Mode::Slew;
        (sample.roll, sample.pitch) = (h(roll_in, d_roll_in), h(pitch_in, d_pitch_in));
        // out: s = 1/60 .. 1 after LOS
        let s = k as f64 / slew;
        let h = |p: f64, dp: f64| {
            (2.0 * s.powi(3) - 3.0 * s * s + 1.0) * p + (s.powi(3) - 2.0 * s * s + s) * slew * dp
        };
        let sample = &mut samples[k_los + k];
        sample.mode = Mode::Slew;
        (sample.roll, sample.pitch) = (h(roll_out, d_roll_out), h(pitch_out, d_pitch_out));
    }
    for s in &mut samples {
        s.off_nadir = (s.roll.to_radians().cos() * s.pitch.to_radians().cos())
            .acos()
            .to_degrees();
    }
    Ok(Pass {
        aos,
        los,
        samples,
        tle_epoch: orbit.elements.datetime.and_utc().timestamp(),
        norad_id: orbit.elements.norad_id,
    })
}

/// GET https://host/path. HTTP/1.0: the body is plain to the close, no chunks.
async fn https_get(host: &str, path: &str) -> Result<String, String> {
    let roots = rustls::RootCertStore {
        roots: webpki_roots::TLS_SERVER_ROOTS.to_vec(),
    };
    let config = rustls::ClientConfig::builder_with_provider(Arc::new(
        rustls::crypto::ring::default_provider(),
    ))
    .with_safe_default_protocol_versions()
    .map_err(|e| e.to_string())?
    .with_root_certificates(roots)
    .with_no_client_auth();
    let name = ServerName::try_from(host.to_owned()).map_err(|e| e.to_string())?;
    let tcp = TcpStream::connect((host, 443)).await.map_err(|e| e.to_string())?;
    let mut tls = TlsConnector::from(Arc::new(config))
        .connect(name, tcp)
        .await
        .map_err(|e| e.to_string())?;
    let request =
        format!("GET {path} HTTP/1.0\r\nHost: {host}\r\nUser-Agent: hil-app\r\nConnection: close\r\n\r\n");
    tls.write_all(request.as_bytes()).await.map_err(|e| e.to_string())?;
    let mut raw = Vec::new();
    // some servers close without TLS close_notify; the TLE checksums catch a cut body
    if let Err(e) = tls.read_to_end(&mut raw).await {
        if e.kind() != std::io::ErrorKind::UnexpectedEof || raw.is_empty() {
            return Err(e.to_string());
        }
    }
    let text = String::from_utf8_lossy(&raw);
    let (head, body) = text.split_once("\r\n\r\n").ok_or("no HTTP reply")?;
    let status = head.lines().next().unwrap_or_default();
    if status.split_whitespace().nth(1) != Some("200") {
        return Err(format!("answered {status}"));
    }
    Ok(body.to_owned())
}

/// THEOS-2's two TLE lines out of a CelesTrak reply, checksums checked
fn parse_tle(body: &str) -> Result<[String; 2], String> {
    let line = |n: &str| {
        body.lines()
            .map(str::trim)
            .find(|l| l.starts_with(n))
            .map(str::to_owned)
            .ok_or_else(|| format!("no TLE in the reply: {}", body.trim()))
    };
    let tle = [line("1 ")?, line("2 ")?];
    tle_elements(&tle[0], &tle[1])?;
    Ok(tle)
}

/// The newest THEOS-2 TLE from CelesTrak. CelesTrak blocks clients that
/// fetch the same data often: the page fetches at most every 2 hours.
#[tauri::command]
pub async fn theos2_fetch_tle() -> Result<[String; 2], String> {
    let body = tokio::time::timeout(FETCH_TIMEOUT, https_get(CELESTRAK, CELESTRAK_PATH))
        .await
        .map_err(|_| format!("CelesTrak did not answer in {} s", FETCH_TIMEOUT.as_secs()))?
        .map_err(|e| format!("CelesTrak: {e}"))?;
    parse_tle(&body).map_err(|e| format!("CelesTrak: {e}"))
}

/// The pass for the page; the search runs off the main thread
#[tauri::command]
pub async fn theos2_pass(start: i64, tle: Tle, require_lead_in: bool) -> Result<Pass, String> {
    tauri::async_runtime::spawn_blocking(move || pass_after(start, &tle, require_lead_in))
        .await
        .map_err(|e| e.to_string())?
}

impl From<Look> for Where {
    fn from(look: Look) -> Self {
        Where {
            elevation: look.elevation,
            range_km: look.range_km,
            lat: look.lla[0].to_degrees(),
            lon: look.lla[1].to_degrees(),
            alt_km: look.lla[2],
        }
    }
}

/// Where THEOS-2 is at `t` (unix s), seen from the station
#[tauri::command]
pub fn theos2_where(t: i64, tle: Tle) -> Result<Where, String> {
    Ok(Orbit::new(&tle)?.look(t)?.into())
}

/// Most points `theos2_track` gives at once
const TRACK_MAX: i64 = 5000;

/// Where THEOS-2 is from `start` to `end` (unix s) every `step` s, for the globe
#[tauri::command]
pub fn theos2_track(start: i64, end: i64, step: i64, tle: Tle) -> Result<Vec<Where>, String> {
    if step <= 0 || end < start || (end - start) / step >= TRACK_MAX {
        return Err(format!("track: need step > 0, end >= start, under {TRACK_MAX} points"));
    }
    let orbit = Orbit::new(&tle)?;
    (start..=end)
        .step_by(step as usize)
        .map(|t| Ok(orbit.look(t)?.into()))
        .collect()
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Thoes2.m's own output for its scenario (start 2026-11-04 15:30 UTC)
    const MATLAB: &str = include_str!("../../../AOCS_package/HIL_export/theos2_attitude_cmd.csv");

    #[test]
    fn matches_thoes2_m() {
        let start = DateTime::parse_from_rfc3339("2026-11-04T15:30:00Z").unwrap().timestamp();
        let pass = pass_after(start, &None, true).unwrap();
        assert_eq!(pass.norad_id, 58016);
        let rows: Vec<Vec<f64>> = MATLAB
            .lines()
            .skip(1)
            .map(|l| l.split(',').skip(1).map(|x| x.parse().unwrap()).collect())
            .collect();
        // t_s, mode, roll, pitch, yaw, off_nadir
        let tracked: Vec<f64> = rows.iter().filter(|r| r[1] == 2.0).map(|r| r[0]).collect();
        assert_eq!(pass.aos - start, tracked[0] as i64, "AOS");
        assert_eq!(pass.los - start, *tracked.last().unwrap() as i64, "LOS");
        let mut worst = 0.0f64;
        for s in &pass.samples {
            let row = &rows[(s.t - start) as usize];
            assert_eq!(row[0] as i64, s.t - start);
            let mode = match s.mode {
                Mode::Nadir => 0.0,
                Mode::Slew => 1.0,
                Mode::Track => 2.0,
            };
            assert_eq!(row[1], mode, "mode at t_s {}", row[0]);
            for (mine, theirs) in [(s.roll, row[2]), (s.pitch, row[3]), (s.off_nadir, row[5])] {
                worst = worst.max((mine - theirs).abs());
            }
        }
        assert!(worst < 0.01, "worst roll/pitch/off-nadir difference {worst}°");
        assert!(pass.samples.iter().all(|s| s.alt_km > 600.0 && s.alt_km < 660.0));
    }

    #[test]
    fn pasted_tle_is_checked() {
        let tle = Some(TLE.map(String::from));
        let at = theos2_where(1_793_806_553, tle).unwrap(); // the MATLAB AOS, 15:35:53
        assert!((at.elevation - 50.0).abs() < 0.5, "{at:?}");
        let mut bad = TLE.map(String::from);
        bad[0].replace_range(68..69, "0"); // checksum digit
        assert!(theos2_where(0, Some(bad)).is_err());
        let mut other = TLE.map(String::from);
        // Replace 58016 with 58007, keeping both checksums valid.
        for line in &mut other {
            line.replace_range(2..7, "58007");
        }
        assert!(theos2_where(0, Some(other))
            .unwrap_err()
            .contains("NORAD 58007"));
    }

    #[test]
    fn flying_requires_the_whole_lead_in() {
        let aos = 1_793_806_553;
        let first = aos - SLEW_S - MARGIN_S;
        let just_in_time = pass_after(first - 1, &None, true).unwrap();
        assert_eq!(just_in_time.samples[0].t, first);
        assert_eq!(pass_after(first, &None, false).unwrap().aos, aos);
        let later = pass_after(first, &None, true).unwrap();
        assert!(later.aos > aos && later.samples[0].t > first);
    }

    #[test]
    fn orbit_recovers_the_pass_in_progress_and_its_slew_out() {
        let aos = 1_793_806_553;
        let active = pass_after(aos, &None, false).unwrap();
        assert_eq!(active.aos, aos);
        let recovery = pass_after(active.los + 1, &None, false).unwrap();
        assert_eq!(recovery.aos, aos);
        let i = (recovery.los + 1 - recovery.samples[0].t) as usize;
        assert_eq!(recovery.samples[i].mode, Mode::Slew);
        let end = recovery.samples.last().unwrap().t;
        assert_eq!(pass_after(end, &None, false).unwrap().aos, aos);
        assert!(pass_after(end + 1, &None, false).unwrap().aos > aos);
    }

    #[test]
    fn track_is_the_orbit() {
        let track = theos2_track(1_793_806_553, 1_793_806_553 + 5832, 6, None).unwrap();
        assert_eq!(track.len(), 973);
        // one period later the sub-satellite latitude is back, the Earth turned under it
        let (a, b) = (&track[0], track.last().unwrap());
        assert!((a.lat - b.lat).abs() < 0.5, "{a:?} {b:?}");
        assert!(theos2_track(0, 10, 0, None).is_err());
        assert!(theos2_track(0, 1_000_000, 1, None).is_err());
    }

    #[test]
    fn celestrak_reply_is_parsed() {
        let reply = format!("THEOS-2                 \r\n{}\r\n{}\r\n", TLE[0], TLE[1]);
        assert_eq!(parse_tle(&reply).unwrap(), TLE.map(String::from));
        assert!(parse_tle("No GP data found").is_err());
        let other = "1 25544U 98067A   26307.50000000  .00016717  00000-0  10270-3 0  9005\n\
                     2 25544  51.6416 247.4627 0006703 130.5360 325.0288 15.72125391563537";
        assert!(parse_tle(other).is_err(), "only THEOS-2 (or a bad checksum)");
    }

    /// needs the internet and CelesTrak: cargo test celestrak_live -- --ignored
    #[tokio::test]
    #[ignore]
    async fn celestrak_live() {
        let tle = theos2_fetch_tle().await.unwrap();
        assert!(tle[0].starts_with("1 58016"));
    }
}
