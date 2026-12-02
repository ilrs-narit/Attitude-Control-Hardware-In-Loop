//! The Record button: a CSV of attitude, motor power, body torque and the
//! RW setpoint.
//!
//! One row per Attitude message (200 Hz, not thinned like the page streams)
//! with the newest wheel telemetry and RW status. A value older than
//! MAX_AGE, or one the node could not read, is NaN. The setpoint is the last
//! Hover or MoveTo this app sent that the node took (the RW status has no
//! setpoint), written while the status is HOVER or MOVETO, NaN otherwise.

use std::fs::{self, File, OpenOptions};
use std::io::{BufWriter, Write};
use std::path::PathBuf;
use std::sync::atomic::{AtomicBool, AtomicU64, Ordering};
use std::sync::{Arc, Mutex};
use std::time::{Duration, Instant};

use serde::Serialize;
use tauri::async_runtime::{self, JoinHandle};
use tauri::{AppHandle, Manager, State};
use tonic::Streaming;

use crate::link::Rig;
use crate::pb::hardware::{Attitude, AttitudeSubscribeRequest, RwTele, RwTeleSubscribeRequest};
use crate::pb::rw::{RwController, RwState, RwStatus, RwStatusRequest};
use crate::status_text;

const MAX_AGE: Duration = Duration::from_millis(500);
const STOP_POLL: Duration = Duration::from_millis(200);
const FLUSH_ROWS: u64 = 200;
const MAX_NAME: usize = 80;
/// `name_1` .. `name_999` are tried when `name.csv` exists
const MAX_SUFFIX: u32 = 999;
const HEADER: &str = "t_rig_s,seq,roll_deg,pitch_deg,yaw_deg,x_rate_dps,y_rate_dps,z_rate_dps,\
q_w,q_x,q_y,q_z,rw_state,rw_controller,\
motor1_power_W,motor2_power_W,motor3_power_W,motor4_power_W,\
body_torque_cmd_x_Nm,body_torque_cmd_y_Nm,body_torque_cmd_z_Nm,\
body_torque_meas_x_Nm,body_torque_meas_y_Nm,body_torque_meas_z_Nm,\
setpoint_roll_deg,setpoint_pitch_deg,setpoint_yaw_deg";

type Newest<M> = Arc<Mutex<Option<(Instant, M)>>>;

#[derive(Default)]
struct Shared {
    stop: AtomicBool,
    done: AtomicBool,
    rows: AtomicU64,
    error: Mutex<String>,
}

struct Active {
    path: PathBuf,
    shared: Arc<Shared>,
    task: JoinHandle<()>,
}

/// The recording of this app, at most one
#[derive(Default)]
pub struct Recorder(Mutex<Option<Active>>);

#[derive(Serialize)]
pub struct RecordInfo {
    recording: bool,
    path: String,
    rows: u64,
    error: String,
}

impl Active {
    fn info(&self) -> RecordInfo {
        RecordInfo {
            recording: !self.shared.done.load(Ordering::Acquire),
            path: self.path.display().to_string(),
            rows: self.shared.rows.load(Ordering::Acquire),
            error: self.shared.error.lock().unwrap().clone(),
        }
    }
}

fn fresh<M>(newest: &Option<(Instant, M)>, now: Instant) -> Option<&M> {
    newest
        .as_ref()
        .filter(|(at, _)| now.duration_since(*at) <= MAX_AGE)
        .map(|(_, m)| m)
}

fn csv(values: impl IntoIterator<Item = f64>) -> String {
    values
        .into_iter()
        .map(|v| v.to_string())
        .collect::<Vec<_>>()
        .join(",")
}

fn row(
    a: &Attitude,
    tele: Option<&RwTele>,
    rw: Option<&RwStatus>,
    setpoint: Option<[f64; 3]>,
) -> String {
    let header = a.header.as_ref();
    let t = header
        .and_then(|h| h.stamp.as_ref())
        .map_or(f64::NAN, |s| s.seconds as f64 + f64::from(s.nanos) / 1e9);
    let deg = f64::to_degrees;
    let attitude = csv([
        deg(a.roll),
        deg(a.pitch),
        deg(a.yaw),
        deg(a.x_rate),
        deg(a.y_rate),
        deg(a.z_rate),
        a.q_w,
        a.q_x,
        a.q_y,
        a.q_z,
    ]);
    let mut power = [f64::NAN; 4];
    if let Some(t) = tele.filter(|t| t.motors.len() == 4) {
        for m in &t.motors {
            if (1..=4).contains(&m.motor_id) {
                power[m.motor_id as usize - 1] = m.power;
            }
        }
    }
    let (state, controller, command, measured) =
        rw.map_or(("", "", [f64::NAN; 3], [f64::NAN; 3]), |s| {
            let measured = <[f64; 3]>::try_from(s.measured_torque.as_slice());
            (
                RwState::try_from(s.state).map_or("?", |v| match v {
                    RwState::RwStop => "STOP",
                    RwState::RwHover => "HOVER",
                    RwState::RwMoveto => "MOVETO",
                    RwState::RwManual => "MANUAL",
                }),
                RwController::try_from(s.controller).map_or("?", |v| match v {
                    RwController::RwPd => "PD",
                    RwController::RwLqr => "LQR",
                    RwController::RwMpc => "MPC",
                    RwController::RwExmpc => "exMPC",
                    RwController::RwSdre => "SDRE",
                    RwController::RwNmpc => "NMPC",
                }),
                [s.torque_x, s.torque_y, s.torque_z],
                measured.unwrap_or([f64::NAN; 3]),
            )
        });
    let tracking = matches!(state, "HOVER" | "MOVETO");
    let setpoint = setpoint
        .filter(|_| tracking)
        .map_or([f64::NAN; 3], |s| s.map(deg));
    format!(
        "{t:.6},{},{attitude},{state},{controller},{},{},{},{}",
        header.map_or(0, |h| h.seq),
        csv(power),
        csv(command),
        csv(measured),
        csv(setpoint),
    )
}

fn keep<M: Send + 'static>(mut stream: Streaming<M>, newest: Newest<M>) -> JoinHandle<()> {
    async_runtime::spawn(async move {
        while let Ok(Some(m)) = stream.message().await {
            *newest.lock().unwrap() = Some((Instant::now(), m));
        }
    })
}

async fn write_rows(
    mut attitude: Streaming<Attitude>,
    tele: Newest<RwTele>,
    rw: Newest<RwStatus>,
    setpoint: Arc<Mutex<Option<[f64; 3]>>>,
    file: &mut BufWriter<File>,
    shared: &Shared,
) -> Result<(), String> {
    while !shared.stop.load(Ordering::Acquire) {
        let message = match tokio::time::timeout(STOP_POLL, attitude.message()).await {
            Err(_) => continue, // no message yet, look at the stop flag again
            Ok(message) => message.map_err(status_text)?,
        };
        let Some(a) = message else {
            return Err("attitude stream ended".into());
        };
        let now = Instant::now();
        let line = {
            let tele = tele.lock().unwrap();
            let rw = rw.lock().unwrap();
            let setpoint = *setpoint.lock().unwrap();
            row(&a, fresh(&tele, now), fresh(&rw, now), setpoint)
        };
        writeln!(file, "{line}").map_err(|e| e.to_string())?;
        let rows = shared.rows.fetch_add(1, Ordering::AcqRel) + 1;
        if rows.is_multiple_of(FLUSH_ROWS) {
            file.flush().map_err(|e| e.to_string())?;
        }
    }
    Ok(())
}

fn directory(app: &AppHandle) -> Result<PathBuf, String> {
    #[cfg(mobile)]
    let base = app.path().app_data_dir();
    #[cfg(not(mobile))]
    let base = app.path().document_dir();
    let dir = base.map_err(|e| e.to_string())?.join("HIL_recordings");
    fs::create_dir_all(&dir).map_err(|e| format!("{}: {e}", dir.display()))?;
    Ok(dir)
}

fn valid_stamp(stamp: &str) -> bool {
    !stamp.is_empty()
        && stamp.len() <= 32
        && stamp
            .chars()
            .all(|c| c.is_ascii_digit() || c == '-' || c == '_')
}

/// The operator's file name without `.csv`: letters, digits, space, `-`, `_`
/// and `.`, not starting with `.` so it stays a plain file in the folder
fn clean_name(name: &str) -> Result<String, String> {
    let name = name.trim();
    let name = name
        .strip_suffix(".csv")
        .or_else(|| name.strip_suffix(".CSV"))
        .unwrap_or(name)
        .trim();
    let allowed = |c: char| c.is_alphanumeric() || matches!(c, ' ' | '-' | '_' | '.');
    if name.is_empty()
        || name.starts_with('.')
        || name.chars().count() > MAX_NAME
        || !name.chars().all(allowed)
    {
        return Err(format!(
            "Record: file name \"{name}\" not allowed. Use up to {MAX_NAME} letters, digits, spaces, - _ ."
        ));
    }
    Ok(name.to_string())
}

/// Creates `base.csv`, or `base_1.csv`, `base_2.csv`, .. when it exists; never overwrites
fn create_unique(dir: &std::path::Path, base: &str) -> Result<(PathBuf, File), String> {
    for k in 0..=MAX_SUFFIX {
        let path = match k {
            0 => dir.join(format!("{base}.csv")),
            _ => dir.join(format!("{base}_{k}.csv")),
        };
        match OpenOptions::new().write(true).create_new(true).open(&path) {
            Ok(file) => return Ok((path, file)),
            Err(e) if e.kind() == std::io::ErrorKind::AlreadyExists => continue,
            Err(e) => return Err(format!("{}: {e}", path.display())),
        }
    }
    Err(format!(
        "Record: {base}.csv to {base}_{MAX_SUFFIX}.csv all exist, pick another name"
    ))
}

/// Starts a recording; `stamp` is the page's local time, for the default file
/// name, and `name` the operator's file name when one was typed
#[tauri::command]
pub async fn record_start(
    app: AppHandle,
    rig: State<'_, Rig>,
    recorder: State<'_, Recorder>,
    stamp: String,
    name: Option<String>,
) -> Result<RecordInfo, String> {
    if !valid_stamp(&stamp) {
        return Err("Record: invalid file time".into());
    }
    let base = match name.as_deref().map(str::trim) {
        Some(typed) if !typed.is_empty() => clean_name(typed)?,
        _ => format!("hil_{stamp}"),
    };
    if let Some(active) = recorder.0.lock().unwrap().as_ref() {
        if !active.shared.done.load(Ordering::Acquire) {
            return Err("Already recording".into());
        }
    }
    let mut hw = rig.hw().await?;
    let attitude = hw
        .subscribe_attitude(AttitudeSubscribeRequest {})
        .await
        .map_err(status_text)?
        .into_inner();
    let wheels = hw
        .subscribe_rw_tele(RwTeleSubscribeRequest {})
        .await
        .map_err(status_text)?
        .into_inner();
    let status = rig
        .rw()
        .await?
        .subscribe_status(RwStatusRequest {})
        .await
        .map_err(status_text)?
        .into_inner();

    let (path, created) = create_unique(&directory(&app)?, &base)?;
    let mut file = BufWriter::new(created);
    writeln!(file, "{HEADER}").map_err(|e| e.to_string())?;

    let shared = Arc::new(Shared::default());
    let flag = shared.clone();
    let setpoint = rig.rw_setpoint.clone();
    let task = async_runtime::spawn(async move {
        let tele: Newest<RwTele> = Arc::default();
        let rw: Newest<RwStatus> = Arc::default();
        let readers = [keep(wheels, tele.clone()), keep(status, rw.clone())];
        let mut result = write_rows(attitude, tele, rw, setpoint, &mut file, &flag).await;
        for reader in readers {
            reader.abort();
        }
        if let Err(e) = file.flush() {
            result = result.and(Err(e.to_string()));
        }
        if let Err(e) = result {
            *flag.error.lock().unwrap() = e;
        }
        flag.done.store(true, Ordering::Release);
    });
    let active = Active { path, shared, task };
    let info = active.info();
    *recorder.0.lock().unwrap() = Some(active);
    Ok(info)
}

/// Ends the recording and closes its file
#[tauri::command]
pub async fn record_stop(recorder: State<'_, Recorder>) -> Result<RecordInfo, String> {
    let active = recorder.0.lock().unwrap().take();
    let Some(active) = active else {
        return Err("Not recording".into());
    };
    active.shared.stop.store(true, Ordering::Release);
    let path = active.path.display().to_string();
    let shared = active.shared.clone();
    active.task.await.map_err(|e| e.to_string())?;
    let rows = shared.rows.load(Ordering::Acquire);
    let error = shared.error.lock().unwrap().clone();
    Ok(RecordInfo {
        recording: false,
        path,
        rows,
        error,
    })
}

#[tauri::command]
pub fn record_status(recorder: State<'_, Recorder>) -> Option<RecordInfo> {
    recorder.0.lock().unwrap().as_ref().map(Active::info)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::pb::hardware::RwMotor;

    #[test]
    fn a_row_has_every_column_and_power_by_motor() {
        let a = Attitude {
            roll: std::f64::consts::PI,
            q_w: 1.0,
            ..Default::default()
        };
        let motors = [4, 2, 3, 1]
            .map(|motor_id| RwMotor {
                motor_id,
                power: f64::from(motor_id) * 10.0,
                ..Default::default()
            })
            .to_vec();
        let tele = RwTele {
            header: None,
            motors,
        };
        let rw = RwStatus {
            state: RwState::RwHover as i32,
            controller: RwController::RwNmpc as i32,
            torque_z: -0.01,
            measured_torque: vec![0.1, 0.2, 0.3],
            ..Default::default()
        };
        let line = row(&a, Some(&tele), Some(&rw), Some([0.1, -0.2, 0.0]));
        let cells: Vec<_> = line.split(',').collect();
        let names: Vec<_> = HEADER.split(',').collect();
        assert_eq!(cells.len(), names.len());
        let cell = |name: &str| cells[names.iter().position(|n| *n == name).unwrap()];
        assert_eq!(cell("roll_deg"), "180");
        assert_eq!((cell("rw_state"), cell("rw_controller")), ("HOVER", "NMPC"));
        assert_eq!(cell("motor1_power_W"), "10");
        assert_eq!(cell("motor4_power_W"), "40");
        assert_eq!(cell("body_torque_cmd_z_Nm"), "-0.01");
        assert_eq!(cell("body_torque_meas_y_Nm"), "0.2");
        assert_eq!(cell("setpoint_roll_deg"), 0.1f64.to_degrees().to_string());
        assert_eq!(
            cell("setpoint_pitch_deg"),
            (-0.2f64).to_degrees().to_string()
        );
        assert_eq!(cell("setpoint_yaw_deg"), "0");
    }

    #[test]
    fn the_setpoint_is_written_only_while_hover_or_moveto_runs() {
        let names: Vec<_> = HEADER.split(',').collect();
        let roll = names
            .iter()
            .position(|n| *n == "setpoint_roll_deg")
            .unwrap();
        let status = |state: RwState| RwStatus {
            state: state as i32,
            ..Default::default()
        };
        let cell = |rw: Option<&RwStatus>, setpoint| {
            row(&Attitude::default(), None, rw, setpoint)
                .split(',')
                .nth(roll)
                .unwrap()
                .to_owned()
        };
        let moving = status(RwState::RwMoveto);
        assert_eq!(
            cell(Some(&moving), Some([std::f64::consts::FRAC_PI_2, 0.0, 0.0])),
            "90"
        );
        assert_eq!(cell(Some(&moving), None), "NaN");
        for idle in [RwState::RwStop, RwState::RwManual] {
            assert_eq!(
                cell(Some(&status(idle)), Some([0.1, 0.0, 0.0])),
                "NaN",
                "{idle:?}"
            );
        }
        assert_eq!(cell(None, Some([0.1, 0.0, 0.0])), "NaN", "no fresh status");
    }

    #[test]
    fn missing_streams_are_nan_and_stamps_cannot_leave_the_folder() {
        let line = row(&Attitude::default(), None, None, None);
        assert_eq!(line.split(',').count(), HEADER.split(',').count());
        assert!(line.contains("NaN"));
        assert!(valid_stamp("2026-11-24_090102"));
        for bad in ["", "../x", "a/b", "x.csv"] {
            assert!(!valid_stamp(bad));
        }
    }

    #[test]
    fn typed_names_stay_in_the_folder() {
        assert_eq!(clean_name(" step 10deg.csv ").unwrap(), "step 10deg");
        assert_eq!(clean_name("NMPC_run-2.v1").unwrap(), "NMPC_run-2.v1");
        assert_eq!(clean_name("ทดสอบ").unwrap(), "ทดสอบ");
        for bad in [
            "",
            ".csv",
            "../x",
            "a/b",
            "a\\b",
            ".hidden",
            "x:y",
            &"a".repeat(MAX_NAME + 1),
        ] {
            assert!(clean_name(bad).is_err(), "{bad:?}");
        }
    }

    #[test]
    fn a_taken_name_gets_the_next_number() {
        let dir = std::env::temp_dir().join(format!("hil-record-test-{}", std::process::id()));
        fs::create_dir_all(&dir).unwrap();
        let names: Vec<_> = (0..3)
            .map(|_| create_unique(&dir, "run").unwrap().0)
            .map(|p| p.file_name().unwrap().to_string_lossy().into_owned())
            .collect();
        assert_eq!(names, ["run.csv", "run_1.csv", "run_2.csv"]);
        fs::remove_file(dir.join("run_1.csv")).unwrap();
        let again = create_unique(&dir, "run").unwrap().0;
        assert_eq!(
            again.file_name().unwrap(),
            "run_1.csv",
            "a freed number is reused"
        );
        fs::remove_dir_all(&dir).unwrap();
    }
}
