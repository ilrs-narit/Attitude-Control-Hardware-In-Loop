//! The hardware node: its three telemetry streams, and the mass stop of
//! STOP ALL. A value the node could not read (a VESC that did not answer)
//! is NaN, which reaches the page as null.

use std::time::Instant;

use serde::Serialize;
use tauri::ipc::Channel;
use tauri::State;
use tonic::Streaming;

use crate::link::gate::{Gate, SHOW_PERIOD};
use crate::link::{Rig, COMMAND_TIMEOUT};
use crate::pb::hardware::{
    AttitudeSubscribeRequest, MassDistSubscribeRequest, MassStopCommand, RwTeleSubscribeRequest,
};
use crate::status_text;

/// Sends `stream` to the page at SHOW_PERIOD until it ends, then returns why
async fn forward<M, O: Serialize + Clone>(
    mut stream: Streaming<M>,
    out: Channel<O>,
    shown: impl Fn(M) -> O,
) -> Result<(), String> {
    let mut gate = Gate::new(SHOW_PERIOD);
    while let Some(m) = stream.message().await.map_err(status_text)? {
        if gate.pass(Instant::now(), ()) && out.send(shown(m)).is_err() {
            return Ok(()); // the page is gone
        }
    }
    Err("stream ended".into())
}

/// rad and rad/s
#[derive(Serialize, Clone)]
pub struct Attitude {
    seq: u64,
    roll: f64,
    pitch: f64,
    yaw: f64,
    x_rate: f64,
    y_rate: f64,
    z_rate: f64,
}

#[tauri::command]
pub async fn watch_attitude(rig: State<'_, Rig>, on_data: Channel<Attitude>) -> Result<(), String> {
    let stream = rig
        .hw()
        .await?
        .subscribe_attitude(AttitudeSubscribeRequest {})
        .await
        .map_err(status_text)?
        .into_inner();
    forward(stream, on_data, |a| Attitude {
        seq: a.header.map_or(0, |h| h.seq),
        roll: a.roll,
        pitch: a.pitch,
        yaw: a.yaw,
        x_rate: a.x_rate,
        y_rate: a.y_rate,
        z_rate: a.z_rate,
    })
    .await
}

/// The 4 wheels, motors[0] is wheel 1: rpm, W, V, Nm
#[derive(Serialize, Clone)]
pub struct Wheels {
    seq: u64,
    rpm: Vec<f64>,
    power: Vec<f64>,
    vin: Vec<f64>,
    torque: Vec<f64>,
}

#[tauri::command]
pub async fn watch_wheels(rig: State<'_, Rig>, on_data: Channel<Wheels>) -> Result<(), String> {
    let stream = rig
        .hw()
        .await?
        .subscribe_rw_tele(RwTeleSubscribeRequest {})
        .await
        .map_err(status_text)?
        .into_inner();
    forward(stream, on_data, |t| Wheels {
        seq: t.header.map_or(0, |h| h.seq),
        rpm: t.motors.iter().map(|m| m.rpm).collect(),
        power: t.motors.iter().map(|m| m.power).collect(),
        vin: t.motors.iter().map(|m| m.vin).collect(),
        torque: t.motors.iter().map(|m| m.torque).collect(),
    })
    .await
}

/// m, masses 1-4
#[derive(Serialize, Clone)]
pub struct Masses {
    seq: u64,
    position: [f64; 4],
}

#[tauri::command]
pub async fn watch_masses(rig: State<'_, Rig>, on_data: Channel<Masses>) -> Result<(), String> {
    let stream = rig
        .hw()
        .await?
        .subscribe_mass_dist(MassDistSubscribeRequest {})
        .await
        .map_err(status_text)?
        .into_inner();
    forward(stream, on_data, |m| Masses {
        seq: m.header.map_or(0, |h| h.seq),
        position: [m.dist_one, m.dist_two, m.dist_three, m.dist_four],
    })
    .await
}

/// All 4 masses stop at once (motor_id 0, acc 0), for STOP ALL
pub async fn stop_masses(rig: &Rig) -> Result<String, String> {
    let mut hw = rig.hw().await.map_err(|e| format!("masses: {e}"))?;
    match tokio::time::timeout(COMMAND_TIMEOUT, hw.mass_stop(MassStopCommand::default())).await {
        Ok(Ok(_)) => Ok("masses stopped".into()),
        Ok(Err(e)) => Err(format!("masses: {}", status_text(e))),
        Err(_) => Err("masses: no answer in 2 s".into()),
    }
}
