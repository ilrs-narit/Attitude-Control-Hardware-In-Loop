//! The hardware node: its three telemetry streams, and the mass stop of
//! STOP ALL. A value the node could not read (a VESC that did not answer)
//! is NaN, which reaches the page as null.

use std::time::Instant;

use serde::{Deserialize, Serialize};
use tauri::ipc::Channel;
use tauri::{AppHandle, Manager, State};
use tonic::Streaming;

use crate::link::gate::{Gate, SHOW_PERIOD};
use crate::link::{Rig, COMMAND_TIMEOUT};
use crate::pb::hardware::{
    AttitudeSubscribeRequest, MassDistSubscribeRequest, MassStopCommand, RwTeleSubscribeRequest,
};
use crate::status_text;

/// Sends `stream` to the page at SHOW_PERIOD until it ends, then returns why
pub(super) async fn forward<M, O: Serialize + Clone>(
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
    *rig.mass_alive.lock().unwrap() = None;
    if let Some(task) = rig.mass_task.lock().unwrap().take() {
        task.abort();
    }
    let mut hw = rig.hw().await.map_err(|e| format!("masses: {e}"))?;
    match tokio::time::timeout(COMMAND_TIMEOUT, hw.mass_stop(MassStopCommand::default())).await {
        Ok(Ok(_)) => Ok("masses stopped".into()),
        Ok(Err(e)) => Err(format!("masses: {}", status_text(e))),
        Err(_) => Err("masses: no answer in 2 s".into()),
    }
}

#[derive(Deserialize)]
pub struct MassMove {
    motor: u32,
    relative: bool,
    position: f64,
    speed: u32,
    acc: u32,
}

impl MassMove {
    fn validate(&self) -> Result<(), String> {
        if !(1..=4).contains(&self.motor) || self.speed > 3000 || self.acc > 255 {
            return Err("Mass move: motor 1–4, speed 0–3000, acceleration 0–255".into());
        }
        if !self.position.is_finite()
            || self.position.abs() > 0.495
            || (!self.relative && self.position < 0.0)
        {
            return Err("Mass target must stay within the calibrated 0–495 mm rail".into());
        }
        Ok(())
    }
}

#[tauri::command]
pub fn mass_alive(rig: State<'_, Rig>) {
    let mut alive = rig.mass_alive.lock().unwrap();
    if alive.is_some() {
        *alive = Some(Instant::now());
    }
}

#[tauri::command]
pub async fn mass_move(app: AppHandle, rig: State<'_, Rig>, goal: MassMove) -> Result<(), String> {
    use crate::pb::hardware::{MassKeepaliveCommand, MassPositionCommand, MassRelativeCommand};
    goal.validate()?;
    crate::nodes::amb::stop(&rig).await?;
    let mut hw = rig.hw().await?;
    tokio::time::timeout(COMMAND_TIMEOUT, hw.mass_keepalive(MassKeepaliveCommand {}))
        .await
        .map_err(|_| "mass keepalive timed out")?
        .map_err(status_text)?;
    *rig.mass_alive.lock().unwrap() = Some(Instant::now());
    if let Some(task) = rig.mass_task.lock().unwrap().take() {
        task.abort();
    }
    let task = tauri::async_runtime::spawn(async move {
        let rig = app.state::<Rig>();
        loop {
            tokio::time::sleep(std::time::Duration::from_millis(100)).await;
            let alive = *rig.mass_alive.lock().unwrap();
            let Some(alive) = alive else {
                return;
            };
            let Ok(mut hw) = rig.hw().await else {
                return;
            };
            if alive.elapsed() > std::time::Duration::from_millis(300) {
                *rig.mass_alive.lock().unwrap() = None;
                let _ =
                    tokio::time::timeout(COMMAND_TIMEOUT, hw.mass_stop(MassStopCommand::default()))
                        .await;
                return;
            }
            if !matches!(
                tokio::time::timeout(COMMAND_TIMEOUT, hw.mass_keepalive(MassKeepaliveCommand {}))
                    .await,
                Ok(Ok(_))
            ) {
                *rig.mass_alive.lock().unwrap() = None;
                let _ =
                    tokio::time::timeout(COMMAND_TIMEOUT, hw.mass_stop(MassStopCommand::default()))
                        .await;
                return;
            }
        }
    });
    *rig.mass_task.lock().unwrap() = Some(task);
    let result = if goal.relative {
        tokio::time::timeout(
            COMMAND_TIMEOUT,
            hw.set_mass_relative(MassRelativeCommand {
                motor_id: goal.motor,
                distance: goal.position,
                speed: goal.speed,
                acc: goal.acc,
            }),
        )
        .await
    } else {
        tokio::time::timeout(
            COMMAND_TIMEOUT,
            hw.set_mass_position(MassPositionCommand {
                motor_id: goal.motor,
                position: goal.position,
                speed: goal.speed,
                acc: goal.acc,
            }),
        )
        .await
    };
    match result {
        Ok(Ok(_)) => Ok(()),
        other => {
            let error = match other {
                Ok(Err(e)) => status_text(e),
                _ => "mass move timed out".into(),
            };
            let _ = stop_masses(&rig).await;
            Err(error)
        }
    }
}

#[tauri::command]
pub async fn mass_stop(rig: State<'_, Rig>, motor: u32) -> Result<(), String> {
    if motor > 4 {
        return Err("Mass stop: motor 0–4".into());
    }
    if motor == 0 {
        return stop_masses(&rig).await.map(|_| ());
    }
    let mut hw = rig.hw().await?;
    tokio::time::timeout(
        COMMAND_TIMEOUT,
        hw.mass_stop(MassStopCommand {
            motor_id: motor,
            acc: 0,
        }),
    )
    .await
    .map_err(|_| "mass stop timed out")?
    .map_err(status_text)?;
    Ok(())
}

/// The yaw of now becomes 0 for every client of the hardware node. The node
/// refuses while the wheels get torque commands. Returns the sensor yaw, rad,
/// that is now 0
#[tauri::command]
pub async fn zero_yaw(rig: State<'_, Rig>) -> Result<f64, String> {
    use crate::pb::hardware::ZeroYawCommand;
    let mut hw = rig.hw().await?;
    let reply = tokio::time::timeout(COMMAND_TIMEOUT, hw.zero_yaw(ZeroYawCommand {}))
        .await
        .map_err(|_| "zero yaw timed out")?
        .map_err(status_text)?;
    Ok(reply.into_inner().offset)
}

#[cfg(test)]
mod tests {
    use super::*;
    #[test]
    fn mass_limits_preserve_calibration() {
        let mut g = MassMove {
            motor: 1,
            relative: false,
            position: 0.495,
            speed: 3000,
            acc: 255,
        };
        assert!(g.validate().is_ok());
        for bad in [0.5, -0.001, f64::NAN, f64::INFINITY] {
            g.position = bad;
            assert!(g.validate().is_err());
        }
        g.relative = true;
        g.position = -0.1;
        assert!(g.validate().is_ok());
        g.speed = 3001;
        assert!(g.validate().is_err());
        g.speed = 3000;
        g.acc = 256;
        assert!(g.validate().is_err());
        g.acc = 255;
        g.motor = 0;
        assert!(g.validate().is_err());
    }
}
