//! RW goals (Hover, MoveTo, Manual), Stop, PD gains and LQR weights.
//!
//! Manual is hold-to-run on the page. Its deadman lives here, not only in
//! the page: while a Manual goal runs, the page calls `manual_alive` every
//! ~100 ms; after MANUAL_DEADMAN without one (page frozen, release lost) the
//! wheels are stopped.

use std::sync::Mutex;
use std::time::{Duration, Instant};

use serde::{Deserialize, Serialize};
use tauri::ipc::Channel;
use tauri::{AppHandle, Manager, State};

use crate::link::{GoalEvent, Rig, Slot, COMMAND_TIMEOUT};
use crate::pb::rw::{LqrWeights, PdGains, RwController, RwGoal, RwState, RwStatus, RwStopRequest};
use crate::status_text;

const MAX_TORQUE_NM: f64 = 0.05; // per wheel, nodes.rw_control.MAX_TORQUE_NM
const MANUAL_DEADMAN: Duration = Duration::from_millis(300);

#[derive(Deserialize, Clone, Copy, PartialEq)]
#[serde(rename_all = "lowercase")]
pub enum Mode {
    Hover,
    Moveto,
    Manual,
}

#[derive(Deserialize, Clone, Copy)]
#[serde(rename_all = "lowercase")]
pub enum Controller {
    Pd,
    Lqr,
}

/// A goal from the page, angles in rad, Manual torques in Nm
#[derive(Deserialize)]
pub struct GoalIn {
    mode: Mode,
    controller: Controller,
    roll: f64,
    pitch: f64,
    yaw: f64,
    #[serde(default)]
    torques: [f64; 4],
}

impl TryFrom<GoalIn> for RwGoal {
    type Error = String;

    fn try_from(g: GoalIn) -> Result<Self, String> {
        let controller = match g.controller {
            Controller::Pd => RwController::RwPd,
            Controller::Lqr => RwController::RwLqr,
        };
        let mut goal = RwGoal {
            controller: controller.into(),
            ..Default::default()
        };
        match g.mode {
            Mode::Hover => goal.state = RwState::RwHover.into(),
            Mode::Moveto => {
                goal.state = RwState::RwMoveto.into();
                (goal.roll, goal.pitch, goal.yaw) = (g.roll, g.pitch, g.yaw);
            }
            Mode::Manual => {
                // the node refuses these too; checked here so a bad field
                // never reaches the wheels as a goal at all
                if !g.torques.iter().all(|t| t.abs() <= MAX_TORQUE_NM) {
                    return Err(format!("Manual torques must be within ±{MAX_TORQUE_NM} Nm"));
                }
                goal.state = RwState::RwManual.into();
                [
                    goal.torque_motor1,
                    goal.torque_motor2,
                    goal.torque_motor3,
                    goal.torque_motor4,
                ] = g.torques;
            }
        }
        Ok(goal)
    }
}

#[derive(Serialize, Clone)]
pub struct RwStatusOut {
    seq: u64,
    state: &'static str,
    holding: bool,
    reason: String,
    goal: u64,
    controller: &'static str,
    /// Nm on the body, x y z
    torque: [f64; 3],
    /// Nm sent to wheels 1-4 (u)
    wheel_torques: Vec<f64>,
}

impl From<RwStatus> for RwStatusOut {
    fn from(s: RwStatus) -> Self {
        RwStatusOut {
            seq: s.header.map_or(0, |h| h.seq),
            state: state_name(s.state),
            holding: s.holding,
            controller: if s.controller == RwController::RwLqr as i32 {
                "LQR"
            } else {
                "PD"
            },
            reason: s.reason,
            goal: s.goal,
            torque: [s.torque_x, s.torque_y, s.torque_z],
            wheel_torques: s.wheel_torques,
        }
    }
}

fn state_name(state: i32) -> &'static str {
    match RwState::try_from(state) {
        Ok(RwState::RwStop) => "STOP",
        Ok(RwState::RwHover) => "HOVER",
        Ok(RwState::RwMoveto) => "MOVETO",
        Ok(RwState::RwManual) => "MANUAL",
        Err(_) => "?",
    }
}

/// Starts a goal, it replaces the running one. Returns once the node took
/// it; a refusal (FAILED_PRECONDITION on a fault) is the error.
#[tauri::command]
pub async fn rw_execute(
    app: AppHandle,
    rig: State<'_, Rig>,
    goal: GoalIn,
    on_event: Channel<GoalEvent<RwStatusOut>>,
) -> Result<(), String> {
    let manual = goal.mode == Mode::Manual;
    let goal = RwGoal::try_from(goal)?;
    let stream = rig
        .rw()
        .await?
        .execute(goal)
        .await
        .map_err(status_text)?
        .into_inner();
    rig.follow_goal(Slot::Rw, stream, on_event, |s: &RwStatus| {
        (s.state, s.holding)
    });
    // only once the node took it: a refused goal leaves the running one, and its deadman
    *rig.manual_alive.lock().unwrap() = manual.then(Instant::now);
    if manual {
        tauri::async_runtime::spawn(manual_deadman(app));
    }
    Ok(())
}

/// The held Manual button is still held
#[tauri::command]
pub fn manual_alive(rig: State<'_, Rig>) {
    let mut alive = rig.manual_alive.lock().unwrap();
    if alive.is_some() {
        *alive = Some(Instant::now());
    }
}

/// Stops the wheels when the page stops calling manual_alive. Ends when the
/// Manual goal ends any other way (Stop, another goal: manual_alive None).
async fn manual_deadman(app: AppHandle) {
    let rig = app.state::<Rig>();
    if deadman_expired(&rig.manual_alive, MANUAL_DEADMAN).await {
        let _ = stop(&rig).await;
    }
}

/// Waits until `alive` is older than `limit` (true) or None (false)
async fn deadman_expired(alive: &Mutex<Option<Instant>>, limit: Duration) -> bool {
    loop {
        tokio::time::sleep(Duration::from_millis(50)).await;
        match *alive.lock().unwrap() {
            None => return false,
            Some(at) if at.elapsed() > limit => return true,
            Some(_) => {}
        }
    }
}

/// Stop: wheel torques 0, they coast. Without an answer the goal stream is
/// cancelled, which stops the node too.
pub async fn stop(rig: &Rig) -> Result<String, String> {
    *rig.manual_alive.lock().unwrap() = None;
    let mut rw = match rig.rw().await {
        Ok(rw) => rw,
        Err(e) => {
            rig.cancel_goal(Slot::Rw);
            return Err(format!("RW Stop: {e}"));
        }
    };
    rig.stop(Slot::Rw, rw.stop(RwStopRequest {}))
        .await
        .map(|()| "RW Stop: wheel torques 0".into())
        .map_err(|e| format!("RW Stop: {e}"))
}

#[tauri::command]
pub async fn rw_stop(rig: State<'_, Rig>) -> Result<String, String> {
    stop(&rig).await
}

/// PD gains per axis x y z: natural frequency rad/s, damping ratio
#[derive(Deserialize, Serialize)]
pub struct Gains {
    wn: [f64; 3],
    zeta: [f64; 3],
}

/// Sets the PD gains, also while a goal runs; returns the ones in use
#[tauri::command]
pub async fn set_pd_gains(rig: State<'_, Rig>, gains: Gains) -> Result<Gains, String> {
    let request = PdGains {
        wn_x: gains.wn[0],
        wn_y: gains.wn[1],
        wn_z: gains.wn[2],
        zeta_x: gains.zeta[0],
        zeta_y: gains.zeta[1],
        zeta_z: gains.zeta[2],
    };
    let mut rw = rig.rw().await?;
    let g = tokio::time::timeout(COMMAND_TIMEOUT, rw.set_pd_gains(request))
        .await
        .map_err(|_| "no answer in 2 s".to_string())?
        .map_err(status_text)?
        .into_inner();
    Ok(Gains {
        wn: [g.wn_x, g.wn_y, g.wn_z],
        zeta: [g.zeta_x, g.zeta_y, g.zeta_z],
    })
}

/// LQR weights: Q on attitude and rate per axis, R on the wheel torques
#[derive(Deserialize, Serialize)]
pub struct Weights {
    q_att: [f64; 3],
    q_rate: [f64; 3],
    r: f64,
}

/// Sets the LQR weights (the node solves K again); returns the ones in use
#[tauri::command]
pub async fn set_lqr_weights(rig: State<'_, Rig>, weights: Weights) -> Result<Weights, String> {
    let request = LqrWeights {
        q_att_x: weights.q_att[0],
        q_att_y: weights.q_att[1],
        q_att_z: weights.q_att[2],
        q_rate_x: weights.q_rate[0],
        q_rate_y: weights.q_rate[1],
        q_rate_z: weights.q_rate[2],
        r: weights.r,
    };
    let mut rw = rig.rw().await?;
    let w = tokio::time::timeout(COMMAND_TIMEOUT, rw.set_lqr_weights(request))
        .await
        .map_err(|_| "no answer in 2 s".to_string())?
        .map_err(status_text)?
        .into_inner();
    Ok(Weights {
        q_att: [w.q_att_x, w.q_att_y, w.q_att_z],
        q_rate: [w.q_rate_x, w.q_rate_y, w.q_rate_z],
        r: w.r,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    fn goal(mode: Mode, torques: [f64; 4]) -> GoalIn {
        GoalIn {
            mode,
            controller: Controller::Lqr,
            roll: 0.3,
            pitch: 0.2,
            yaw: 1.0,
            torques,
        }
    }

    #[test]
    fn hover_ignores_the_setpoint() {
        let g = RwGoal::try_from(goal(Mode::Hover, [0.0; 4])).unwrap();
        assert_eq!(
            (g.state, g.controller),
            (RwState::RwHover as i32, RwController::RwLqr as i32)
        );
        assert_eq!((g.roll, g.pitch, g.yaw), (0.0, 0.0, 0.0));
        let g = RwGoal::try_from(goal(Mode::Moveto, [0.0; 4])).unwrap();
        assert_eq!(
            (g.state, g.roll, g.yaw),
            (RwState::RwMoveto as i32, 0.3, 1.0)
        );
    }

    #[tokio::test]
    async fn deadman_stops_a_silent_hold_only() {
        let limit = Duration::from_millis(300);
        // never confirmed again: expires after the limit
        let alive = Mutex::new(Some(Instant::now()));
        let t0 = Instant::now();
        assert!(deadman_expired(&alive, limit).await);
        assert!(t0.elapsed() >= limit);
        // confirmed every 100 ms, then released (None): does not expire
        let alive = std::sync::Arc::new(Mutex::new(Some(Instant::now())));
        let page = alive.clone();
        tokio::spawn(async move {
            for _ in 0..6 {
                tokio::time::sleep(Duration::from_millis(100)).await;
                *page.lock().unwrap() = Some(Instant::now());
            }
            *page.lock().unwrap() = None;
        });
        assert!(!deadman_expired(&alive, limit).await);
    }

    #[test]
    fn manual_torques_are_checked() {
        let g = RwGoal::try_from(goal(Mode::Manual, [0.01, -0.02, 0.0, 0.05])).unwrap();
        assert_eq!(g.state, RwState::RwManual as i32);
        assert_eq!(
            [g.torque_motor1, g.torque_motor4, g.roll],
            [0.01, 0.05, 0.0]
        );
        assert!(RwGoal::try_from(goal(Mode::Manual, [0.06, 0.0, 0.0, 0.0])).is_err());
        assert!(RwGoal::try_from(goal(Mode::Manual, [f64::NAN, 0.0, 0.0, 0.0])).is_err());
    }
}
