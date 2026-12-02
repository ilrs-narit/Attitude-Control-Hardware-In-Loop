//! RW goals (Hover, MoveTo, Manual), Stop, PD gains and LQR weights.
//!
//! Manual is hold-to-run on the page. Its deadman lives here, not only in
//! the page: while a Manual goal runs, the page calls `manual_alive` every
//! ~100 ms; after MANUAL_DEADMAN without one (page frozen, release lost) the
//! wheels are stopped.

use std::sync::Mutex;
use std::time::{Duration, Instant, SystemTime};

use serde::{Deserialize, Serialize};
use tauri::ipc::Channel;
use tauri::{AppHandle, Manager, State};

use crate::link::{GoalEvent, Rig, Slot, COMMAND_TIMEOUT};
use crate::pb::rw::{
    ControllerWeights, ExmpcChoice, MpcLimits, NmpcSettings, RwStatusRequest, SdreSettings, WheelFailures,
};
use crate::pb::rw::{LqrWeights, PdGains, RwController, RwGoal, RwState, RwStatus, RwStopRequest};
use crate::status_text;

const MAX_TORQUE_NM: f64 = 0.05; // per wheel, nodes.rw_control.MAX_TORQUE_NM
const MANUAL_DEADMAN: Duration = Duration::from_millis(300);
/// the first SDRE / NMPC settings build the solver on the rig
const SOLVER_SETUP_TIMEOUT: Duration = Duration::from_secs(30);

#[derive(Deserialize, Clone, Copy, PartialEq)]
#[serde(rename_all = "lowercase")]
pub enum Mode {
    Hover,
    Moveto,
    Manual,
}

#[derive(Deserialize, Serialize, Clone, Copy)]
#[serde(rename_all = "lowercase")]
pub enum Controller {
    Pd,
    Lqr,
    Mpc,
    Exmpc,
    Sdre,
    Nmpc,
}

impl From<Controller> for RwController {
    fn from(c: Controller) -> Self {
        match c {
            Controller::Pd => Self::RwPd,
            Controller::Lqr => Self::RwLqr,
            Controller::Mpc => Self::RwMpc,
            Controller::Exmpc => Self::RwExmpc,
            Controller::Sdre => Self::RwSdre,
            Controller::Nmpc => Self::RwNmpc,
        }
    }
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
        let controller = RwController::from(g.controller);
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
    failed: Vec<bool>,
    /// Nm on the body x y z from the measured wheel torques (Km x I), empty without telemetry
    measured_torque: Vec<f64>,
}

impl From<RwStatus> for RwStatusOut {
    fn from(s: RwStatus) -> Self {
        RwStatusOut {
            seq: s.header.map_or(0, |h| h.seq),
            state: state_name(s.state),
            holding: s.holding,
            controller: match RwController::try_from(s.controller) {
                Ok(RwController::RwLqr) => "LQR",
                Ok(RwController::RwMpc) => "MPC",
                Ok(RwController::RwExmpc) => "exMPC",
                Ok(RwController::RwSdre) => "SDRE",
                Ok(RwController::RwNmpc) => "NMPC",
                _ => "PD",
            },
            reason: s.reason,
            goal: s.goal,
            torque: [s.torque_x, s.torque_y, s.torque_z],
            wheel_torques: s.wheel_torques,
            failed: s.failed,
            measured_torque: s.measured_torque,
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
    pass_second: Option<u64>,
) -> Result<(), String> {
    let manual = goal.mode == Mode::Manual;
    let goal = RwGoal::try_from(goal)?;
    // Hover's goal fields are 0, its setpoint is level
    let setpoint = (!manual).then_some([goal.roll, goal.pitch, goal.yaw]);
    let mut rw = rig.rw().await?;
    let execute = rw.execute(goal);
    let response = if let Some(second) = pass_second {
        let now = SystemTime::UNIX_EPOCH.elapsed().map_err(|e| e.to_string())?;
        if now.as_secs() != second {
            return Err("THEOS-2 goal missed its UTC second".into());
        }
        // Bound the wait for acceptance; the accepted goal stream stays open.
        let remaining = Duration::from_secs(second + 1) - now;
        tokio::time::timeout(remaining, execute)
            .await
            .map_err(|_| "THEOS-2 goal was not confirmed in its UTC second")?
    } else {
        execute.await
    };
    let stream = response.map_err(status_text)?.into_inner();
    *rig.rw_setpoint.lock().unwrap() = setpoint;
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
        r_wheels: vec![],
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

#[tauri::command]
pub async fn watch_rw(rig: State<'_, Rig>, on_data: Channel<RwStatusOut>) -> Result<(), String> {
    let stream = rig
        .rw()
        .await?
        .subscribe_status(RwStatusRequest {})
        .await
        .map_err(status_text)?
        .into_inner();
    super::hardware::forward(stream, on_data, RwStatusOut::from).await
}

/// exMPC only: which horizon Apply sets up, see ExmpcChoice in rw_control.proto
#[derive(Deserialize, Serialize, Clone, Copy, Default, Debug, PartialEq)]
#[serde(rename_all = "lowercase")]
pub enum Horizon {
    /// the saved N = 3 pdaqp solution when one fits, else N = 1
    #[default]
    Auto,
    /// the saved N = 3 solution, refused by the node without one
    Saved,
    /// N = 1, solved exactly at Apply
    Exact,
}

impl From<Horizon> for ExmpcChoice {
    fn from(h: Horizon) -> Self {
        match h {
            Horizon::Auto => Self::ExmpcAuto,
            Horizon::Saved => Self::ExmpcSavedN3,
            Horizon::Exact => Self::ExmpcExactN1,
        }
    }
}

impl From<ExmpcChoice> for Horizon {
    fn from(c: ExmpcChoice) -> Self {
        match c {
            ExmpcChoice::ExmpcAuto => Self::Auto,
            ExmpcChoice::ExmpcSavedN3 => Self::Saved,
            ExmpcChoice::ExmpcExactN1 => Self::Exact,
        }
    }
}

#[derive(Deserialize, Serialize)]
pub struct ControlWeights {
    controller: Controller,
    q: [f64; 6],
    r: [f64; 4],
    #[serde(default)]
    horizon: Horizon,
}

impl TryFrom<ControlWeights> for ControllerWeights {
    type Error = String;
    fn try_from(w: ControlWeights) -> Result<Self, String> {
        if matches!(
            w.controller,
            Controller::Pd | Controller::Sdre | Controller::Nmpc
        ) || !w
            .q
            .iter()
            .chain(w.r.iter())
            .all(|v| v.is_finite() && *v > 0.0)
        {
            return Err("LQR/MPC/exMPC weights must be finite and above zero".into());
        }
        Ok(Self {
            controller: RwController::from(w.controller).into(),
            q: w.q.to_vec(),
            r: w.r.to_vec(),
            exmpc_choice: ExmpcChoice::from(w.horizon).into(),
            ..Default::default() // horizon and solution are the node's reply
        })
    }
}

#[tauri::command]
pub async fn set_controller_weights(
    rig: State<'_, Rig>,
    weights: ControlWeights,
) -> Result<(), String> {
    let request = ControllerWeights::try_from(weights)?;
    let mut rw = rig.rw().await?;
    tokio::time::timeout(Duration::from_secs(15), rw.set_controller_weights(request))
        .await
        .map_err(|_| "weights timed out; read settings to confirm")?
        .map_err(status_text)?;
    Ok(())
}

/// SDRE weights and torque limit, the node checks them
#[derive(Deserialize, Serialize)]
pub struct Sdre {
    q: [f64; 6],
    r: [f64; 4],
    tau_max: f64,
}

/// NMPC weights and constraints, the node checks them. 0 turns a rate or
/// torque-step limit off
#[derive(Deserialize, Serialize)]
pub struct Nmpc {
    w_q: f64,
    q_w: [f64; 3],
    r: [f64; 4],
    w_h: f64,
    tau_max: f64,
    rpm_max: f64,
    rate_max: [f64; 3],
    du_max: [f64; 4],
}

impl From<Sdre> for SdreSettings {
    fn from(s: Sdre) -> Self {
        Self {
            q: s.q.to_vec(),
            r: s.r.to_vec(),
            tau_max: s.tau_max,
        }
    }
}

impl From<Nmpc> for NmpcSettings {
    fn from(s: Nmpc) -> Self {
        Self {
            w_q: s.w_q,
            q_w: s.q_w.to_vec(),
            r: s.r.to_vec(),
            w_h: s.w_h,
            tau_max: s.tau_max,
            rpm_max: s.rpm_max,
            rate_max: s.rate_max.to_vec(),
            du_max: s.du_max.to_vec(),
        }
    }
}

impl TryFrom<SdreSettings> for Sdre {
    type Error = &'static str;
    fn try_from(s: SdreSettings) -> Result<Self, Self::Error> {
        Ok(Self {
            q: s.q.try_into().map_err(|_| "invalid SDRE Q length")?,
            r: s.r.try_into().map_err(|_| "invalid SDRE R length")?,
            tau_max: s.tau_max,
        })
    }
}

impl TryFrom<NmpcSettings> for Nmpc {
    type Error = &'static str;
    fn try_from(s: NmpcSettings) -> Result<Self, Self::Error> {
        Ok(Self {
            w_q: s.w_q,
            q_w: s.q_w.try_into().map_err(|_| "invalid NMPC rate weights")?,
            r: s.r.try_into().map_err(|_| "invalid NMPC R length")?,
            w_h: s.w_h,
            tau_max: s.tau_max,
            rpm_max: s.rpm_max,
            rate_max: s
                .rate_max
                .try_into()
                .map_err(|_| "invalid NMPC rate limits")?,
            du_max: s
                .du_max
                .try_into()
                .map_err(|_| "invalid NMPC torque-step limits")?,
        })
    }
}

#[tauri::command]
pub async fn set_sdre_settings(rig: State<'_, Rig>, settings: Sdre) -> Result<(), String> {
    let mut rw = rig.rw().await?;
    tokio::time::timeout(
        SOLVER_SETUP_TIMEOUT,
        rw.set_sdre_settings(SdreSettings::from(settings)),
    )
    .await
    .map_err(|_| "SDRE settings timed out; read settings to confirm")?
    .map_err(status_text)?;
    Ok(())
}

#[tauri::command]
pub async fn set_nmpc_settings(rig: State<'_, Rig>, settings: Nmpc) -> Result<(), String> {
    let mut rw = rig.rw().await?;
    tokio::time::timeout(
        SOLVER_SETUP_TIMEOUT,
        rw.set_nmpc_settings(NmpcSettings::from(settings)),
    )
    .await
    .map_err(|_| "NMPC settings timed out; read settings to confirm")?
    .map_err(status_text)?;
    Ok(())
}

/// Online MPC torque limits per wheel, Nm, the node checks them
#[derive(Deserialize, Serialize)]
pub struct Limits {
    u_min: [f64; 4],
    u_max: [f64; 4],
}

impl From<Limits> for MpcLimits {
    fn from(l: Limits) -> Self {
        Self {
            u_min: l.u_min.to_vec(),
            u_max: l.u_max.to_vec(),
        }
    }
}

impl TryFrom<MpcLimits> for Limits {
    type Error = &'static str;
    fn try_from(l: MpcLimits) -> Result<Self, Self::Error> {
        Ok(Self {
            u_min: l
                .u_min
                .try_into()
                .map_err(|_| "invalid MPC minimum length")?,
            u_max: l
                .u_max
                .try_into()
                .map_err(|_| "invalid MPC maximum length")?,
        })
    }
}

#[tauri::command]
pub async fn set_mpc_limits(rig: State<'_, Rig>, limits: Limits) -> Result<(), String> {
    let mut rw = rig.rw().await?;
    tokio::time::timeout(COMMAND_TIMEOUT, rw.set_mpc_limits(MpcLimits::from(limits)))
        .await
        .map_err(|_| "MPC constraints timed out; read settings to confirm")?
        .map_err(status_text)?;
    Ok(())
}

#[tauri::command]
pub async fn set_wheel_failures(
    rig: State<'_, Rig>,
    failed: [bool; 4],
) -> Result<Vec<bool>, String> {
    let mut rw = rig.rw().await?;
    let response = tokio::time::timeout(
        COMMAND_TIMEOUT,
        rw.set_wheel_failures(WheelFailures {
            failed: failed.to_vec(),
        }),
    )
    .await
    .map_err(|_| "Wheel Fail timed out; read settings to confirm")?
    .map_err(status_text)?
    .into_inner();
    Ok(response.failed)
}

/// The exMPC the node set up at the last Apply: horizon 3 from a saved pdaqp
/// solution (its file name) or 1 solved exactly; horizon 0 when not set up
#[derive(Serialize, Debug, PartialEq)]
pub struct ExmpcInUse {
    horizon: u32,
    solution: String,
}

#[derive(Serialize)]
pub struct Settings {
    gains: Gains,
    weights: Vec<ControlWeights>,
    failed: Vec<bool>,
    sdre: Option<Sdre>,
    nmpc: Option<Nmpc>,
    mpc_limits: Option<Limits>,
    exmpc: Option<ExmpcInUse>,
}

/// None when the node sends no exMPC weights; an older node sends horizon 0
fn exmpc_in_use(weights: &[ControllerWeights]) -> Option<ExmpcInUse> {
    weights
        .iter()
        .find(|w| w.controller == RwController::RwExmpc as i32)
        .map(|w| ExmpcInUse {
            horizon: w.exmpc_horizon,
            solution: w.exmpc_solution.clone(),
        })
}

#[tauri::command]
pub async fn rw_settings(rig: State<'_, Rig>) -> Result<Settings, String> {
    let mut rw = rig.rw().await?;
    let settings = tokio::time::timeout(COMMAND_TIMEOUT, rw.get_settings(RwStatusRequest {}))
        .await
        .map_err(|_| "settings timed out")?
        .map_err(status_text)?
        .into_inner();
    let g = settings.gains.ok_or("node did not return PD gains")?;
    let exmpc = exmpc_in_use(&settings.weights);
    let mut weights = Vec::new();
    for w in settings.weights {
        let controller = match RwController::try_from(w.controller) {
            Ok(RwController::RwLqr) => Controller::Lqr,
            Ok(RwController::RwMpc) => Controller::Mpc,
            Ok(RwController::RwExmpc) => Controller::Exmpc,
            _ => continue,
        };
        weights.push(ControlWeights {
            controller,
            q: w.q.try_into().map_err(|_| "invalid Q length")?,
            r: w.r.try_into().map_err(|_| "invalid R length")?,
            horizon: ExmpcChoice::try_from(w.exmpc_choice)
                .map(Horizon::from)
                .unwrap_or_default(),
        });
    }
    Ok(Settings {
        gains: Gains {
            wn: [g.wn_x, g.wn_y, g.wn_z],
            zeta: [g.zeta_x, g.zeta_y, g.zeta_z],
        },
        weights,
        failed: settings.failed,
        sdre: settings.sdre.map(Sdre::try_from).transpose()?,
        nmpc: settings.nmpc.map(Nmpc::try_from).transpose()?,
        mpc_limits: settings.mpc_limits.map(Limits::try_from).transpose()?,
        exmpc,
    })
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn predictive_controllers_and_independent_weights_reach_the_wire() {
        for (controller, expected) in [
            (Controller::Mpc, RwController::RwMpc),
            (Controller::Exmpc, RwController::RwExmpc),
        ] {
            let w = ControllerWeights::try_from(ControlWeights {
                controller,
                q: [1., 2., 3., 4., 5., 6.],
                r: [10., 20., 30., 40.],
                horizon: Horizon::Exact,
            })
            .unwrap();
            assert_eq!(w.controller, expected as i32);
            assert_eq!(w.r, [10., 20., 30., 40.]);
            assert_eq!(w.exmpc_choice, ExmpcChoice::ExmpcExactN1 as i32);
        }
        assert_eq!(Horizon::default(), Horizon::Auto, "weights without a horizon mean Auto");
        for h in [Horizon::Auto, Horizon::Saved, Horizon::Exact] {
            assert_eq!(Horizon::from(ExmpcChoice::from(h)), h);
        }
        for bad in [0., -1., f64::NAN, f64::INFINITY] {
            assert!(ControllerWeights::try_from(ControlWeights {
                controller: Controller::Lqr,
                q: [1.; 6],
                r: [1., 1., 1., bad],
                horizon: Horizon::Auto,
            })
            .is_err());
        }
    }

    #[test]
    fn exmpc_horizon_and_solution_reach_the_ui() {
        let lqr = ControllerWeights {
            controller: RwController::RwLqr as i32,
            ..Default::default()
        };
        let exmpc = ControllerWeights {
            controller: RwController::RwExmpc as i32,
            exmpc_horizon: 3,
            exmpc_solution: "exmpc_N3_6e9ebc2e456c.npz".into(),
            ..Default::default()
        };
        assert_eq!(
            exmpc_in_use(&[lqr.clone(), exmpc]),
            Some(ExmpcInUse {
                horizon: 3,
                solution: "exmpc_N3_6e9ebc2e456c.npz".into()
            })
        );
        assert_eq!(exmpc_in_use(&[lqr]), None);
    }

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
