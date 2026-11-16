//! Mass balancing (AMB): the Balance goal and its Stop.

use serde::{Deserialize, Serialize};
use tauri::ipc::Channel;
use tauri::State;

use crate::link::{GoalEvent, Rig, Slot};
use crate::pb::amb::{
    AmbController, AmbGoal, AmbHomeRequest, AmbMode, AmbState, AmbStatus, AmbStatusRequest,
    AmbStopRequest, AmbWeights, AmbZeroRequest, AmbzSettings, RlsSettings, RlsStatus,
};
use crate::status_text;

#[derive(Deserialize, Clone, Copy)]
#[serde(rename_all = "lowercase")]
pub enum Controller {
    Mpc,
    Lqi,
}

#[derive(Deserialize, Default)]
#[serde(rename_all = "lowercase")]
pub enum Mode {
    #[default]
    Xy,
    Z,
    Rls,
}

/// Q10 and R_MPC (MPC) or R_LQI (LQI) diagonals; travel and tracking limits in metres.
#[derive(Deserialize)]
pub struct Weights {
    q: [f64; 10],
    r: [f64; 4],
    du_max: f64,
    d_track_tol: f64,
}

impl TryFrom<Weights> for AmbWeights {
    type Error = String;

    fn try_from(w: Weights) -> Result<Self, String> {
        if !w.q.iter().all(|v| v.is_finite() && *v >= 0.0)
            || !w
                .r
                .iter()
                .chain([&w.du_max, &w.d_track_tol])
                .all(|v| v.is_finite() && *v > 0.0)
        {
            return Err("Weights: Q must be finite and 0 or more; R and limits must be finite and above 0".into());
        }
        Ok(Self {
            q: w.q.to_vec(),
            r: w.r.to_vec(),
            du_max: w.du_max,
            d_track_tol: w.d_track_tol,
        })
    }
}

/// Z least squares: Kr x y z, batch and sample period in s, limits in metres.
#[derive(Deserialize)]
pub struct ZSettings {
    kr: [f64; 3],
    batch_s: f64,
    period_s: f64,
    du_max: f64,
    d_track_tol: f64,
}

impl TryFrom<ZSettings> for AmbzSettings {
    type Error = String;

    fn try_from(z: ZSettings) -> Result<Self, String> {
        if !z.kr.iter().all(|v| v.is_finite() && *v > 0.0 && *v <= 1.0)
            || !(5.0..=600.0).contains(&z.batch_s)
            || !(0.1..=1.0).contains(&z.period_s)
            || ![z.du_max, z.d_track_tol]
                .iter()
                .all(|v| v.is_finite() && *v > 0.0)
        {
            return Err("Z settings: Kr in (0, 1], batch 5–600 s, sample period 0.1–1 s, limits finite and above 0".into());
        }
        Ok(Self {
            kr: z.kr.to_vec(),
            batch_s: z.batch_s,
            period_s: z.period_s,
            du_max: z.du_max,
            d_track_tol: z.d_track_tol,
        })
    }
}

/// A Balance goal from the page: the roll, pitch to hold in rad
#[derive(Deserialize)]
pub struct AmbGoalIn {
    roll: f64,
    pitch: f64,
    controller: Controller,
    /// MPC only: the "XY pre-balanced" model preset
    post_balance: bool,
    /// normal MPC or LQI, each with its own defaults on the node when omitted
    #[serde(default)]
    weights: Option<Weights>,
    /// Z mode only, the node's defaults when omitted
    #[serde(default)]
    z: Option<ZSettings>,
    #[serde(default)]
    rls: Option<RlsSettings>,
    #[serde(default)]
    zero_masses: bool,
    #[serde(default)]
    home_all: bool,
    #[serde(default)]
    mode: Mode,
    #[serde(default)]
    acc: u32,
}

impl TryFrom<AmbGoalIn> for AmbGoal {
    type Error = String;

    fn try_from(g: AmbGoalIn) -> Result<Self, String> {
        if g.acc > 255 {
            return Err("Balance: Acc must be 1–255, or 0 for the default 64".into());
        }
        let (controller, post_balance) = match g.controller {
            Controller::Mpc => (AmbController::AmbMpc, g.post_balance),
            Controller::Lqi => (AmbController::AmbLqi, false),
        };
        let weights = if post_balance {
            None
        } else {
            g.weights.map(AmbWeights::try_from).transpose()?
        };
        let z = if matches!(g.mode, Mode::Z) {
            g.z.map(AmbzSettings::try_from).transpose()?
        } else {
            None
        };
        Ok(AmbGoal {
            roll: g.roll,
            pitch: g.pitch,
            controller: controller.into(),
            post_balance,
            weights,
            z,
            rls: if matches!(g.mode, Mode::Rls) {
                Some(g.rls.ok_or("RLS calibration is required")?)
            } else {
                None
            },
            mode: match g.mode {
                Mode::Xy => AmbMode::AmbXy as i32,
                Mode::Z => AmbMode::AmbZ as i32,
                Mode::Rls => AmbMode::AmbRls as i32,
            },
            acc: g.acc,
        })
    }
}

#[derive(Serialize, Clone)]
pub struct AmbStatusOut {
    seq: u64,
    state: &'static str,
    reason: String,
    goal: u64,
    cycle: u64,
    tracking: bool,
    /// rad, Kalman estimate of the last step
    roll_est: f64,
    pitch_est: f64,
    /// m, the 4 mass targets, empty before the first step
    targets: Vec<f64>,
    centering: bool,
    zeroing: bool,
    homing: bool,
    busy: Vec<u32>,
    controller: &'static str,
    mode: &'static str,
    com_est: Vec<f64>,
    com_identified: bool,
    acc: u32,
    /// m, xyz from the mass positions and the nominal geometry
    com_nominal: Vec<f64>,
    /// Z least squares: the batch being collected and the last result
    z_batch_s: f64,
    z_samples: u32,
    z_rank: u32,
    z_condition: f64,
    /// deg, roll and pitch max - min over the batch
    z_tilt_span: Vec<f64>,
    z_note: String,
    z_result: String,
    z_batch_target_s: f64,
    z_period_s: f64,
    z_kr: Vec<f64>,
    rls: Option<RlsStatus>,
}

impl From<AmbStatus> for AmbStatusOut {
    fn from(s: AmbStatus) -> Self {
        AmbStatusOut {
            seq: s.header.map_or(0, |h| h.seq),
            state: if s.state == AmbState::AmbBalance as i32 {
                "BALANCE"
            } else {
                "STOP"
            },
            reason: s.reason,
            goal: s.goal,
            cycle: s.cycle,
            tracking: s.tracking,
            roll_est: s.roll_est,
            pitch_est: s.pitch_est,
            targets: s.targets,
            centering: s.centering,
            zeroing: s.zeroing,
            homing: s.homing,
            busy: s.busy,
            controller: if s.controller == AmbController::AmbLqi as i32 {
                "LQI"
            } else {
                "MPC"
            },
            mode: if s.mode == AmbMode::AmbZ as i32 {
                "z"
            } else if s.mode == AmbMode::AmbRls as i32 {
                "rls"
            } else {
                "xy"
            },
            com_est: s.com_est,
            com_identified: s.com_identified,
            acc: s.acc,
            com_nominal: s.com_nominal,
            z_batch_s: s.z_batch_s,
            z_samples: s.z_samples,
            z_rank: s.z_rank,
            z_condition: s.z_condition,
            z_tilt_span: s.z_tilt_span,
            z_note: s.z_note,
            z_result: s.z_result,
            z_batch_target_s: s.z_batch_target_s,
            z_period_s: s.z_period_s,
            z_kr: s.z_kr,
            rls: s.rls,
        }
    }
}

/// Starts Balance, it replaces the running one. A refusal (a fault already
/// there) is the error.
#[tauri::command]
pub async fn amb_execute(
    rig: State<'_, Rig>,
    goal: AmbGoalIn,
    on_event: Channel<GoalEvent<AmbStatusOut>>,
) -> Result<(), String> {
    if rig.mass_alive.lock().unwrap().is_some() {
        super::hardware::stop_masses(&rig).await?;
    }
    let mut client = rig.amb().await?;
    let stream = if goal.home_all {
        client.home_all(AmbHomeRequest {}).await
    } else if goal.zero_masses {
        // A distinct RPC fails safely on old nodes instead of starting Balance.
        client.zero_masses(AmbZeroRequest {}).await
    } else {
        client.execute(AmbGoal::try_from(goal)?).await
    }
    .map_err(status_text)?
    .into_inner();
    // 10 Hz, the gate lets every status through
    rig.follow_goal(Slot::Amb, stream, on_event, |s: &AmbStatus| {
        s.header.as_ref().map_or(0, |h| h.seq)
    });
    Ok(())
}

/// Stops the masses once. Without an answer the goal stream is cancelled,
/// which stops them too.
pub async fn stop(rig: &Rig) -> Result<String, String> {
    let mut amb = match rig.amb().await {
        Ok(amb) => amb,
        Err(e) => {
            rig.cancel_goal(Slot::Amb);
            return Err(format!("AMB Stop: {e}"));
        }
    };
    rig.stop(Slot::Amb, amb.stop(AmbStopRequest {}))
        .await
        .map(|()| "AMB Stop: masses stopped".into())
        .map_err(|e| format!("AMB Stop: {e}"))
}

#[tauri::command]
pub async fn amb_stop(rig: State<'_, Rig>) -> Result<String, String> {
    stop(&rig).await
}

#[tauri::command]
pub async fn watch_amb(rig: State<'_, Rig>, on_data: Channel<AmbStatusOut>) -> Result<(), String> {
    let stream = rig
        .amb()
        .await?
        .subscribe_status(AmbStatusRequest {})
        .await
        .map_err(status_text)?
        .into_inner();
    super::hardware::forward(stream, on_data, AmbStatusOut::from).await
}

#[cfg(test)]
mod tests {
    use super::*;

    fn weights() -> Weights {
        Weights {
            q: [100.0, 101.0, 50.0, 51.0, 5.0, 6.0, 7.0, 8.0, 9.0, 10.0],
            r: [50.0, 51.0, 52.0, 53.0],
            du_max: 0.002,
            d_track_tol: 0.001,
        }
    }

    fn goal(controller: Controller, post_balance: bool, weights: Option<Weights>) -> AmbGoalIn {
        AmbGoalIn {
            roll: 0.01,
            pitch: -0.02,
            controller,
            post_balance,
            weights,
            z: None,
            rls: None,
            zero_masses: false,
            home_all: false,
            mode: Mode::Xy,
            acc: 0,
        }
    }

    #[test]
    fn acceleration_is_forwarded_with_a_legacy_default_and_upper_bound() {
        for acc in [0, 1, 64, 255] {
            let mut g = goal(Controller::Mpc, false, None);
            g.acc = acc;
            assert_eq!(AmbGoal::try_from(g).unwrap().acc, acc);
        }
        let mut g = goal(Controller::Lqi, false, None);
        g.acc = 256;
        assert!(AmbGoal::try_from(g).is_err());
        let status = AmbStatusOut::from(AmbStatus {
            acc: 255,
            ..Default::default()
        });
        assert_eq!(status.acc, 255);
    }

    #[test]
    fn lqi_forwards_its_weights_like_the_mpc() {
        let mut w = weights();
        w.r = [5000.0, 5001.0, 5002.0, 5003.0];
        let wire = AmbGoal::try_from(goal(Controller::Lqi, false, Some(w))).unwrap();
        assert_eq!(wire.controller, AmbController::AmbLqi as i32);
        let w = wire.weights.unwrap();
        assert_eq!(w.q, weights().q);
        assert_eq!(w.r, [5000.0, 5001.0, 5002.0, 5003.0]);
        let mut bad = weights();
        bad.r[3] = 0.0;
        assert!(AmbGoal::try_from(goal(Controller::Lqi, false, Some(bad))).is_err());
        assert!(AmbGoal::try_from(goal(Controller::Lqi, false, None))
            .unwrap()
            .weights
            .is_none());
    }

    #[test]
    fn normal_mpc_forwards_weights_in_state_order_and_metres() {
        let g = AmbGoal::try_from(goal(Controller::Mpc, false, Some(weights()))).unwrap();
        let w = g.weights.unwrap();
        assert_eq!(w.q, weights().q);
        assert_eq!(w.r, [50.0, 51.0, 52.0, 53.0]);
        assert_eq!((w.du_max, w.d_track_tol), (0.002, 0.001));
        assert!(AmbGoal::try_from(goal(Controller::Mpc, false, None))
            .unwrap()
            .weights
            .is_none());
    }

    #[test]
    fn xy_pre_balanced_does_not_send_weights() {
        let mut w = weights();
        w.r[0] = 0.0;
        let g = AmbGoal::try_from(goal(Controller::Mpc, true, Some(w))).unwrap();
        assert!(g.weights.is_none());
    }

    #[test]
    fn invalid_weights_are_refused_before_rpc() {
        for bad in [-1.0, f64::NAN, f64::INFINITY] {
            let mut w = weights();
            w.q[9] = bad;
            assert!(AmbGoal::try_from(goal(Controller::Mpc, false, Some(w))).is_err());
        }
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            for index in 0..6 {
                let mut w = weights();
                match index {
                    0..=3 => w.r[index] = bad,
                    4 => w.du_max = bad,
                    _ => w.d_track_tol = bad,
                }
                assert!(AmbGoal::try_from(goal(Controller::Mpc, false, Some(w))).is_err());
            }
        }
        let mut w = weights();
        w.q[0] = 0.0;
        assert!(AmbWeights::try_from(w).is_ok());
    }

    #[test]
    fn z_settings_are_validated_and_sent_only_in_z_mode() {
        let z = || ZSettings {
            kr: [0.04, 0.04, 0.08],
            batch_s: 30.0,
            period_s: 0.1,
            du_max: 0.002,
            d_track_tol: 0.001,
        };
        let mut g = goal(Controller::Mpc, false, None);
        g.mode = Mode::Z;
        g.z = Some(z());
        let wire = AmbGoal::try_from(g).unwrap().z.unwrap();
        assert_eq!(wire.kr, [0.04, 0.04, 0.08]);
        assert_eq!((wire.batch_s, wire.period_s), (30.0, 0.1));
        let mut g = goal(Controller::Mpc, false, None);
        g.z = Some(z());
        assert!(AmbGoal::try_from(g).unwrap().z.is_none());
        for bad in 0..6 {
            let mut s = z();
            match bad {
                0 => s.kr[0] = 0.0,
                1 => s.kr[2] = 1.5,
                2 => s.batch_s = 2.0,
                3 => s.period_s = 0.05,
                4 => s.du_max = f64::NAN,
                _ => s.d_track_tol = 0.0,
            }
            assert!(AmbzSettings::try_from(s).is_err());
        }
    }

    #[test]
    fn z_least_squares_state_reaches_the_page() {
        let status = AmbStatusOut::from(AmbStatus {
            com_nominal: vec![0.0, 0.0, -0.005],
            z_batch_s: 37.5,
            z_samples: 150,
            z_rank: 3,
            z_condition: 2.0e4,
            z_tilt_span: vec![3.2, 1.8],
            z_note: String::new(),
            z_result: "CoM +0.10, -0.20, -3.00 mm: masses moved up to 2.00 mm".into(),
            ..Default::default()
        });
        assert_eq!((status.z_batch_s, status.z_samples, status.z_rank), (37.5, 150, 3));
        assert_eq!(status.z_tilt_span, vec![3.2, 1.8]);
        assert_eq!(status.com_nominal, vec![0.0, 0.0, -0.005]);
        assert!(status.z_result.starts_with("CoM"));
    }

    #[test]
    fn homing_status_reaches_the_page() {
        let status = AmbStatusOut::from(AmbStatus {
            state: AmbState::AmbBalance as i32,
            homing: true,
            ..Default::default()
        });
        assert!(status.homing);
    }

    #[test]
    fn zeroing_status_reaches_the_page() {
        let status = AmbStatusOut::from(AmbStatus {
            state: AmbState::AmbBalance as i32,
            zeroing: true,
            targets: vec![0.0; 4],
            ..Default::default()
        });
        assert!(status.zeroing);
        assert!(!status.centering);
        assert_eq!(status.targets, vec![0.0; 4]);
    }

    #[test]
    fn post_balance_is_mpc_only() {
        let goal = |controller| {
            AmbGoal::try_from(AmbGoalIn {
                roll: 0.01,
                pitch: -0.02,
                controller,
                post_balance: true,
                weights: None,
                z: None,
                rls: None,
                zero_masses: false,
                home_all: false,
                mode: Mode::Xy,
                acc: 0,
            })
            .unwrap()
        };
        let mpc = goal(Controller::Mpc);
        assert_eq!(
            (mpc.controller, mpc.post_balance, mpc.pitch),
            (AmbController::AmbMpc as i32, true, -0.02)
        );
        let lqi = goal(Controller::Lqi);
        assert_eq!(
            (lqi.controller, lqi.post_balance),
            (AmbController::AmbLqi as i32, false)
        );
    }
}
