//! Mass balancing (AMB): the Balance goal and its Stop.

use serde::{Deserialize, Serialize};
use tauri::ipc::Channel;
use tauri::State;

use crate::link::{GoalEvent, Rig, Slot};
use crate::pb::amb::{
    AmbController, AmbGoal, AmbHomeRequest, AmbMode, AmbState, AmbStatus, AmbStatusRequest,
    AmbStopRequest, AmbWeights, AmbZeroRequest, AmblqiWeights,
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
}

/// Q10 and R_MPC diagonals; travel and tracking limits in metres.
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
            return Err("MPC weights: Q must be finite and 0 or more; R and limits must be finite and above 0".into());
        }
        Ok(Self {
            q: w.q.to_vec(),
            r: w.r.to_vec(),
            du_max: w.du_max,
            d_track_tol: w.d_track_tol,
        })
    }
}

#[derive(Deserialize)]
pub struct LqiWeights {
    qx: [f64; 5],
    qi: [f64; 2],
    r: f64,
}

impl TryFrom<LqiWeights> for AmblqiWeights {
    type Error = String;

    fn try_from(w: LqiWeights) -> Result<Self, String> {
        if !w
            .qx
            .iter()
            .chain(w.qi.iter())
            .all(|v| v.is_finite() && *v >= 0.0)
            || !w.r.is_finite()
            || w.r <= 0.0
        {
            return Err(
                "LQI weights: Qx and Qi must be finite and 0 or more; R must be finite and above 0"
                    .into(),
            );
        }
        Ok(Self {
            qx: w.qx.to_vec(),
            qi: w.qi.to_vec(),
            r: w.r,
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
    #[serde(default)]
    weights: Option<Weights>,
    #[serde(default)]
    lqi_weights: Option<LqiWeights>,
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
        let weights = if matches!(g.controller, Controller::Mpc) && !post_balance {
            g.weights.map(AmbWeights::try_from).transpose()?
        } else {
            None
        };
        let lqi_weights = if matches!(g.controller, Controller::Lqi) && matches!(g.mode, Mode::Xy) {
            g.lqi_weights.map(AmblqiWeights::try_from).transpose()?
        } else {
            None
        };
        Ok(AmbGoal {
            roll: g.roll,
            pitch: g.pitch,
            controller: controller.into(),
            post_balance,
            weights,
            lqi_weights,
            mode: match g.mode {
                Mode::Xy => AmbMode::AmbXy as i32,
                Mode::Z => AmbMode::AmbZ as i32,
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
            } else {
                "xy"
            },
            com_est: s.com_est,
            com_identified: s.com_identified,
            acc: s.acc,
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
            lqi_weights: None,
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
    fn lqi_weights_are_validated_and_kept_separate_from_mpc() {
        let lqi = || LqiWeights {
            qx: [80.0, 90.0, 30.0, 40.0, 60.0],
            qi: [0.7, 0.8],
            r: 250.0,
        };
        let mut g = goal(Controller::Lqi, false, Some(weights()));
        g.lqi_weights = Some(lqi());
        let wire = AmbGoal::try_from(g).unwrap();
        assert!(wire.weights.is_none());
        let w = wire.lqi_weights.unwrap();
        assert_eq!(w.qx, lqi().qx);
        assert_eq!(w.qi, [0.7, 0.8]);
        assert_eq!(w.r, 250.0);
        let mut g = goal(Controller::Mpc, false, Some(weights()));
        g.lqi_weights = Some(lqi());
        let wire = AmbGoal::try_from(g).unwrap();
        assert!(wire.lqi_weights.is_none());
        assert!(wire.weights.is_some());
        for bad in [-1.0, f64::NAN, f64::INFINITY] {
            for integral in [false, true] {
                let mut w = lqi();
                if integral {
                    w.qi[1] = bad;
                } else {
                    w.qx[4] = bad;
                }
                assert!(AmblqiWeights::try_from(w).is_err());
            }
        }
        for bad in [0.0, -1.0, f64::NAN, f64::INFINITY] {
            let mut w = lqi();
            w.r = bad;
            assert!(AmblqiWeights::try_from(w).is_err());
        }
        let mut w = lqi();
        w.qx[0] = 0.0;
        w.qi[0] = 0.0;
        assert!(AmblqiWeights::try_from(w).is_ok());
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
    fn legacy_modes_do_not_send_normal_mpc_weights() {
        for (controller, post_balance) in [(Controller::Lqi, false), (Controller::Mpc, true)] {
            let mut w = weights();
            w.r[0] = 0.0;
            let g = AmbGoal::try_from(goal(controller, post_balance, Some(w))).unwrap();
            assert!(g.weights.is_none());
        }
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
                lqi_weights: None,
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
