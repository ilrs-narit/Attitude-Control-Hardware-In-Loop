//! Mass balancing (AMB): the Balance goal and its Stop.

use serde::{Deserialize, Serialize};
use tauri::ipc::Channel;
use tauri::State;

use crate::link::{GoalEvent, Rig, Slot};
use crate::pb::amb::{
    AmbController, AmbGoal, AmbHomeRequest, AmbState, AmbStatus, AmbStopRequest, AmbZeroRequest,
};
use crate::status_text;

#[derive(Deserialize, Clone, Copy)]
#[serde(rename_all = "lowercase")]
pub enum Controller {
    Mpc,
    Lqi,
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
    zero_masses: bool,
    #[serde(default)]
    home_all: bool,
}

impl From<AmbGoalIn> for AmbGoal {
    fn from(g: AmbGoalIn) -> Self {
        let (controller, post_balance) = match g.controller {
            Controller::Mpc => (AmbController::AmbMpc, g.post_balance),
            Controller::Lqi => (AmbController::AmbLqi, false),
        };
        AmbGoal {
            roll: g.roll,
            pitch: g.pitch,
            controller: controller.into(),
            post_balance,
        }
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
    let mut client = rig.amb().await?;
    let stream = if goal.home_all {
        client.home_all(AmbHomeRequest {}).await
    } else if goal.zero_masses {
        // A distinct RPC fails safely on old nodes instead of starting Balance.
        client.zero_masses(AmbZeroRequest {}).await
    } else {
        client.execute(AmbGoal::from(goal)).await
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

#[cfg(test)]
mod tests {
    use super::*;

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
            AmbGoal::from(AmbGoalIn {
                roll: 0.01,
                pitch: -0.02,
                controller,
                post_balance: true,
                zero_masses: false,
                home_all: false,
            })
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
