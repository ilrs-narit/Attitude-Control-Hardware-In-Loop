//! The HIL rig app: the reaction wheels, mass balancing and the telemetry of
//! the rig computer.
//!
//! - `link`: connect / disconnect, the shared `Rig` state, goal streams
//!   - `link::tls`: TLS to the nodes' token ports, the pinned rig certificate
//!   - `link::ble`: the same connections over Bluetooth LE
//!   - `link::gate`: thins the node streams out for the page
//! - `nodes::hardware`: the telemetry streams, the mass stop
//! - `nodes::rw`: RW goals, Stop, gains, the Manual deadman
//! - `nodes::amb`: the Balance goal and its Stop
//! - `aocs`: the THEOS-2 pass over the TT&C station (port of AOCS_package/Thoes2.m)
//!
//! The Rust side owns the gRPC streams; the page gets them through Tauri
//! channels at `link::gate::SHOW_PERIOD`, not at the nodes' full rate.

mod aocs;
mod link;
mod nodes;

use nodes::{amb, hardware, record, rw};

use serde::Serialize;
use tauri::State;

/// The node protos, from ../../interface_package/proto (build.rs)
mod pb {
    pub mod hardware {
        tonic::include_proto!("hil.hardware.v1");
    }
    pub mod rw {
        tonic::include_proto!("hil.rw_control.v1");
    }
    pub mod amb {
        tonic::include_proto!("hil.amb_control.v1");
    }
}

/// A gRPC error as the page shows it. A node's refusal (its fault reason)
/// and a link failure (link::tls) are sentences already; the rest
/// keep their code.
fn status_text(e: tonic::Status) -> String {
    use tonic::Code;
    match e.code() {
        Code::FailedPrecondition | Code::InvalidArgument | Code::Unavailable => {
            e.message().to_owned()
        }
        Code::DeadlineExceeded => "the node did not answer in time".into(),
        Code::Unauthenticated => "the rig refused the token, check it in Settings".into(),
        code => format!("{code:?}: {}", e.message()),
    }
}

/// What STOP ALL did, one line per part
#[derive(Serialize)]
struct StopAll {
    ok: bool,
    lines: Vec<String>,
}

/// STOP ALL, no question first: the masses, RW and AMB stop at once, each
/// with its own timeout so one hung node does not hold up the others. A
/// Stop without an answer cancels that goal stream (rw::stop, amb::stop).
#[tauri::command]
async fn stop_all(rig: State<'_, link::Rig>) -> Result<StopAll, String> {
    let (masses, rw, amb) =
        tokio::join!(hardware::stop_masses(&rig), rw::stop(&rig), amb::stop(&rig));
    let results = [masses, rw, amb];
    let ok = results.iter().all(Result::is_ok);
    let lines = results
        .into_iter()
        .map(|r| r.unwrap_or_else(|e| e))
        .collect();
    Ok(StopAll { ok, lines })
}

#[cfg_attr(mobile, tauri::mobile_entry_point)]
pub fn run() {
    let builder = tauri::Builder::default();
    // brings the Kotlin side and the permissions of blec
    #[cfg(target_os = "android")]
    let builder = builder.plugin(tauri_plugin_blec::init());
    builder
        .manage(link::Rig::default())
        .manage(record::Recorder::default())
        .invoke_handler(tauri::generate_handler![
            record::record_start,
            record::record_stop,
            record::record_status,
            rw::set_sdre_settings,
            rw::set_nmpc_settings,
            rw::set_mpc_limits,
            link::has_token,
            link::forget_rig,
            link::connect,
            link::disconnect,
            link::link_state,
            hardware::watch_attitude,
            hardware::watch_wheels,
            hardware::watch_masses,
            hardware::mass_move,
            hardware::mass_stop,
            hardware::mass_alive,
            hardware::zero_yaw,
            rw::watch_rw,
            rw::rw_settings,
            rw::set_controller_weights,
            rw::set_wheel_failures,
            amb::watch_amb,
            rw::rw_execute,
            rw::rw_stop,
            rw::manual_alive,
            rw::set_pd_gains,
            rw::set_lqr_weights,
            amb::amb_execute,
            amb::amb_stop,
            aocs::theos2_pass,
            aocs::theos2_where,
            aocs::theos2_track,
            aocs::theos2_fetch_tle,
            stop_all
        ])
        .build(tauri::generate_context!())
        .expect("error while running tauri application")
        .run(|_, event| {
            if matches!(event, tauri::RunEvent::Exit) {
                link::ble::disconnect_at_exit();
            }
        });
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn status_text_is_the_reason() {
        let refused =
            tonic::Status::failed_precondition("no attitude from the hardware node for 0.1 s");
        assert_eq!(
            status_text(refused),
            "no attitude from the hardware node for 0.1 s"
        );
        assert_eq!(
            status_text(tonic::Status::internal("boom")),
            "Internal: boom"
        );
    }
}
