# HIL rig app (Tauri: Rust + TypeScript)

Operator app for the rig, desktop and Android, the PyQt UI's controls on a
phone. Tabs: **Fly** (attitude, RW Hover / MoveTo, AMB Balance), **Graphs**
(the last 10 s of attitude, wheels, body torque, masses, and the numbers; the
last 5 min of the centre of mass, nominal and Z least-squares estimate, and of
the Z batch: seconds collected of 60 and the roll/pitch span it holds),
**Tune** (PD gains, LQR weights, hold-to-run Manual torque), **Settings** (the
rig link). STOP ALL (masses, RW, AMB at once) is on every tab. The Rust side
(`src-tauri/src`) calls the nodes over gRPC on their TLS ports (50061-50063,
`link/tls.rs`), using the protos in `../interface_package/proto`. Every call
carries the rig's token, and the rig's self-signed certificate is pinned on the
first connect, see `docs/installation.md` (TLS ports for the phone app).

Safety: a Stop with no answer in 2 s cancels that goal stream (the node
stops); the app going to the background or the screen turning off sends STOP
ALL while a goal runs; a closed or killed app closes the connection, and the
nodes stop by their 1 s keepalive. Manual runs only while its button is held:
letting go, a cancelled touch, leaving the app all send RW Stop, and a Rust
deadman stops the wheels if the page stops confirming the hold for 0.3 s.

**Home all** in Fly → Mass balancing stops Balance and sends the MKS go-home
command (`0x91`) to all four motors, matching the mass-balance app.
The move runs as an AMB goal: **AMB Stop**, **STOP ALL**, closing/backgrounding
the app, a lost goal connection or a hardware fault stops it. The node stops
once all four are within 0.5 mm of zero, or after 10 minutes if they do not arrive.
This needs a rig node with the `HomeAll` RPC; older nodes refuse it safely.

**MPC weights** in Fly → Mass balancing exposes the 10 Q weights in model state
order (roll, pitch, x/y rate, roll/pitch integrals, mass offsets 1–4), four
R_MPC weights on Δd1–4, `du_max` and `d_track_tol`. The model is
`AutoMassBalancing/ModelInit_ZOH_10_MATLAB_numeric`. Q/R defaults match its
example; travel defaults retain the rig calibration (2 mm per 2 s, 1 mm tracking
tolerance). Inputs show mm; the app sends metres. Values apply at the next
**Balance**, for normal MPC; LQI has its own panel below and XY pre-balanced its own tuning.
The rig node must support `AMBGoal.weights` for custom tuning to take effect.

Normal MPC now replans at 0.5 s with ProxSuite. The existing `du_max` input
and saved profiles still specify travel over 2 s: 2 mm means 1 mm/s, or
0.5 mm per new target update. XY pre-balanced retains its 2 s period and LQI
steps every 2 s. Faster replanning does not increase the configured travel rate.

**LQI weights** is the LQI of `hil_app/MainLQI4.m`: the same Q10, four R and
travel/tracking limits as the MPC panel, sent as `AMBGoal.weights` with an LQI
goal in xy mode. R is R_LQI on the target offsets from the startup positions;
its default is 5000, since MainLQI4's R_MPC of 50 oscillated at the rig's travel
limits in simulation (not yet tried on the rig). The old Qx/Qi/R panel and
`AMBGoal.lqi_weights` are gone; a saved old LQI profile shows as invalid and
restores the defaults.

**Z least squares** (enabled in z mode) sends `AMBGoal.z`: Kr x/y/z (the share
of the estimated CoM offset moved back each batch, 0.04), the batch length
(60 s), the sample period (0.25 s, 0.1–1 s), the most a mass moves per batch
(2 mm) and the tracking tolerance (1 mm). **Save Z settings** keeps them like
the weights.

**Save MPC weights** and **Save LQI weights** store separate profiles on this
device and restore them when the app opens, travel/tracking limits included. Save never starts or changes a running goal; **Apply & Start** uses the
current selected controller's inputs. Storage errors are reported, and invalid
stored profiles restore defaults. Profiles are local to the app, not shared
between devices; changing inputs after saving marks them as unsaved.

**Motor Acc** in the same card accepts integers 1–255, applied on the next
**Apply & Start** to all four motors, including centering, in xy/z and MPC/LQI.
The initial value is the previous acceleration 64; **Confirmed Acc** shows the
backend's accepted value. Speed remains 2880 and the existing travel limits
still apply. Older clients that omit Acc retain 64. Home all uses the driver's
stored homing settings.

The app now implements [UI_Requirement.md](UI_Requirement.md): RW state selection
with continuous confirmed feedback, PD sliders, independent Q6/R4 weights for
LQR, MPC and exMPC, Wheel Fail flags, AMB xy/z and COM, manual mass positions,
voltage/battery and power telemetry. See [implementation decisions and checks](docs/ui-requirements.md).
Recording and the PyQt Idle / RW / AMB mode switches remain outside this spec.

**THEOS-2 pass** in Fly → Reaction wheels flies the next pass of
`AOCS_package/Thoes2.m` in real time, ported to Rust (`src-tauri/src/aocs.rs`,
SGP4). Fly searches 7 days ahead for the first pass above 50° over TT&C whose
lead-in is still in the future. It flies 60 s nadir, the 60 s Hermite slew,
the track, the slew back and 60 s nadir. **Fly next pass** arms it. The card
counts down and shows where THEOS-2 is now. Nothing moves until the first
sample on this device's UTC clock (keep it NTP-synced). Each MoveTo (roll, pitch from nadir, yaw
0, the selected controller) goes at that second. The TLE comes from CelesTrak
(NORAD 58016, HTTPS from the Rust side with built-in Mozilla roots), at most
every 2 hours since CelesTrak blocks clients that ask more; with the box
unticked, or when CelesTrak does not answer in 10 s, the **TLE** field is used
(the last fetched or a pasted one), and empty uses the built-in one of
2026-11-03. The summary shows its age; an old TLE puts the pass seconds off.
**Scale** multiplies roll and pitch: the node faults at 30° (`MAX_TILT`, not
measured on the air bearing yet), so a scaled peak past 25° does not start.
RW Stop, STOP ALL, any other RW goal, Wheel Fail, a fault, a lost goal stream,
a missed UTC sample, a rig connection change or the app going to the background
cancels it, armed or running. **Cancel pass** leaves a running rig on its last
angle. SDRE and NMPC reset with every
goal, so once a second here. The **Orbit** tab shows it on a 3D Earth (three.js) in real time: day, night
and city lights where the sun is now, clouds, the atmosphere; THEOS-2 from
SGP4 each second with its path from half an orbit back to one ahead, the TT&C
station with its 0° and 50° ground circles, the line of sight while THEOS-2 is
above the station's horizon, and the next pass's countdown. It uses the same
TLE as the pass card. **MATLAB path** toggles the dated reference from
`AOCS_package/HIL_export/theos2_orbit.csv`. The solid purple line shows the
reference orbit segment and the dashed line shows its ground track. Use
**View TT&C** to look at the station and the surrounding pass. **Follow THEOS-2**
keeps the camera on the live satellite. Drag to look round, pinch or scroll to zoom.
**Simulate attitude** compares the predicted THEOS-2 attitude at the current
UTC second with the HIL rig target at the **Scale** set in Fly. The two models
show the pointing axis and the roll, pitch, and yaw readouts. This preview
runs in the Orbit tab and sends no motion commands.
**Replay MATLAB pass** starts at the first slew of the bundled reference and
plays it at 12× speed. The globe marker, UTC clock, station view, and position
readout follow the same reference times as the two models. **Show UTC attitude**
returns to the live prediction.
Textures: NASA Blue Marble / Black Marble
(public domain) from three.js's examples, in `src/assets/earth`; it draws only
while the tab is open. `cargo test aocs` checks the port against the
script's CSV in `AOCS_package/HIL_export` (worst 0.002°).

## Layout

```
hil_app/
├── index.html              the page: header, the 4 tabs, STOP ALL + tab bar
├── src/                    page (TypeScript)
│   ├── main.ts             entry: tabs, STOP ALL, the 10 Hz card refresh
│   ├── link.ts             Settings tab, connect, node dots in the header
│   ├── core/               no screen of its own
│   │   ├── dom.ts          $, number formats, unit conversion
│   │   ├── live.ts         the newest message of every stream
│   │   ├── watch.ts        a telemetry stream that reconnects
│   │   └── goal.ts         one goal stream (RW or AMB)
│   ├── nodes/              one file per control node: goal, Stop, its Fly card
│   │   ├── rw.ts
│   │   ├── pass.ts         THEOS-2 pass in real time, MoveTo each UTC second
│   │   └── amb.ts
│   ├── tabs/
│   │   ├── fly.ts          horizon and readouts
│   │   ├── graphs.ts       uPlot charts and number tables
│   │   ├── globe.ts        Orbit tab: THEOS-2 over a 3D Earth (three.js)
│   │   └── tune.ts         gains, weights, hold-to-run Manual
│   └── styles.css
└── src-tauri/              Rust side
    ├── build.rs            gRPC clients from ../interface_package/proto
    ├── tauri.conf.json, capabilities/
    ├── gen/android/        Android project (signing in app/build.gradle.kts)
    └── src/
        ├── lib.rs          app setup, command list, STOP ALL, error text
        ├── aocs.rs         THEOS-2 pass over TT&C, port of AOCS_package/Thoes2.m
        ├── link.rs         connect / disconnect, the shared `Rig` state, goal streams
        ├── link/
        │   ├── tls.rs      TLS to the nodes, pinned certificate, token, node probe
        │   └── gate.rs     thins the 200 Hz streams to ~30 Hz for the page
        ├── nodes.rs
        └── nodes/          one file per rig node, as on the page
            ├── hardware.rs attitude, wheel and mass streams, mass stop
            ├── rw.rs       RW goals, Stop, gains, weights, Manual deadman
            └── amb.rs      Balance, AMB Stop
```

A new node feature = `src-tauri/src/nodes/<node>.rs` (commands registered in
`lib.rs`) + `src/nodes/<node>.ts` (wired in `main.ts`).

## First connect

1. On latte, `interface_package/tools/tls_setup.sh` prints the token and the
   certificate fingerprint (it makes them on its first run).
2. In the app, **Settings**: the rig address, type the token, **Connect**.
3. The app shows the rig's certificate fingerprint; compare it with the one
   `tls_setup.sh` printed, then **Trust and connect**. The certificate is
   pinned and the token saved (app files, not readable by other apps). A
   changed certificate is refused later; **Forget rig** after making new files.

The phone must be on the 192.168.68.x WiFi.

## Build

Needs Rust, Node, `protoc`, and for Android a JDK 17+, the Android SDK and NDK:

```sh
export JAVA_HOME=~/.local/jdk ANDROID_HOME=~/Android/Sdk NDK_HOME=~/Android/Sdk/ndk/29.0.14206865
npm install
npm run check        # tsc, clippy (warnings are errors), cargo test
npm run tauri dev    # desktop
npm run test:ui      # headless Chrome against the running dev server, simulated Tauri IPC only
npm run apk          # Android, arm64 + armv7
adb install -r src-tauri/gen/android/app/build/outputs/apk/universal/release/app-universal-release.apk
```

The release APK is signed with the key named in
`src-tauri/gen/android/keystore.properties` (not in git). Keep that keystore:
an APK signed with another key cannot update the installed app (uninstall first).
