# HIL rig app (Tauri: Rust + TypeScript)

Operator app for the rig, desktop and Android, the PyQt UI's controls on a
phone. Tabs: **Fly** (attitude, RW Hover / MoveTo, AMB Balance), **Graphs**
(the last 10 s of attitude, wheels, body torque, masses, and the numbers),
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
example; travel defaults retain the rig calibration (2 mm/step, 1 mm tracking
tolerance). Inputs show mm; the app sends metres. Values apply at the next
**Balance**, only for normal MPC; LQI and XY pre-balanced use their own tuning.
The rig node must support `AMBGoal.weights` for custom tuning to take effect.

**LQI weights** exposes Qx (roll, pitch, x/y/z rate), Qi (roll/pitch integral)
and scalar R. Qx/Qi must be finite and nonnegative; R must be finite and positive.
These weights apply only to LQI in xy mode, including its centering phase;
older clients that omit `AMBGoal.lqi_weights` retain the existing defaults.

**Save MPC weights** and **Save LQI weights** store separate profiles on this
device and restore them when the app opens. MPC also saves its travel/tracking
limits. Save never starts or changes a running goal; **Apply & Start** uses the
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
│   │   └── amb.ts
│   ├── tabs/
│   │   ├── fly.ts          horizon and readouts
│   │   ├── graphs.ts       uPlot charts and number tables
│   │   └── tune.ts         gains, weights, hold-to-run Manual
│   └── styles.css
└── src-tauri/              Rust side
    ├── build.rs            gRPC clients from ../interface_package/proto
    ├── tauri.conf.json, capabilities/
    ├── gen/android/        Android project (signing in app/build.gradle.kts)
    └── src/
        ├── lib.rs          app setup, command list, STOP ALL, error text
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
