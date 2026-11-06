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

Not in the app (use the PyQt UI): other manual mass moves, recording, the
Idle / RW / AMB mode switches.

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
npm run apk          # Android, arm64 + armv7
adb install -r src-tauri/gen/android/app/build/outputs/apk/universal/release/app-universal-release.apk
```

The release APK is signed with the key named in
`src-tauri/gen/android/keystore.properties` (not in git). Keep that keystore:
an APK signed with another key cannot update the installed app (uninstall first).
