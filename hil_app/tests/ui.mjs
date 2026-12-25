// Run with the dev server up. Only the Tauri IPC boundary is simulated; no rig access.
import assert from "node:assert/strict";
import { spawn } from "node:child_process";
import { mkdtemp, readFile, rm, writeFile } from "node:fs/promises";
import { tmpdir } from "node:os";
import { join } from "node:path";

const profile = await mkdtemp(join(tmpdir(), "hil-ui-test-"));
const chrome = spawn(process.env.CHROME_BIN || "/opt/google/chrome/chrome", ["--headless", "--no-sandbox", "--use-angle=swiftshader", "--enable-unsafe-swiftshader", "--remote-debugging-port=0", `--user-data-dir=${profile}`, "about:blank"]);
let ws;
try {
  const endpoint = await new Promise((resolve, reject) => {
    let stderr = "";
    const timeout = setTimeout(() => reject(new Error("Chrome did not start")), 30000);
    chrome.stderr.on("data", (data) => {
      stderr += data;
      const url = stderr.match(/DevTools listening on (ws:\/\/[^\s]+)/)?.[1];
      if (url) { clearTimeout(timeout); resolve(url); }
    });
    chrome.on("error", reject);
  });
  ws = new WebSocket(endpoint);
  await new Promise((resolve) => ws.addEventListener("open", resolve, { once: true }));
  let next = 0;
  const pending = new Map(), errors = [];
  ws.addEventListener("message", ({ data }) => {
    const message = JSON.parse(data);
    if (message.method === "Runtime.exceptionThrown") errors.push(message.params.exceptionDetails.text);
    if (message.id) {
      const entry = pending.get(message.id);
      pending.delete(message.id);
      if (message.error) entry.reject(new Error(message.error.message)); else entry.resolve(message.result);
    }
  });
  const send = (method, params = {}, sessionId) => new Promise((resolve, reject) => {
    const id = ++next;
    pending.set(id, { resolve, reject });
    ws.send(JSON.stringify({ id, method, params, ...(sessionId ? { sessionId } : {}) }));
  });
  const { targetId } = await send("Target.createTarget", { url: "about:blank" });
  const { sessionId } = await send("Target.attachToTarget", { targetId, flatten: true });
  const call = (method, params) => send(method, params, sessionId);
  const evaluate = async (expression) => {
    const result = await call("Runtime.evaluate", { expression, returnByValue: true, awaitPromise: true });
    if (result.exceptionDetails) throw new Error(JSON.stringify(result.exceptionDetails));
    return result.result.value;
  };
  await call("Page.enable");
  await call("Runtime.enable");
  await call("Emulation.setDeviceMetricsOverride", { width: 1100, height: 900, deviceScaleFactor: 1, mobile: false });
  await call("Page.addScriptToEvaluateOnNewDocument", { source: `
    window.__test = { calls: [], channels: {}, seq: 1, failed: [false,false,false,false], holdMass: false };
    const t = window.__test;
    const realNow = Date.now;
    Date.now = () => t.now ?? realNow();
    t.weights = ['lqr','mpc','exmpc'].map(controller => ({controller, q:[100,100,100,10,10,10],r:[100,100,100,100]}));
    t.rw = {seq:1,state:'STOP',holding:false,reason:'',goal:0,controller:'PD',torque:[0,0,0],wheel_torques:[0,0,0,0],failed:t.failed,measured_torque:[0,0,0]};
    t.amb = {seq:1,state:'STOP',reason:'',goal:0,cycle:0,tracking:true,roll_est:0,pitch_est:0,targets:[],centering:false,zeroing:false,homing:false,busy:[],controller:'MPC',mode:'xy',com_est:[0,0,-.005],com_identified:false,com_nominal:[0,0,-.005],z_batch_s:0,z_samples:0,z_rank:0,z_condition:0,z_tilt_span:[],z_note:'',z_result:'',z_batch_target_s:0,z_period_s:0,z_kr:[]};
    t.emit = () => {
      const seq = ++t.seq;
      const messages = {
        watch_attitude: {seq,roll:0,pitch:0,yaw:0,x_rate:0,y_rate:0,z_rate:0},
        watch_masses: {seq,position:[.2,.2,.2,.2]},
        watch_wheels: {seq,rpm:[0,0,0,0],power:[1,2,3,4],vin:[12,14,16,16.8],torque:[0,0,0,0]},
        watch_rw: {...t.rw,seq,failed:t.failed}, watch_amb: {...t.amb,seq}
      };
      for (const [name, channel] of Object.entries(t.channels)) channel.onmessage(messages[name]);
      t.rwGoal?.onmessage({kind:'status', ...messages.watch_rw});
      t.ambGoal?.onmessage({kind:'status', ...messages.watch_amb});
    };
    window.__TAURI_INTERNALS__ = {
      transformCallback: () => ++t.seq,
      unregisterCallback: () => {},
      invoke: async (command, args = {}) => {
        t.calls.push({command, args: JSON.parse(JSON.stringify(args))});
        if (command === 'has_token') return false;
        if (command === 'connect') return t.unknownHost && !args.trust ? {kind:'unknown_host',fingerprint:'AA:BB'} : {kind:'connected'};
        if (command === 'disconnect') { t.rw.state='STOP'; t.rwGoal=null; t.emit(); return; }
        if (command === 'link_state') return {hardware:true,rw:true,amb:true};
        if (command.startsWith('watch_')) { t.channels[command] = args.onData; return new Promise(() => {}); }
        if (command === 'rw_settings') return {gains:{wn:[.5,.5,.5],zeta:[1,1,1]},weights:t.weights,failed:t.failed,exmpc:t.exmpc};
        if (command === 'set_controller_weights') {
          const w = args.weights, fits = w.q[0] === 95;
          if (w.controller === 'exmpc' && w.horizon === 'saved' && !fits) throw 'no saved N=3 pdaqp solution for these weights';
          t.weights = t.weights.map(old => old.controller === w.controller ? w : old);
          if (w.controller === 'exmpc') t.exmpc = fits && w.horizon !== 'exact' ? {horizon:3,solution:'exmpc_N3_6e9ebc2e456c.npz'} : {horizon:1,solution:''};
          return;
        }
        if (command === 'set_sdre_settings' || command === 'set_nmpc_settings' || command === 'set_mpc_limits') return;
        if (command === 'record_start') return {recording:true,path:'/tmp/hil_test.csv',rows:0,error:''};
        if (command === 'record_status') return {recording:true,path:'/tmp/hil_test.csv',rows:12,error:''};
        if (command === 'record_stop') return {recording:false,path:'/tmp/hil_test.csv',rows:12,error:''};
        if (command === 'set_pd_gains') return args.gains;
        if (command === 'rw_execute') {
          const accept = () => { t.rwGoal=args.onEvent; t.rw.state = args.goal.mode.toUpperCase(); t.rw.controller = args.goal.controller.toUpperCase(); t.emit(); };
          if (t.refusePassGoal && args.passSecond !== undefined) throw 'MoveTo was not confirmed';
          if (t.holdPassGoal && args.passSecond !== undefined) return new Promise(resolve => t.releasePassGoal = () => { accept(); resolve(); });
          return accept();
        }
        if (command === 'theos2_track') {
          if (![args.start, args.end, args.step].every(Number.isInteger)) throw 'Track needs integer seconds';
          return Array.from({length: 1 + Math.floor((args.end - args.start) / args.step)}, (_, i) => ({elevation:15,range_km:800,lat:args.tle ? 22 : 11,lon:101+i/10,alt_km:630}));
        }
        if (command === 'theos2_pass' && args.requireLeadIn === false) {
          if (t.orbitPassFails) throw 'No qualifying pass';
          if (t.attitudePass && args.start <= t.attitudePass.aos) return t.attitudePass;
          const aos = args.start + (args.tle ? 120 : 300);
          const pass = {aos,los:aos+60,tle_epoch:aos-86400,samples:[]};
          if (t.holdOrbitPass && args.tle) return new Promise(resolve => t.releaseOrbitPass = () => resolve(pass));
          return pass;
        }
        if (command === 'theos2_pass' && t.holdPass) return new Promise(resolve => t.releasePass=resolve);
        if (command === 'theos2_pass') { const t0 = Math.floor(Date.now()/1000) + (t.passIn ?? 2); return {aos:t0+1,los:t0+2,tle_epoch:t0-86400,norad_id:58016,samples:[0,28,20,10,0,0].map((roll,i)=>({t:t0+i,mode:roll?'track':'nadir',roll,pitch:-roll/2,off_nadir:roll,elevation:50,range_km:800,lat:13,lon:101,alt_km:630}))}; }
        if (command === 'theos2_fetch_tle') { if (t.fetchFails) throw 'CelesTrak did not answer in 10 s'; return ['1 58016U 23155A   26307.97273824  .00000416  00000-0  59540-4 0  9994','2 58016  97.9066  16.9530 0001280  99.7167 260.4190 14.81633102166120']; }
        if (command === 'theos2_where') return {elevation:-40,range_km:9000,lat:-50,lon:20,alt_km:630};
        if (command === 'rw_stop') { t.rw.state='STOP'; t.emit(); return 'RW stopped'; }
        if (command === 'zero_yaw') { if (t.rw.state !== 'STOP') throw 'the wheels get torque commands: stop RW control before zeroing yaw'; return Math.PI / 4; }
        if (command === 'amb_execute') { t.ambGoal=args.onEvent; t.amb.state='BALANCE'; t.amb.mode=args.goal.mode || 'xy'; t.amb.acc=args.goal.acc || 64; if (t.amb.mode === 'z') Object.assign(t.amb, {z_batch_target_s:args.goal.z?.batch_s ?? 60,z_period_s:args.goal.z?.period_s ?? .25,z_kr:args.goal.z?.kr ?? [.04,.04,.04],z_batch_s:37.5,z_samples:150,z_rank:3,z_condition:2e4,z_tilt_span:[3.2,1.8],z_result:'CoM +0.10, -0.20, -3.00 mm: masses moved up to 2.00 mm'}); t.amb.homing=!!args.goal.home_all; t.emit(); return; }
        if (command === 'amb_stop') { t.amb.state='STOP'; t.emit(); return 'AMB stopped'; }
        if (command === 'set_wheel_failures') { t.failed=args.failed; t.emit(); return t.failed; }
        if (command === 'mass_move' && t.holdMass) return new Promise(resolve => t.releaseMass=resolve);
        if (command === 'stop_all') { t.rw.state=t.amb.state='STOP'; t.emit(); return {ok:true,lines:['stopped']}; }
      }
    };
    setInterval(t.emit, 100);
  ` });
  await call("Page.navigate", { url: process.env.HIL_UI_URL || "http://localhost:1420" });
  for (let attempt = 0; attempt < 50; attempt++) {
    if (await evaluate("!!document.getElementById('exmpc-r-3')")) break;
    await new Promise(resolve => setTimeout(resolve, 100));
  }
  assert.ok(await evaluate("!!document.getElementById('exmpc-r-3')"), "UI did not load; start npm run tauri dev first");
  const click = id => evaluate(`document.getElementById(${JSON.stringify(id)}).click()`);
  const fill = (id, value) => evaluate(`document.getElementById(${JSON.stringify(id)}).value=${JSON.stringify(String(value))}`);
  const radio = (name, value) => evaluate(`document.querySelector('input[name="${name}"][value="${value}"]').click()`);
  const pause = () => new Promise(resolve => setTimeout(resolve, 160));
  const calls = command => evaluate(`__test.calls.filter(c=>c.command===${JSON.stringify(command)})`);
  const waitFor = async condition => {
    for (let attempt = 0; attempt < 40; attempt++) {
      if (await evaluate(condition)) return;
      await pause();
    }
    assert.fail(`UI did not satisfy ${condition}`);
  };
  await click("connect"); await pause();
  await click("nav-fly");
  assert.equal(await evaluate("document.querySelectorAll('#pd-sliders input[type=range]').length"), 6);
  assert.equal(await evaluate("document.querySelectorAll('#rw-weight-cards input[type=number]').length"), 38);
  assert.equal(await evaluate("document.querySelectorAll('#manual-masses input[type=number]').length"), 24);
  // the first wheel message lands up to one mock tick (100 ms) after connect, later on a slow runner
  await waitFor("document.getElementById('battery-voltage').textContent === '14.70 V'");
  await waitFor("document.getElementById('total-power').textContent === '10.00 W'");
  await radio("rw-state", "HOVER"); await pause();
  assert.match(await evaluate("document.getElementById('rw-confirmation').textContent"), /confirmed: HOVER/);
  await evaluate("document.getElementById('fail-2').checked=true");
  await click("set-failures"); await pause();
  assert.deepEqual((await calls("set_wheel_failures")).at(-1).args.failed, [false,true,false,false]);
  assert.match(await evaluate("document.getElementById('failure-confirmation').textContent"), /M2/);
  assert.equal(await evaluate("document.querySelector('input[name=rw-state]:checked').value"), "HOVER", "Wheel Fail keeps RW control running");
  assert.equal(await evaluate("__test.rw.state"), "HOVER");
  await waitFor("document.getElementById('zero-yaw').disabled");
  await radio("rw-state", "STOP"); await pause();
  await waitFor("!document.getElementById('zero-yaw').disabled");
  await click("zero-yaw"); await pause();
  assert.equal((await calls("zero_yaw")).length, 1);
  assert.match(await evaluate("document.getElementById('message').textContent"), /Yaw zeroed: heading \+45\.0° is now 0/);
  await click("nav-tune");
  await fill("wn-x", -1); await click("set-gains");
  assert.equal((await calls("set_pd_gains")).length, 0);
  await fill("wn-x", 0.5);
  await evaluate("(()=>{const b=document.getElementById('wn-y');b.value='7';b.dispatchEvent(new Event('input'))})()");
  assert.equal(await evaluate("document.getElementById('wn-y-slider').value"), "3");
  assert.ok(await evaluate("document.getElementById('wn-y').classList.contains('override')"));
  await click("set-gains"); await pause();
  assert.equal((await calls("set_pd_gains")).at(-1).args.gains.wn[1], 7);
  await evaluate("(()=>{const s=document.getElementById('wn-y-slider');s.value='0.5';s.dispatchEvent(new Event('input'))})()");
  assert.equal(await evaluate("document.getElementById('wn-y').value"), "0.5");
  assert.ok(!(await evaluate("document.getElementById('wn-y').classList.contains('override')")));
  for (const kind of ["lqr", "mpc", "exmpc"]) {
    await fill(`${kind}-q-0`, -1); await click(`set-${kind}`);
    assert.equal((await calls("set_controller_weights")).filter(c=>c.args.weights.controller===kind).length, 0);
    await fill(`${kind}-q-0`, 100);
    for (let k=0;k<4;k++) await fill(`${kind}-r-${k}`, k+11);
    await click(`set-${kind}`); await pause();
    assert.deepEqual((await calls("set_controller_weights")).at(-1).args.weights.r, [11,12,13,14]);
  }
  const horizon = () => evaluate("(()=>{const e=document.getElementById('exmpc-horizon');return e.className+'|'+e.textContent})()");
  assert.match(await horizon(), /^warn small\|Horizon: N=1, no saved pdaqp solution/);
  for (const [k,v] of [95,110,95,10,10,10].entries()) await fill(`exmpc-q-${k}`, v);
  for (let k=0;k<4;k++) await fill(`exmpc-r-${k}`, 2);
  await click("set-exmpc"); await pause();
  assert.equal(await horizon(), "good small|Horizon: N=3, saved pdaqp solution (exmpc_N3_6e9ebc2e456c.npz)");
  assert.equal((await calls("set_controller_weights")).at(-1).args.weights.horizon, "auto");
  await fill("exmpc-choice", "exact"); await click("set-exmpc"); await pause();
  assert.equal((await calls("set_controller_weights")).at(-1).args.weights.horizon, "exact");
  assert.match(await horizon(), /^warn small\|Horizon: N=1,/);
  await fill("exmpc-choice", "saved"); await fill("exmpc-q-0", 100); await click("set-exmpc"); await pause();
  assert.match(await evaluate("document.getElementById('message').textContent"), /EXMPC weights refused: .*no saved N=3/);
  assert.match(await horizon(), /^warn small\|Horizon: N=1,/, "a refused Apply keeps the one in use");
  await fill("exmpc-q-0", 95); await click("set-exmpc"); await pause();
  assert.match(await horizon(), /^good small\|Horizon: N=3,/);
  await fill("exmpc-choice", "auto"); await click("set-exmpc"); await pause();
  assert.equal(await evaluate("document.getElementById('mpc-umin-0').closest('.card') === document.getElementById('set-mpc').closest('.card') && document.getElementById('mpc-q-0').closest('.card') === document.getElementById('set-mpc').closest('.card')"), true);
  assert.equal(await evaluate("!!document.getElementById('set-mpc-limits')"), false);
  const limitCalls = (await calls("set_mpc_limits")).length, weightCalls = (await calls("set_controller_weights")).length;
  await fill("mpc-umax-1", 0.06); await click("set-mpc"); await pause();
  assert.equal((await calls("set_mpc_limits")).length, limitCalls);
  assert.equal((await calls("set_controller_weights")).length, weightCalls);
  await fill("mpc-umax-1", 0.02); await fill("mpc-umin-3", -0.01); await click("set-mpc"); await pause();
  assert.equal((await calls("set_mpc_limits")).length, limitCalls + 1);
  assert.equal((await calls("set_controller_weights")).length, weightCalls + 1);
  const mpcLimits = (await calls("set_mpc_limits")).at(-1).args.limits;
  assert.deepEqual(mpcLimits.u_max, [0.05,0.02,0.05,0.05]); assert.deepEqual(mpcLimits.u_min, [-0.05,-0.05,-0.05,-0.01]);
  await fill("mpc-umin-2", 0); await fill("mpc-umax-2", 0); await click("set-mpc"); await pause();
  const zeroWheel = (await calls("set_mpc_limits")).at(-1).args.limits;
  assert.deepEqual([zeroWheel.u_min[2], zeroWheel.u_max[2]], [0, 0], "min = max = 0 holds a wheel at 0 Nm");
  await fill("mpc-umin-2", -0.05); await fill("mpc-umax-2", 0.05); await click("set-mpc"); await pause();
  await fill("sdre-tau", 0.06); await click("set-sdre"); await pause();
  assert.equal((await calls("set_sdre_settings")).length, 0);
  await fill("sdre-tau", 0.04); await click("set-sdre"); await pause();
  assert.equal((await calls("set_sdre_settings")).at(-1).args.settings.tau_max, 0.04);
  await fill("nmpc-rpm", 7000); await click("set-nmpc"); await pause();
  assert.equal((await calls("set_nmpc_settings")).length, 0);
  await fill("nmpc-rpm", 5000); await fill("nmpc-du-2", 0.01); await click("set-nmpc"); await pause();
  const nmpc = (await calls("set_nmpc_settings")).at(-1).args.settings;
  assert.equal(nmpc.rpm_max, 5000); assert.deepEqual(nmpc.du_max, [0,0,0.01,0]);
  await click("record"); await pause();
  assert.match((await calls("record_start")).at(-1).args.stamp, /^\d{4}-\d\d-\d\d_\d{6}$/);
  assert.equal((await calls("record_start")).at(-1).args.name, null, "empty name box uses the date and time");
  assert.equal(await evaluate("document.getElementById('record').getAttribute('aria-pressed')"), "true");
  assert.ok(await evaluate("document.getElementById('record-name').disabled"), "name is fixed while recording");
  await click("record"); await pause();
  assert.equal((await calls("record_stop")).length, 1);
  assert.equal(await evaluate("document.getElementById('record').getAttribute('aria-pressed')"), "false");
  await evaluate("(()=>{const i=document.getElementById('record-name');i.value=' step 10deg ';i.dispatchEvent(new Event('input'))})()");
  await click("record"); await pause();
  assert.equal((await calls("record_start")).at(-1).args.name, "step 10deg");
  await click("record"); await pause();
  assert.equal(await evaluate("localStorage.getItem('record-name')"), " step 10deg ", "the name is kept for the next run");
  await evaluate("(()=>{const i=document.getElementById('record-name');i.value='';i.dispatchEvent(new Event('input'))})()");
  await click("nav-fly");
  await radio("rw-ctrl", "nmpc"); await radio("rw-state", "HOVER"); await pause();
  assert.equal((await calls("rw_execute")).at(-1).args.goal.controller, "nmpc");
  await radio("rw-state", "STOP"); await pause();
  await radio("rw-ctrl", "pd");
  // THEOS-2 pass timing and fetch throttling use a controlled UTC clock.
  const moves = async () => (await calls("rw_execute")).length;
  const tick = seconds => evaluate(`__test.now += ${seconds} * 1000`);
  const armed = "document.getElementById('pass-fly').textContent === 'Cancel pass'";
  const leadIn = "document.getElementById('pass-now').textContent.includes('lead-in starts in')";
  let sent = await moves();
  await evaluate("__test.now = Math.floor(Date.now()/1000)*1000; __test.fetchFails=true");
  await fill("pass-scale", 1); await click("pass-fly"); await pause();
  assert.equal(await moves(), sent, "a 28° peak must not start");
  assert.match(await evaluate("document.getElementById('pass-summary').textContent"), /^CelesTrak did not answer in 10 s, using the TLE below · NORAD 58016/);
  await evaluate("__test.fetchFails=false"); await click("pass-fly"); await pause();
  assert.equal((await calls("theos2_fetch_tle")).length, 1, "a failed fetch still starts the cooldown");
  await tick(7200); await click("pass-fly"); await pause();
  const goodTle = await evaluate("document.getElementById('pass-tle').value");
  assert.match(goodTle, /^1 58016U.*\n2 58016 /);
  const fetches = (await calls("theos2_fetch_tle")).length;
  assert.equal(fetches, 2);
  await fill("pass-scale", 0.5);
  const searches = (await calls("theos2_pass")).length;
  await fill("pass-tle", "not a TLE"); await click("pass-fly");
  assert.equal((await calls("theos2_pass")).length, searches, "malformed input must not use the built-in orbit");
  await fill("pass-tle", goodTle);
  await evaluate("__test.passIn=-1"); await click("pass-fly");
  await waitFor("document.getElementById('message').textContent.includes('start time passed')");
  assert.equal(await moves(), sent, "an expired lead-in must not start mid-pass");
  assert.equal((await calls("theos2_pass")).at(-1).args.requireLeadIn, true);

  await evaluate("__test.passIn=2"); await click("pass-fly"); await waitFor(armed); await waitFor(leadIn);
  assert.equal(await moves(), sent, "the armed pass must wait for its first UTC second");
  await tick(2); await waitFor(`__test.calls.filter(c=>c.command==='rw_execute').length === ${sent + 1}`);
  const firstMove = (await calls("rw_execute")).at(-1).args;
  assert.equal(firstMove.passSecond, await evaluate("Date.now()/1000"));
  assert.deepEqual(firstMove.goal, {mode:"moveto",controller:"pd",roll:0,pitch:0,yaw:0});
  await tick(1); await waitFor(`__test.calls.filter(c=>c.command==='rw_execute').length === ${sent + 2}`);
  const scaled = (await calls("rw_execute")).at(-1).args.goal;
  assert.ok(Math.abs(scaled.roll - 14 * Math.PI / 180) < 1e-9 && Math.abs(scaled.pitch + 7 * Math.PI / 180) < 1e-9);
  await click("rw-stop"); sent = await moves(); await tick(1); await pause();
  assert.equal(await moves(), sent, "RW Stop must end the pass feed");

  await click("pass-fly"); await waitFor(armed); await click("disconnect"); await waitFor(`!(${armed})`);
  await click("pass-fly"); assert.match(await evaluate("document.getElementById('message').textContent"), /connect to the rig first/);
  await click("connect"); await waitFor("document.getElementById('link-dot').classList.contains('ok')");
  await tick(2); await pause(); await pause();
  assert.equal(await moves(), sent, "reconnecting must not resume an armed pass");
  await click("pass-fly"); await waitFor(armed);
  await fill("host", "replacement-rig"); await click("connect"); await waitFor(`!(${armed})`);
  await tick(2); await pause(); await pause();
  assert.equal(await moves(), sent, "replacing the link must not resume an armed pass");

  await click("pass-fly"); await waitFor(armed); await tick(3);
  await waitFor("document.getElementById('message').textContent.includes('missed a UTC sample')");
  assert.equal(await moves(), sent, "a missed first sample must not start mid-pass");

  await evaluate("__test.refusePassGoal=true"); await click("pass-fly"); await waitFor(armed);
  const stopsBeforeRefusal = (await calls("rw_stop")).length;
  await tick(2); await waitFor("document.getElementById('message').textContent.includes('pass refused')");
  assert.equal((await calls("rw_stop")).length, stopsBeforeRefusal + 1, "an unconfirmed sample must stop RW");
  await evaluate("__test.refusePassGoal=false");

  await evaluate("__test.holdPassGoal=true"); await click("pass-fly"); await waitFor(armed);
  await tick(2); await waitFor("typeof __test.releasePassGoal === 'function'");
  const failures = (await calls("set_wheel_failures")).length;
  await click("set-failures");
  await waitFor("document.getElementById('message').textContent.includes('Wheel Fail confirmed')");
  assert.equal((await calls("set_wheel_failures")).length, failures + 1, "Wheel Fail must not wait for the pass");
  assert.ok(await evaluate(armed), "Wheel Fail must not cancel the pass");
  await evaluate("__test.holdPassGoal=false; __test.releasePassGoal()");
  await click("rw-stop"); await waitFor(`!(${armed}) && __test.rw.state === 'STOP'`);

  await evaluate("__test.holdPassGoal=true; delete __test.releasePassGoal");
  await click("pass-fly"); await waitFor(armed); await tick(2);
  await waitFor("typeof __test.releasePassGoal === 'function'");
  const switches = async () => (await evaluate("__test.calls.map(c=>c.command)")).filter(cmd => cmd === "connect" || cmd === "disconnect");
  const beforeSwitch = (await switches()).length;
  await click("connect"); await waitFor(`!(${armed})`);
  assert.deepEqual((await switches()).slice(beforeSwitch), ["disconnect"], "close the old link before draining");
  await evaluate("__test.holdPassGoal=false; __test.releasePassGoal()");
  await waitFor("document.getElementById('link-dot').classList.contains('ok') && __test.rw.state === 'STOP'");
  assert.deepEqual((await switches()).slice(beforeSwitch), ["disconnect", "disconnect", "connect"]);
  sent = await moves();

  await evaluate("__test.holdPass=true"); await click("pass-fly"); await pause();
  await click("stop"); await pause();
  await evaluate("__test.holdPass=false; const t0=Math.floor(Date.now()/1000)+2; __test.releasePass({aos:t0,los:t0,tle_epoch:t0,norad_id:58016,samples:[{t:t0,mode:'nadir',roll:0,pitch:0}]})");
  await tick(2); await pause();
  assert.equal(await moves(), sent, "STOP ALL during the pass search must cancel it");
  assert.equal((await calls("theos2_fetch_tle")).length, fetches, "CelesTrak at most every 2 h");
  await evaluate("delete __test.now");
  assert.equal(await evaluate("document.getElementById('amb-z-settings').disabled"), true);
  await radio("amb-mode", "z");
  assert.equal(await evaluate("document.getElementById('amb-weights').disabled"), true);
  assert.equal(await evaluate("document.getElementById('amb-z-settings').disabled"), false);
  await fill("amb-z-period-s", 0.05);
  const zCalls = (await calls("amb_execute")).length;
  await click("balance"); await pause();
  assert.equal((await calls("amb_execute")).length, zCalls, "a sample period under 0.1 s must not start Z");
  await fill("amb-z-period-s", 0.1); await fill("amb-z-kr-3", 0.08); await fill("amb-z-batch-s", 30);
  await radio("amb-run", "BALANCE"); await pause();
  assert.equal((await calls("amb_execute")).at(-1).args.goal.mode, "z");
  assert.deepEqual((await calls("amb_execute")).at(-1).args.goal.z, {kr:[.04,.04,.08],batch_s:30,period_s:.1,du_max:.002,d_track_tol:.001});
  assert.equal((await calls("amb_execute")).at(-1).args.goal.acc, 64);
  assert.equal(await evaluate("document.getElementById('amb-z-batch').textContent"), "37.5 of 30 s · 150 samples, one per 0.10 s");
  assert.equal(await evaluate("document.getElementById('amb-z-confirmed').textContent"), "Kr 0.040 / 0.040 / 0.080");
  assert.match(await evaluate("document.getElementById('amb-z-observability').textContent"), /^rank 3 · condition 2\.0e\+4 \(needs < 1e6\) · tilt span 3\.20° \/ 1\.80°$/);
  assert.equal(await evaluate("document.getElementById('amb-z-note').textContent"), "collecting");
  assert.match(await evaluate("document.getElementById('amb-z-result').textContent"), /^CoM .* masses moved/);
  await radio("amb-run", "STOP");
  await radio("amb-mode", "rls");
  assert.equal(await evaluate("document.getElementById('amb-rls-settings').hidden"), false);
  const railDefaults = await evaluate("[1,2,3,4].map(k => document.getElementById('amb-rls-rail-' + k).value)");
  assert.deepEqual(railDefaults.map(v => v.split(" ").map(Math.sign)),
    [[1, -1, -1], [1, 1, -1], [-1, 1, -1], [-1, -1, -1]]);
  for (const value of railDefaults) assert.ok(Math.abs(Math.hypot(...value.split(" ").map(Number)) - 1) < 1e-6);
  const rlsCalls = (await calls("amb_execute")).length;
  await fill("amb-rls-rail-1", "");
  await click("balance");
  assert.equal((await calls("amb_execute")).length, rlsCalls, "RLS requires rail calibration");
  for (const [index, axis] of ["1 0 0", "0 1 0", "0 0 1", "-1 0 0"].entries()) {
    await fill(`amb-rls-rail-${index + 1}`, axis);
  }
  await fill("amb-rls-com", "0 0 -1");
  await fill("amb-rls-max_step", "1.5");
  await click("balance"); await pause();
  const rlsGoal = (await calls("amb_execute")).at(-1).args.goal;
  assert.equal(rlsGoal.mode, "rls");
  assert.deepEqual(rlsGoal.rls, {
    rail_axes: [1, 0, 0, -1, 0, 1, 0, 0, 0, 0, 1, 0],
    wheel_inertia: [], desired_com: [0, 0, -.001], max_step: .0015,
  });
  await evaluate("Object.assign(__test.amb, {rls:{phase:'estimating',detail:'collecting',rank:7,windows:5,adjustments:0,com_std:[.0001,.0001,.0001],inertia:[3,3,4,0,0,0]}}); __test.emit()");
  await pause();
  assert.match(await evaluate("document.getElementById('amb-rls-status').textContent"), /estimating.*rank 7\/9/);
  await evaluate("Object.assign(__test.amb, {com_est:[.00123,.00234,-.00345],com_identified:false}); __test.emit()");
  await click("nav-graphs");
  // the CoM chart samples every 0.25 s and redraws on the next frame: poll, slow CI runners lag
  const comLegendJs = "[...document.querySelectorAll('#chart-com .u-value')].map(cell => cell.textContent).slice(-3).join(' ')";
  const comLegend = async () => (await evaluate(comLegendJs)).split(" ");
  await waitFor(`${comLegendJs} === "1.23 2.34 -3.45"`);
  assert.deepEqual(await comLegend(), ["1.23", "2.34", "-3.45"]);
  await evaluate("__test.amb.rls.phase = 'moving'; __test.emit()");
  await waitFor(`${comLegendJs} === "— — —"`);
  assert.deepEqual(await comLegend(), ["—", "—", "—"]);
  await click("nav-fly");
  await evaluate("delete __test.amb.rls");
  await radio("amb-run", "STOP");
  await radio("amb-mode", "xy");
  await fill("amb-du-max", 3.5); await fill("amb-track-tol", 0.5);
  const ambCount = (await calls("amb_execute")).length;
  for (const invalid of [0, -1, 1.5, 256]) {
    await fill("amb-acc", invalid); await click("balance"); await pause();
    assert.equal((await calls("amb_execute")).length, ambCount);
  }
  await fill("amb-acc", 255);
  await click("balance"); await pause();
  const goal = (await calls("amb_execute")).at(-1).args.goal;
  assert.equal(goal.weights.q.length, 10); assert.equal(goal.weights.r.length, 4);
  assert.equal(goal.acc, 255);
  assert.equal(await evaluate("document.getElementById('amb-acc-confirmed').textContent"), "255");
  assert.equal(goal.weights.du_max, 0.0035); assert.equal(goal.weights.d_track_tol, 0.0005);
  await fill("mass-1-rel-pos", 400); await click("mass-1-rel-move");
  await fill("mass-1-abs-pos", 500); await click("mass-1-abs-move");
  assert.equal((await calls("mass_move")).length, 0);
  await fill("mass-1-abs-pos", 250); await click("mass-1-abs-move"); await pause();
  assert.deepEqual((await calls("mass_move")).at(-1).args.goal, {motor:1,relative:false,position:0.25,speed:3000,acc:255});
  assert.ok((await calls("mass_alive")).length > 0);
  await click("mass-1-stop");
  assert.equal((await calls("mass_stop")).at(-1).args.motor, 1);
  await evaluate("__test.holdMass=true");
  await click("mass-2-abs-move"); await click("stop");
  const count = (await calls("mass_stop")).length;
  await evaluate("__test.releaseMass()"); await pause();
  assert.ok((await calls("mass_stop")).length > count, "a late accepted move must be stopped again");
  await click("mass-home"); await pause();
  assert.equal((await calls("amb_execute")).at(-1).args.goal.home_all, true);
  await click("stop");
  await pause();
  assert.equal(await evaluate("document.getElementById('engaged').textContent"), "idle");
  assert.equal(await evaluate("document.getElementById('stale').hidden"), true);
  await click("nav-graphs"); await pause();
  assert.ok(await evaluate("document.querySelector('#chart-power canvas') !== null"));
  for (const id of ["chart-com", "chart-z-batch", "chart-z-tilt"]) assert.ok(await evaluate(`document.querySelector('#${id} canvas') !== null`), id);
  await click("nav-plot"); await pause();
  const panes = () => evaluate("document.querySelectorAll('#plot-panes .plot-pane').length");
  const signal = id => evaluate(`document.querySelector('[data-signal="${id}"]').click()`);
  assert.equal(await panes(), 1, "roll, pitch, yaw share one pane");
  const legend = "[...document.querySelectorAll('#plot-panes .plot-pane')[0].querySelectorAll('.u-label')].map(l=>l.textContent).slice(1)";
  assert.deepEqual(await evaluate(legend), ["roll", "roll setpoint", "pitch", "pitch setpoint", "yaw", "yaw setpoint"], "each angle brings its setpoint");
  const stroke = (k) => `document.querySelectorAll('#plot-panes .plot-pane')[0].querySelectorAll('.u-series')[${k}].querySelector('.u-marker').style.borderColor`;
  assert.equal(await evaluate(stroke(2)), await evaluate(stroke(1)), "the setpoint wears its angle's colour");
  await signal("goal-roll"); await pause();
  assert.ok(!(await evaluate(legend)).includes("roll setpoint"), "a picked goal replaces the automatic setpoint");
  await signal("goal-roll"); await pause();
  assert.equal(await evaluate("document.querySelectorAll('#plot-signals input').length"), 49);
  await signal("power-1"); await pause();
  assert.equal(await panes(), 2, "a second unit gets its own pane, never a second y axis");
  assert.equal(await evaluate("document.getElementById('plot-count').textContent"), "4 of 8");
  const rollColour = "document.querySelector('[data-signal=\"roll\"]').parentElement.querySelector('i').style.background";
  const colourBefore = await evaluate(rollColour);
  await signal("pitch"); await pause();
  assert.equal(await evaluate(rollColour), colourBefore, "removing a signal must not repaint the others");
  for (const id of ["rpm-1", "vin-1", "mass-1"]) await signal(id);
  await pause();
  assert.equal(await panes(), 4);
  assert.equal(await evaluate("document.querySelector('[data-signal=\"x_rate\"]').click(), document.querySelector('[data-signal=\"x_rate\"]').checked"), false, "a fifth unit is refused");
  await signal("rpm-1"); await signal("vin-1"); await signal("mass-1"); await signal("power-1"); await signal("pitch"); await pause();
  await evaluate("(()=>{const s=document.getElementById('plot-search');s.value='power';s.dispatchEvent(new Event('input'))})()");
  assert.equal(await evaluate("[...document.querySelectorAll('#plot-signals label')].filter(l=>!l.hidden).length"), 4);
  await evaluate("(()=>{const s=document.getElementById('plot-search');s.value='';s.dispatchEvent(new Event('input'))})()");
  await click("plot-in"); await pause();
  assert.match(await evaluate("document.getElementById('plot-view').textContent"), /^Frozen · 15 s/);
  await click("plot-pause"); await pause();
  assert.match(await evaluate("document.getElementById('plot-view').textContent"), /^Live · 30 s/);
  // RW control folded into the Plot tab: shares controller and setpoint with the Fly card
  await evaluate("document.querySelector('#plot-rw > summary').click()"); await pause();
  assert.ok(await evaluate("document.getElementById('plot-rw').open"));
  await evaluate("(()=>{const s=document.getElementById('plot-rw-ctrl');s.value='lqr';s.dispatchEvent(new Event('change'))})()");
  assert.ok(await evaluate("document.querySelector('input[name=rw-ctrl][value=lqr]').checked"), "mini controller drives the Fly radio");
  await evaluate("(()=>{const i=document.getElementById('plot-sp-pitch');i.value='4.5';i.dispatchEvent(new Event('input'))})()");
  assert.equal(await evaluate("document.getElementById('sp-pitch').value"), "4.5");
  await click("plot-rw-move"); await pause();
  const moveGoal = (await calls("rw_execute")).at(-1).args.goal;
  assert.equal(moveGoal.mode, "moveto"); assert.equal(moveGoal.controller, "lqr");
  assert.ok(Math.abs(moveGoal.pitch - 4.5 * Math.PI / 180) < 1e-9);
  assert.match(await evaluate("document.getElementById('plot-rw-summary').textContent"), /^MOVETO LQR → \+?0\.0 \/ \+4\.5 \/ \+?0\.0°/);
  await click("plot-rw-stop"); await pause();
  assert.match(await evaluate("document.getElementById('plot-rw-summary').textContent"), /^STOP/);
  await evaluate("document.querySelector('input[name=rw-ctrl][value=pd]').click()");
  assert.equal(await evaluate("document.getElementById('plot-rw-ctrl').value"), "pd", "Fly radio updates the mini controller");
  for (const width of [1440,1100,480]) {
    await call("Emulation.setDeviceMetricsOverride", { width, height: 900, deviceScaleFactor: 1, mobile: false });
    await pause();
    assert.ok(await evaluate("document.documentElement.scrollWidth <= innerWidth"), `Plot overflow at ${width}`);
  }
  await call("Emulation.setDeviceMetricsOverride", { width: 1100, height: 900, deviceScaleFactor: 1, mobile: false });
  await click("nav-fly");
  for (const width of [1440,1100,480]) {
    await call("Emulation.setDeviceMetricsOverride", { width, height: 900, deviceScaleFactor: 1, mobile: false });
    await pause();
    assert.ok(await evaluate("document.documentElement.scrollWidth <= innerWidth"), `overflow at ${width}`);
  }
  // Saving either controller must persist independently and never start a goal.
  await fill("amb-q-1", 123); await fill("amb-q-10", 321); await fill("amb-r-1", 17);
  const beforeSave = (await calls("amb_execute")).length;
  await click("save-amb-mpc");
  const savedMpc = await evaluate("localStorage.getItem('amb-mpc-weights')");
  assert.ok(savedMpc);
  await fill("amb-r-1", 0); await click("save-amb-mpc");
  assert.equal(await evaluate("localStorage.getItem('amb-mpc-weights')"), savedMpc);
  await fill("amb-r-1", 17);
  await radio("amb-ctrl", "lqi");
  assert.equal(await evaluate("document.getElementById('amb-lqi-weights').disabled"), false);
  assert.equal(await evaluate("document.getElementById('amb-weights').disabled"), true);
  await fill("amb-lqi-q-1", 80); await fill("amb-lqi-q-10", 60);
  await fill("amb-lqi-r-1", 0); await click("save-amb-lqi"); await click("balance");
  assert.equal(await evaluate("localStorage.getItem('amb-lqi-weights')"), null);
  assert.equal((await calls("amb_execute")).length, beforeSave);
  await fill("amb-lqi-r-1", 250); await click("save-amb-lqi");
  assert.equal((await calls("amb_execute")).length, beforeSave);
  assert.equal(await evaluate("localStorage.getItem('amb-mpc-weights')"), savedMpc);
  await click("balance"); await pause();
  const lqiGoal = (await calls("amb_execute")).at(-1).args.goal;
  assert.equal(lqiGoal.controller, "lqi");
  assert.equal(lqiGoal.lqi_weights, undefined);
  assert.deepEqual(lqiGoal.weights, {q:[80,100,50,50,5,5,5,5,5,60],r:[250,5000,5000,5000],du_max:.002,d_track_tol:.001});
  await click("amb-stop");
  await radio("amb-ctrl", "mpc");
  await fill("amb-q-1", 124);
  await evaluate("window.__originalSetItem=Storage.prototype.setItem; Storage.prototype.setItem=function(){throw new DOMException('quota', 'QuotaExceededError')}");
  await click("save-amb-mpc");
  assert.match(await evaluate("document.getElementById('message').textContent"), /not saved/);
  assert.equal(await evaluate("localStorage.getItem('amb-mpc-weights')"), savedMpc);
  await evaluate("Storage.prototype.setItem=window.__originalSetItem");
  const reload = async () => {
    const previousOrigin = await evaluate("performance.timeOrigin");
    await call("Page.reload");
    for (let i=0;i<50;i++) {
      try { if (await evaluate(`performance.timeOrigin !== ${previousOrigin} && !!document.getElementById('exmpc-r-3')`)) return; } catch {}
      await pause();
    }
    assert.fail("UI did not reload");
  };
  await reload();
  assert.equal((await calls("amb_execute")).length, 0, "restoring saved weights must not start balancing");
  assert.equal(await evaluate("document.getElementById('amb-q-1').value"), "123");
  assert.equal(await evaluate("document.getElementById('amb-q-10').value"), "321");
  assert.equal(await evaluate("document.getElementById('amb-du-max').value"), "3.5");
  assert.equal(await evaluate("document.getElementById('amb-lqi-r-1').value"), "250");
  assert.equal(await evaluate("document.getElementById('amb-lqi-q-10').value"), "60");
  await click("connect"); await radio("amb-ctrl", "lqi"); await click("balance"); await pause();
  assert.deepEqual((await calls("amb_execute")).at(-1).args.goal.weights, lqiGoal.weights);
  await click("amb-stop");
  await evaluate("localStorage.setItem('amb-lqi-weights', '{broken')");
  await reload();
  assert.equal((await calls("amb_execute")).length, 0);
  assert.equal(await evaluate("document.getElementById('amb-lqi-r-1').value"), "5000");
  assert.equal(await evaluate("document.getElementById('amb-q-1').value"), "123");
  assert.match(await evaluate("document.getElementById('amb-lqi-saved').textContent"), /invalid/);
  // Exercise the WebGL view and verify that each result belongs to the current TLE.
  const orbitLookups = async () => (await calls("theos2_pass")).filter(c => c.args.requireLeadIn === false);
  const referenceCsv = await readFile(new URL("../../AOCS_package/HIL_export/theos2_orbit.csv", import.meta.url), "utf8");
  const referenceSamples = referenceCsv.trim().split("\n").length - 1;
  await evaluate(`(() => {
    const gl = WebGL2RenderingContext.prototype;
    const draw = gl.drawArrays;
    __test.referenceDraws = 0;
    gl.drawArrays = function (mode, first, count) {
      if (mode === this.LINE_STRIP && count === ${referenceSamples}) __test.referenceDraws++;
      draw.call(this, mode, first, count);
    };
  })()`);
  await fill("pass-tle", ""); await click("nav-orbit");
  await waitFor("document.getElementById('globe-pass').textContent.includes('AOS')");
  await waitFor("document.getElementById('globe-where').textContent.startsWith('11.00°N')");
  await click("globe-gs-view");
  await waitFor("document.getElementById('globe-reference-date').textContent !== ''");
  const referenceDate = await evaluate("(({textContent, title}) => ({textContent, title}))(document.getElementById('globe-reference-date'))");
  assert.equal(referenceDate.textContent, `· ${referenceCsv.split("\n")[1].slice(0, 10)} UTC`, referenceDate.title);
  assert.equal(await evaluate("document.getElementById('globe-reference').disabled"), false);
  await waitFor("__test.referenceDraws >= 2");
  await click("globe-reference"); await evaluate("__test.referenceDraws = 0"); await pause();
  assert.equal(await evaluate("__test.referenceDraws"), 0, "the toggle hides both MATLAB lines");
  await click("globe-reference"); await waitFor("__test.referenceDraws >= 2");
  const track = (await calls("theos2_track")).find(c => c.args.step === 20).args;
  assert.ok(Number.isInteger(track.start) && Number.isInteger(track.end));
  assert.ok(track.end - track.start > 8000, "the line covers half an orbit back and one ahead");

  await evaluate("__test.holdOrbitPass=true"); await fill("pass-tle", goodTle);
  await waitFor("typeof __test.releaseOrbitPass === 'function'");
  await waitFor("document.getElementById('globe-where').textContent.startsWith('22.00°N')");
  assert.equal(await evaluate("document.getElementById('globe-pass').textContent"), "Next pass: —");
  await evaluate("__test.orbitPassFails=true"); await fill("pass-tle", "");
  await waitFor("document.getElementById('globe-pass').textContent.includes('No qualifying pass')");
  const lookups = (await orbitLookups()).length;
  await evaluate("__test.releaseOrbitPass()"); await pause(); await pause();
  assert.equal(await evaluate("document.getElementById('globe-pass').textContent"), "Next pass: No qualifying pass");
  assert.equal((await orbitLookups()).length, lookups, "a failed search must wait before retrying");

  await fill("pass-tle", "not a TLE");
  await waitFor("document.getElementById('globe-tle').textContent.startsWith('Invalid TLE')");
  assert.equal(await evaluate("document.getElementById('globe-where').textContent"), "—");
  assert.equal((await orbitLookups()).length, lookups, "invalid input must not use the built-in orbit");

  const motionCalls = () => evaluate("__test.calls.filter(c => ['rw_execute','rw_stop','stop_all','amb_execute','mass_move'].includes(c.command)).length");
  const beforePreview = await motionCalls();
  await call("Emulation.setDeviceMetricsOverride", { width: 390, height: 844, deviceScaleFactor: 1, mobile: false });
  await evaluate(`(() => {
    __test.orbitPassFails = false;
    __test.now = 1793806553000;
    const t = __test.now / 1000;
    __test.attitudePass = { aos: t, los: t, tle_epoch: t-86400, samples: [
      { t, mode: 'track', roll: 12, pitch: -8 },
      { t: t+1, mode: 'slew', roll: -4, pitch: 16 },
    ] };
  })()`);
  await fill("pass-scale", 0.5); await fill("pass-tle", ""); await click("globe-simulate");
  await waitFor("document.getElementById('orbit-attitude-status').textContent.startsWith('Tracking')");
  await waitFor("document.getElementById('orbit-attitude-position').textContent.includes('11.00°N 101.00°E')");
  assert.equal(await evaluate("document.getElementById('orbit-attitude-view').hidden"), false);
  assert.match(await evaluate("document.getElementById('orbit-satellite-angles').textContent"), /Roll \+12\.0° · Pitch -8\.0°/);
  assert.match(await evaluate("document.getElementById('orbit-rig-angles').textContent"), /Roll \+6\.0° · Pitch -4\.0°/);
  await tick(1);
  await waitFor("document.getElementById('orbit-attitude-status').textContent.startsWith('Slew')");
  await waitFor("document.getElementById('globe-pass').textContent.includes('AOS')");
  await fill("pass-scale", 0.75);
  await waitFor("document.getElementById('orbit-rig-angles').textContent.includes('Roll -3.0° · Pitch +12.0°')");
  assert.equal(await motionCalls(), beforePreview, "preview must issue no motion commands");
  assert.ok(await evaluate("document.documentElement.scrollWidth <= innerWidth"), "Orbit preview must fit a phone");
  assert.ok(await evaluate("document.getElementById('orbit-rig-angles').getBoundingClientRect().bottom < document.querySelector('footer').getBoundingClientRect().top"), "rig angles must be visible above the dock");
  await click("globe-simulate");
  assert.equal(await evaluate("document.getElementById('orbit-attitude').hidden"), true);

  await fill("pass-tle", "not a TLE");
  await evaluate(`(() => {
    const clock = performance.now.bind(performance);
    __test.replayNow = clock();
    performance.now = () => __test.replayNow ?? clock();
  })()`);
  await click("globe-replay");
  await waitFor("document.getElementById('orbit-attitude-status').textContent === 'Slew · MATLAB replay ×12'");
  assert.equal(await evaluate("document.getElementById('globe-time').textContent"), "MATLAB replay · 2026-11-04 15:34:53Z");
  assert.equal(await evaluate("document.getElementById('orbit-attitude-position').textContent"), "2026-11-04 15:34:53Z · 6.08°N 99.16°E · 627 km");
  assert.equal(await evaluate("document.getElementById('globe-pass').hidden"), true);
  await waitFor("!document.getElementById('globe-sat').hidden");
  const initialMarker = await evaluate("document.getElementById('globe-sat').style.transform");
  await evaluate("__test.replayNow += 2000");
  await waitFor("document.getElementById('orbit-satellite-angles').textContent.includes('Roll -7.7° · Pitch +12.2°')");
  assert.equal(await evaluate("document.getElementById('globe-where').textContent"), "7.55°N 98.86°E · 627 km");
  assert.equal(await evaluate("document.getElementById('orbit-attitude-position').textContent"), "2026-11-04 15:35:17Z · 7.55°N 98.86°E · 627 km");
  assert.match(await evaluate("document.getElementById('globe-look').textContent"), /el \+39\.4° · 929 km/);
  assert.notEqual(await evaluate("document.getElementById('globe-sat').style.transform"), initialMarker);
  assert.match(await evaluate("document.getElementById('orbit-rig-angles').textContent"), /Roll -5\.8° · Pitch \+9\.2°/);
  await evaluate("__test.replayNow += 20000");
  await waitFor("document.getElementById('orbit-attitude-status').textContent === 'MATLAB replay complete'");
  await click("globe-replay");
  await waitFor("document.getElementById('orbit-attitude-status').textContent === 'Slew · MATLAB replay ×12'");
  await click("globe-simulate");
  await waitFor("document.getElementById('orbit-attitude-status').textContent === 'Invalid TLE'");
  assert.equal(await evaluate("document.getElementById('globe-time').textContent"), "2026-11-04 15:35:54Z");
  assert.equal(await evaluate("document.getElementById('globe-pass').hidden"), false);
  assert.equal(await motionCalls(), beforePreview, "MATLAB playback must issue no motion commands");

  // Orbit replay speed: a new speed goes on from the second shown, Pause holds it.
  const status = "document.getElementById('orbit-attitude-status').textContent";
  const globeTime = "document.getElementById('globe-time').textContent";
  const choose = (id, value) => evaluate(`(() => { const s = document.getElementById(${JSON.stringify(id)}); s.value = ${JSON.stringify(String(value))}; s.dispatchEvent(new Event('change')); })()`);
  await click("globe-replay");
  await waitFor(`${status} === 'Slew · MATLAB replay ×12'`);
  await choose("globe-replay-speed", 2);
  await waitFor(`${status} === 'Slew · MATLAB replay ×2'`);
  await evaluate("__test.replayNow += 2000");
  await waitFor(`${globeTime} === 'MATLAB replay · 2026-11-04 15:34:57Z'`);
  await click("globe-replay-pause");
  await waitFor(`${status} === 'Slew · MATLAB replay ×2 · paused'`);
  await evaluate("__test.replayNow += 5000"); await pause();
  assert.equal(await evaluate(globeTime), "MATLAB replay · 2026-11-04 15:34:57Z", "a paused replay holds its second");
  await click("globe-replay-pause");
  await waitFor(`${status} === 'Slew · MATLAB replay ×2'`);
  await choose("globe-replay-speed", 12);
  await click("globe-simulate");
  assert.equal(await motionCalls(), beforePreview, "replay speed and pause must issue no motion commands");

  // Plot: fly the MATLAB pass now (not at its UTC); the Orbit tab follows the flight.
  const lastGoal = "__test.calls.filter(c => c.command === 'rw_execute').at(-1).args.goal";
  await click("connect"); await waitFor("document.getElementById('link-dot').classList.contains('ok')");
  await click("nav-plot");
  await evaluate("document.getElementById('plot-rw').open = true");
  await choose("plot-fly-speed", 2);
  let flown = await moves();
  await fill("pass-scale", 1); await click("plot-fly"); await pause();
  assert.equal(await moves(), flown, "a 28.6° peak must not fly");
  assert.match(await evaluate("document.getElementById('message').textContent"), /past 25°/);
  await fill("pass-scale", 0.5); await click("plot-fly");
  await waitFor(`__test.calls.filter(c => c.command === 'rw_execute').length > ${flown}`);
  const flightStart = (await calls("rw_execute")).at(-1).args;
  assert.equal(flightStart.passSecond, undefined, "the MATLAB flight is not tied to UTC seconds");
  assert.equal(flightStart.goal.mode, "moveto");
  assert.equal(flightStart.goal.controller, await evaluate("document.getElementById('plot-rw-ctrl').value"));
  assert.ok(Math.abs(flightStart.goal.roll) < 1e-9 && Math.abs(flightStart.goal.pitch) < 1e-9 && flightStart.goal.yaw === 0);
  assert.equal(await evaluate("document.getElementById('plot-fly').textContent"), "Cancel flight");
  await evaluate("__test.replayNow += 2000"); // 4 s of the pass at ×2: 15:34:57, scaled ×0.5
  await waitFor(`Math.abs(${lastGoal}.roll - (-0.27518695652436 * 0.5 * Math.PI / 180)) < 1e-9`);
  assert.ok(Math.abs(await evaluate(`${lastGoal}.pitch`) - 0.462594802868023 * 0.5 * Math.PI / 180) < 1e-9);
  assert.match(await evaluate("document.getElementById('plot-fly-now').textContent"), /^Slew · 0:04 \/ 3:30 of the pass · ×2 · roll -0\.1° pitch \+0\.2°$/);
  await choose("plot-fly-speed", 5);
  await click("nav-orbit");
  await waitFor(`${status} === 'Slew · rig flying MATLAB pass ×5'`);
  assert.equal(await evaluate(globeTime), "MATLAB replay · 2026-11-04 15:34:57Z", "a new flight speed keeps the second");
  assert.equal(await evaluate("document.getElementById('globe-replay-speed').value"), "5");
  assert.equal(await evaluate("document.getElementById('globe-replay-speed').disabled"), true, "the flight's speed is set in Plot");
  assert.equal(await evaluate("document.getElementById('globe-replay').disabled"), true);
  await click("globe-replay-pause"); await click("globe-simulate"); await pause();
  assert.equal(await evaluate("document.getElementById('plot-fly').textContent"), "Cancel flight", "Orbit buttons must not end a flight");
  await click("nav-plot");
  await click("plot-rw-stop");
  await waitFor("document.getElementById('plot-fly').textContent === 'Fly MATLAB pass'");
  flown = await moves();
  await evaluate("__test.replayNow += 3000"); await pause(); await pause();
  assert.equal(await moves(), flown, "RW Stop must end the MATLAB flight");
  await fill("pass-scale", 0.75);
  await click("nav-orbit");
  await click("globe-simulate"); await click("globe-simulate");
  await evaluate("delete __test.replayNow");
  await evaluate("delete __test.now");
  await click("nav-fly"); await pause();
  // Bluetooth needs no address; the certificate prompt goes on with the same link
  const savedHost = await evaluate("localStorage.getItem('host')"), connects = (await calls("connect")).length;
  await evaluate("__test.unknownHost=true"); await click("connect-bluetooth"); await waitFor("!document.getElementById('trust').hidden");
  await click("trust-connect"); await waitFor("document.getElementById('link-text').textContent === 'Bluetooth'");
  assert.deepEqual((await calls("connect")).slice(connects).map(c => [c.args.host, c.args.trust]), [["bluetooth", null], ["bluetooth", "AA:BB"]]);
  assert.equal(await evaluate("localStorage.getItem('host')"), savedHost, "Bluetooth must not replace the saved address");
  await waitFor("document.getElementById('battery-voltage').textContent === '14.70 V'"); await pause();
  await radio("rw-state", "STOP"); await pause(); await radio("rw-state", "HOVER");
  await waitFor("document.getElementById('rw-confirmation').textContent.includes('confirmed: HOVER')");
  await click("rw-stop"); await pause();
  if (process.env.HIL_UI_SCREENSHOT) {
    const {data} = await call("Page.captureScreenshot", {format:"png"});
    await writeFile(process.env.HIL_UI_SCREENSHOT, Buffer.from(data,"base64"));
  }
  assert.deepEqual(errors, []);
  console.log("PASS: selectors and feedback, Q/R and LQI validation, saved weights, storage recovery, xy/z, manual bounds and late-stop, telemetry, layout, THEOS-2 pass, TLE and Orbit, replay speed and MATLAB flight");
} finally {
  ws?.close(); chrome.kill("SIGTERM");
  await new Promise(resolve => chrome.once("exit", resolve));
  await rm(profile, { recursive: true, force: true, maxRetries: 6, retryDelay: 100 });
}
