// The operator page: the tabs, STOP ALL, and one 10 Hz refresh of every card
// from `live`. One module per card, the same split as src-tauri/src:
// link.ts (Settings), fly.ts + rw.ts + amb.ts (Fly), graphs.ts, tune.ts.
import { invoke } from "@tauri-apps/api/core";
import { $, remember, say } from "./core/dom";
import { setupZeroYaw, showAttitude } from "./tabs/fly";
import { setupGraphs, showGraphs, showNumbers, showSupply } from "./tabs/graphs";
import { setupLink } from "./link";
import { live, type Attitude, type Masses, type Wheels, type RwStatus, type AmbStatus } from "./core/live";
import { ambGoal, setupAmb, showAmb } from "./nodes/amb";
import { rwGoal, rwStop, setupRw, showRw } from "./nodes/rw";
import { stopMatlabFly } from "./nodes/matlab-fly";
import { stopPass } from "./nodes/pass";
import { dropManual, manualHeld, setupTune, readSettings } from "./tabs/tune";
import { forgetMasses, massesMoving, setupMasses, showMasses } from "./nodes/masses";
import { takeCounts, watch } from "./core/watch";
import { setupRecord } from "./core/record";
import { setupPlot, showPlot } from "./tabs/plot";
import { setupGlobe, showGlobe } from "./tabs/globe";

const REFRESH_MS = 100;
const RATES_S = 2;

// ---- tabs ----

function showTab(tab: string) {
  document.querySelectorAll<HTMLElement>("[role=tab]").forEach((b) => b.setAttribute("aria-selected", String(b.dataset.tab === tab)));
  document.querySelectorAll<HTMLElement>(".panel").forEach((p) => (p.hidden = p.id !== `tab-${tab}`));
  showGraphs(tab === "graphs");
  showPlot(tab === "plot");
  showGlobe(tab === "orbit");
  remember("tab", tab);
}
document.querySelectorAll<HTMLElement>("[role=tab]").forEach((b) => (b.onclick = () => showTab(b.dataset.tab!)));

// ---- STOP ALL: the masses, RW and AMB at once, no question first ----

async function stopAll() {
  stopPass(undefined, true);
  stopMatlabFly(undefined, true);
  forgetMasses();
  live.rwRequested = live.ambRequested = "STOP";
  document.querySelectorAll<HTMLInputElement>('input[name="rw-state"], input[name="amb-run"]').forEach((r) => (r.checked = r.value === "STOP"));
  // not waiting for a held Manual's Execute first: on a weak link it can hang
  const lateManual = dropManual();
  try {
    const r = await invoke<{ ok: boolean; lines: string[] }>("stop_all");
    say(`STOP ALL: ${r.lines.join(" · ")}`);
  } catch (e) {
    say(`STOP ALL: ${e}`);
  }
  // a Manual Execute that was still on its way: stop it once more when it lands
  if (lateManual) lateManual.then(rwStop);
}
$("stop").onclick = stopAll;

// the phone screen goes off or the app goes to the background: stop, the
// operator cannot see the rig from the app any more
document.addEventListener("visibilitychange", () => {
  if (!document.hidden) return;
  const late = stopPass("THEOS-2 pass cancelled: the app went to the background", true);
  const flightLate = stopMatlabFly("MATLAB flight cancelled: the app went to the background", true);
  if (late || flightLate || rwGoal.running || ambGoal.running || manualHeld() || massesMoving() ||
      (live.rw && live.rw.state !== "STOP") || (live.amb && live.amb.state !== "STOP")) stopAll();
});

// ---- streams ----

function onConnected() {
  // a stream's error, cleared when it flows again (unless another message came since)
  const lost = (what: string) => (e: string) => {
    if (e) say(`${what}: ${e}`);
    else if ($("message").textContent?.startsWith(`${what}:`)) say("");
  };
  watch<Attitude>("watch_attitude", (a) => (live.attitude = a), lost("attitude"));
  watch<Wheels>("watch_wheels", (w) => (live.wheels = w), lost("wheels"));
  watch<Masses>("watch_masses", (m) => { live.masses = m; live.massAt = performance.now(); }, lost("masses"));
  watch<RwStatus>("watch_rw", (s) => { live.rw = s; live.rwAt = performance.now(); }, lost("RW status"));
  watch<AmbStatus>("watch_amb", (s) => { live.amb = s; live.ambAt = performance.now(); }, lost("AMB status"));
  readSettings().catch(() => {});
}

function onDisconnected() {
  const passLate = stopPass("THEOS-2 pass cancelled: the rig connection changed");
  const flightLate = stopMatlabFly("MATLAB flight cancelled: the rig connection changed");
  const late = passLate || flightLate ? Promise.all([passLate, flightLate]).then(() => {}) : undefined;
  rwGoal.forget();
  ambGoal.forget();
  live.attitude = live.wheels = live.masses = null;
  live.rw = live.amb = null;
  live.massAt = live.rwAt = live.ambAt = 0;
  live.rwRequested = live.ambRequested = null;
  forgetMasses();
  return late;
}

// ---- one refresh of every card ----

function engaged(): string {
  const parts: string[] = [];
  if (live.rw && rwGoal.running) parts.push(`RW ${live.rw.state.toLowerCase()}${live.rw.holding ? " holding" : ""}`);
  if (live.amb && ambGoal.running) parts.push(live.amb.homing ? "Home all" : live.amb.zeroing ? "masses to zero" : live.amb.centering ? "AMB centering" : `AMB step ${live.amb.cycle}`);
  return parts.join(" · ") || "idle";
}

let ratesAt = performance.now();
setInterval(() => {
  showAttitude();
  showRw();
  showAmb();
  showSupply();
  showMasses();
  $("engaged").textContent = engaged();
  $("stale").hidden = !(rwGoal.stale() || ambGoal.stale());
  const now = performance.now();
  if (now - ratesAt >= RATES_S * 1000) {
    showNumbers(takeCounts(), (now - ratesAt) / 1000);
    ratesAt = now;
  }
}, REFRESH_MS);

setupLink(onConnected, onDisconnected);
setupRw();
setupZeroYaw();
setupAmb();
setupTune();
setupMasses();
setupGraphs();
setupRecord();
setupPlot();
setupGlobe();
showTab(remember("tab") ?? "settings");
