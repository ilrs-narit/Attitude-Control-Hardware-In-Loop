// The Plot tab: one big plot of the signals the operator picks, like PlotJuggler.
//
// Every signal is sampled from `live` on one 30 Hz clock into a 5 min ring, so
// a signal added later already has its history. Each unit gets its own pane
// on a shared time axis (one y axis per pane). Drag or scroll to zoom, which
// freezes the view; sampling goes on, Live returns to the newest data.
import uPlot from "uplot";
import "uplot/dist/uPlot.min.css";
import { $, deg, fmt, remember, say, type Num } from "../core/dom";
import { live, type AmbStatus, type Attitude, type Masses, type RwStatus, type Wheels } from "../core/live";

const SAMPLE_MS = 33;
const DRAW_MS = 66;
const HISTORY_S = 300;
const CAPACITY = Math.ceil((HISTORY_S * 1000) / SAMPLE_MS) + 1;
const STALE_MS = 1000; // a stream that stopped shows a gap, not a flat line
const MAX_SIGNALS = 8; // the validated categorical slots
const MAX_PANES = 4;
const MIN_ZOOM_S = 0.05;
const LEGEND_PX = 34;
const TIME_AXIS_PX = 36; // tick labels of the bottom pane, its axis title is below them

type Snapshot = {
  attitude: Attitude | null;
  wheels: Wheels | null;
  masses: Masses | null;
  rw: RwStatus | null;
  amb: AmbStatus | null;
};
/** `setpoint`: the id of the signal drawn with it, dashed in its colour, without being picked */
type Signal = { id: string; group: string; name: string; unit: string; dashed?: boolean; setpoint?: string; read: (s: Snapshot) => Num };
/** One drawn line: a picked signal, or the setpoint of one in the same colour */
type Line = { signal: number; slot: number; dashed: boolean; label: string };
type Pane = { unit: string; lines: Line[]; plot: uPlot; el: HTMLElement };

const mm = (v: Num | undefined) => (v === null || v === undefined ? null : v * 1000);
const mNm = mm;
const degrees = (v: Num | undefined) => (v === null || v === undefined ? null : deg(v));
const item = (a: Num[] | undefined, k: number, length: number) => (a && a.length === length ? a[k] : null);
const running = (status: { state: string } | null) => !!status && status.state !== "STOP";

function goal(k: number): Num {
  if (live.rwGoal) return live.rwGoal[k];
  return live.ambGoal && k < 2 ? live.ambGoal[k] : null;
}

function buildSignals(): Signal[] {
  const axes = ["x", "y", "z"], wheels = [0, 1, 2, 3];
  const angles = ["roll", "pitch", "yaw"] as const, rates = ["x_rate", "y_rate", "z_rate"] as const;
  const three = (id: string, group: string, name: string, unit: string, read: (s: Snapshot, k: number) => Num, dashed = false): Signal[] =>
    axes.map((axis, k) => ({ id: `${id}-${axis}`, group, name: `${name} ${axis}`, unit, dashed, read: (s) => read(s, k) }));
  const four = (id: string, group: string, name: string, unit: string, read: (s: Snapshot, k: number) => Num, dashed = false): Signal[] =>
    wheels.map((k) => ({ id: `${id}-${k + 1}`, group, name: `${name} ${k + 1}`, unit, dashed, read: (s) => read(s, k) }));
  return [
    ...angles.map((name) => ({ id: name, group: "Attitude", name, unit: "deg", setpoint: `goal-${name}`, read: (s: Snapshot) => degrees(s.attitude?.[name]) })),
    ...angles.map((name, k) => ({ id: `goal-${name}`, group: "Attitude", name: `${name} goal`, unit: "deg", dashed: true, read: () => goal(k) })),
    ...rates.map((rate, k) => ({ id: rate, group: "Body rate", name: `rate ${axes[k]}`, unit: "deg/s", read: (s: Snapshot) => degrees(s.attitude?.[rate]) })),
    ...three("torque-meas", "Body torque", "measured", "mNm", (s, k) => mNm(item(s.rw?.measured_torque, k, 3))),
    ...three("torque-cmd", "Body torque", "commanded", "mNm", (s, k) => mNm(item(s.rw?.torque, k, 3)), true),
    ...four("power", "Motor power", "motor", "W", (s, k) => item(s.wheels?.power, k, 4)),
    ...four("rpm", "Wheel speed", "wheel", "rpm", (s, k) => item(s.wheels?.rpm, k, 4)),
    ...four("wheel-meas", "Wheel torque", "measured", "mNm", (s, k) => mNm(item(s.wheels?.torque, k, 4))),
    ...four("wheel-cmd", "Wheel torque", "commanded", "mNm", (s, k) => (running(s.rw) ? mNm(item(s.rw!.wheel_torques, k, 4)) : null), true),
    ...four("vin", "Motor voltage", "motor", "V", (s, k) => item(s.wheels?.vin, k, 4)),
    ...four("mass", "Masses", "mass", "mm", (s, k) => mm(item(s.masses?.position, k, 4))),
    ...four("mass-target", "Masses", "target", "mm", (s, k) => (running(s.amb) ? mm(item(s.amb!.targets, k, 4)) : null), true),
    ...three("com", "Centre of mass", "geometry", "mm", (s, k) => mm(item(s.amb?.com_nominal, k, 3))),
    ...three("com-est", "Centre of mass", "Z estimate", "mm", (s, k) => (s.amb?.com_identified ? mm(item(s.amb.com_est, k, 3)) : null), true),
  ];
}

const signals = buildSignals();
const times = new Float64Array(CAPACITY);
const values = signals.map(() => new Float64Array(CAPACITY));
let head = 0;
let count = 0;

let selected: number[] = []; // signal indexes, in the order picked
const slots = new Map<number, number>(); // signal index to colour slot, kept while it stays picked
let panes: Pane[] = [];
let visible = false;
let paused = false;
let reference = performance.now() / 1000; // s, x = 0 on the plot
let windowS = 30;
let view: [number, number] = [-windowS, 0];

// ---- sampling ----

const seen = new Map<string, { seq: number; at: number }>();

function fresh<T extends { seq: number }>(key: string, message: T | null, now: number): T | null {
  if (!message) return null;
  const last = seen.get(key);
  if (!last || last.seq !== message.seq) {
    seen.set(key, { seq: message.seq, at: now });
    return message;
  }
  return now - last.at <= STALE_MS ? message : null;
}

function sample() {
  const now = performance.now();
  const snapshot: Snapshot = {
    attitude: fresh("attitude", live.attitude, now),
    wheels: fresh("wheels", live.wheels, now),
    masses: fresh("masses", live.masses, now),
    rw: fresh("rw", live.rw, now),
    amb: fresh("amb", live.amb, now),
  };
  times[head] = now / 1000;
  signals.forEach((signal, k) => {
    const value = signal.read(snapshot);
    values[k][head] = value === null || value === undefined ? NaN : value;
  });
  head = (head + 1) % CAPACITY;
  count = Math.min(count + 1, CAPACITY);
}

/** The samples in the view, thinned to min and max per bucket so a short spike stays visible */
function slice(picked: number[], pixels: number): uPlot.AlignedData {
  const first = (head - count + CAPACITY) % CAPACITY;
  const keys: number[] = [];
  for (let i = 0; i < count; i++) {
    const key = (first + i) % CAPACITY;
    const x = times[key] - reference;
    if (x >= view[0] && x <= view[1]) keys.push(key);
  }
  const shown = (v: number) => (Number.isNaN(v) ? null : v);
  if (keys.length <= pixels) {
    return [keys.map((key) => times[key] - reference), ...picked.map((s) => keys.map((key) => shown(values[s][key])))] as uPlot.AlignedData;
  }
  const buckets = Math.max(1, Math.floor(pixels / 2));
  const x: number[] = [];
  const out: Num[][] = picked.map(() => []);
  for (let b = 0; b < buckets; b++) {
    const lo = Math.floor((b * keys.length) / buckets), hi = Math.floor(((b + 1) * keys.length) / buckets);
    if (hi <= lo) continue;
    x.push(times[keys[lo]] - reference, times[keys[hi - 1]] - reference);
    picked.forEach((s, p) => {
      let low = -1, high = -1;
      for (let i = lo; i < hi; i++) {
        const v = values[s][keys[i]];
        if (Number.isNaN(v)) continue;
        if (low < 0 || v < values[s][keys[low]]) low = i;
        if (high < 0 || v > values[s][keys[high]]) high = i;
      }
      if (low < 0) out[p].push(null, null);
      else if (low <= high) out[p].push(values[s][keys[low]], values[s][keys[high]]);
      else out[p].push(values[s][keys[high]], values[s][keys[low]]);
    });
  }
  return [x, ...out] as uPlot.AlignedData;
}

// ---- drawing ----

function token(name: string) {
  return getComputedStyle(document.body).getPropertyValue(name).trim();
}

function paneSize(host: HTMLElement) {
  const n = Math.max(panes.length, 1);
  const each = Math.floor(host.clientHeight / n);
  return { width: Math.max(host.clientWidth, 200), height: Math.max(each - LEGEND_PX, 90) };
}

function refresh() {
  if (!visible) return;
  if (!paused) {
    reference = performance.now() / 1000;
    view = [-windowS, 0];
  }
  for (const pane of panes) {
    const data = slice(pane.lines.map((line) => line.signal), Math.max(pane.plot.bbox.width / devicePixelRatio, 100));
    pane.plot.batch(() => {
      pane.plot.setData(data, false);
      pane.plot.setScale("x", { min: view[0], max: view[1] });
    });
    // not hovered: the legend shows the newest values
    if ((pane.plot.cursor.left ?? -1) < 0 && data[0].length) pane.plot.setLegend({ idx: data[0].length - 1 });
  }
  $("plot-pause").textContent = paused ? "▶ Live" : "❚❚ Pause";
  $("plot-pause").classList.toggle("on", paused);
  $("plot-view").textContent = `${paused ? "Frozen" : "Live"} · ${fmt(view[1] - view[0], view[1] - view[0] < 10 ? 2 : 0)} s shown`;
}

function zoomTo(from: number, to: number) {
  const low = Math.max(from, -HISTORY_S), high = Math.min(to, 0);
  if (high - low < MIN_ZOOM_S) return;
  paused = true;
  view = [low, high];
  refresh();
}

function zoomBy(factor: number, center = (view[0] + view[1]) / 2) {
  zoomTo(center - (center - view[0]) * factor, center + (view[1] - center) * factor);
}

/** The picked signals of a unit, each followed by its setpoint while that is not picked itself */
function linesOf(unit: string): Line[] {
  const lines: Line[] = [];
  for (const s of selected) {
    if (signals[s].unit !== unit) continue;
    lines.push({ signal: s, slot: slots.get(s)!, dashed: !!signals[s].dashed, label: signals[s].name });
    const companion = signals.findIndex((c) => c.id === signals[s].setpoint);
    if (companion >= 0 && !selected.includes(companion)) {
      lines.push({ signal: companion, slot: slots.get(s)!, dashed: true, label: `${signals[s].name} setpoint` });
    }
  }
  return lines;
}

function makePane(host: HTMLElement, unit: string, lines: Line[], last: boolean): Pane {
  const el = document.createElement("div");
  el.className = "plot-pane";
  host.append(el);
  const axis = { stroke: token("--muted"), grid: { stroke: token("--line"), width: 1 }, ticks: { stroke: token("--line") } };
  const digits = unit === "rpm" ? 0 : 2;
  const size = paneSize(host);
  const plot = new uPlot({
    width: size.width,
    height: size.height,
    padding: [8, 20, 0, 0],
    series: [
      { label: "t, s", value: (_: uPlot, v: number | null) => fmt(v !== null && Math.abs(v) < 0.005 ? 0 : v, 2) },
      ...lines.map((line) => ({
        label: line.label,
        stroke: token(`--series-${line.slot + 1}`),
        width: 2,
        dash: line.dashed ? [6, 4] : undefined,
        value: (_: uPlot, v: number | null) => fmt(v, digits),
      })),
    ],
    scales: {
      x: { time: false, auto: false, range: (_u, low, high) => [low, high] },
      y: {
        range: (_u, low, high) => {
          if (low === null || high === null || !Number.isFinite(low) || !Number.isFinite(high)) return [-1, 1];
          const half = Math.max((high - low) * 0.55, Math.abs(high) * 1e-3, 1e-3);
          return [(low + high) / 2 - half, (low + high) / 2 + half];
        },
      },
    },
    axes: [
      last
        ? { ...axis, label: "seconds before now", labelSize: 18, size: TIME_AXIS_PX }
        : { ...axis, size: 6, values: (_u: uPlot, ticks: number[]) => ticks.map(() => "") },
      { ...axis, label: unit, labelSize: 18, size: 58 },
    ],
    legend: { live: true },
    cursor: { sync: { key: "hil-plot" }, drag: { x: true, y: false, setScale: false }, bind: { dblclick: (() => null) as never } },
    hooks: {
      setSelect: [(u) => {
        const { left, width } = u.select;
        if (width < 4) return;
        const from = u.posToVal(left, "x"), to = u.posToVal(left + width, "x");
        u.setSelect({ left: 0, top: 0, width: 0, height: 0 }, false);
        zoomTo(from, to);
      }],
    },
  }, [[], ...lines.map(() => [])] as uPlot.AlignedData, el);
  plot.over.addEventListener("wheel", (e) => {
    e.preventDefault();
    const bounds = plot.over.getBoundingClientRect();
    zoomBy(e.deltaY > 0 ? 1.25 : 0.8, plot.posToVal(e.clientX - bounds.left, "x"));
  }, { passive: false });
  plot.over.addEventListener("dblclick", () => { paused = false; refresh(); });
  return { unit, lines, plot, el };
}

function rebuild() {
  const host = $("plot-panes");
  for (const pane of panes) { pane.plot.destroy(); pane.el.remove(); }
  panes = [];
  const units = [...new Set(selected.map((s) => signals[s].unit))];
  $("plot-empty").hidden = selected.length > 0;
  // panes exists first so each one sizes for the final count
  panes = units.map((unit) => ({ unit, lines: [], plot: null as unknown as uPlot, el: host }));
  panes = units.map((unit, k) => makePane(host, unit, linesOf(unit), k === units.length - 1));
  $("plot-count").textContent = `${selected.length} of ${MAX_SIGNALS}`;
  document.querySelectorAll<HTMLInputElement>("#plot-signals input").forEach((box) => {
    const k = Number(box.dataset.index);
    box.checked = selected.includes(k);
    const swatch = box.parentElement!.querySelector<HTMLElement>("i")!;
    swatch.style.background = slots.has(k) ? `var(--series-${slots.get(k)! + 1})` : "transparent";
  });
  remember("plot-signals", JSON.stringify(selected.map((s) => signals[s].id)));
  refresh();
}

function resize() {
  if (!visible || !panes.length) return;
  const host = $("plot-panes");
  if (!host.clientWidth) return;
  const size = paneSize(host);
  panes.forEach((pane) => pane.plot.setSize(size));
}

// ---- picking signals ----

function pick(k: number) {
  if (selected.includes(k)) {
    selected = selected.filter((s) => s !== k);
    slots.delete(k);
    return rebuild();
  }
  if (selected.length >= MAX_SIGNALS) {
    say(`Plot: at most ${MAX_SIGNALS} signals, remove one first`);
    return rebuild();
  }
  const units = new Set(selected.map((s) => signals[s].unit));
  if (!units.has(signals[k].unit) && units.size >= MAX_PANES) {
    say(`Plot: at most ${MAX_PANES} different units, remove one first`);
    return rebuild();
  }
  const used = new Set(slots.values());
  let slot = 0;
  while (used.has(slot)) slot++;
  slots.set(k, slot);
  selected = [...selected, k];
  rebuild();
}

function filter(text: string) {
  const query = text.trim().toLowerCase();
  document.querySelectorAll<HTMLElement>("#plot-signals .signal-group").forEach((group) => {
    const title = group.dataset.group!.toLowerCase();
    let any = false;
    group.querySelectorAll<HTMLElement>("label").forEach((label) => {
      const match = !query || title.includes(query) || label.textContent!.toLowerCase().includes(query);
      label.hidden = !match;
      any ||= match;
    });
    group.hidden = !any;
  });
}

function restore() {
  let ids: unknown = null;
  try { ids = JSON.parse(remember("plot-signals") ?? "null"); } catch {}
  const wanted = Array.isArray(ids) ? ids : ["roll", "pitch", "yaw"];
  const units = new Set<string>();
  for (const id of wanted) {
    const k = signals.findIndex((s) => s.id === id);
    if (k < 0 || selected.includes(k) || selected.length >= MAX_SIGNALS) continue;
    if (!units.has(signals[k].unit) && units.size >= MAX_PANES) continue;
    units.add(signals[k].unit);
    slots.set(k, selected.length);
    selected.push(k);
  }
  const savedWindow = Number(remember("plot-window"));
  if ([10, 30, 60, 120, 300].includes(savedWindow)) windowS = savedWindow;
  $<HTMLSelectElement>("plot-window").value = String(windowS);
  view = [-windowS, 0];
}

/** The Plot tab is shown or hidden */
export function showPlot(on: boolean) {
  visible = on;
  if (on) { resize(); refresh(); }
}

export function setupPlot() {
  const groups = [...new Set(signals.map((s) => s.group))];
  $("plot-signals").innerHTML = groups.map((group) =>
    `<div class="signal-group" data-group="${group}"><h3>${group}</h3>` +
    signals.map((s, k) => (s.group !== group ? "" :
      `<label><input type="checkbox" data-index="${k}" data-signal="${s.id}" /><i class="${s.dashed ? "dashed" : ""}"></i><span class="grow">${s.name}</span><small>${s.unit}</small></label>`)).join("") +
    `</div>`).join("");
  document.querySelectorAll<HTMLInputElement>("#plot-signals input").forEach((box) => {
    box.onchange = () => pick(Number(box.dataset.index));
  });
  $<HTMLInputElement>("plot-search").oninput = (e) => filter((e.target as HTMLInputElement).value);
  $("plot-clear").onclick = () => { selected = []; slots.clear(); rebuild(); };
  $("plot-pause").onclick = () => { paused = !paused; refresh(); };
  $("plot-in").onclick = () => zoomBy(0.5);
  $("plot-out").onclick = () => zoomBy(2);
  $("plot-fit").onclick = () => { view = [-windowS, 0]; refresh(); };
  $<HTMLSelectElement>("plot-window").onchange = (e) => {
    windowS = Number((e.target as HTMLSelectElement).value);
    remember("plot-window", String(windowS));
    view = [-windowS, 0];
    refresh();
  };
  restore();
  rebuild();
  new ResizeObserver(resize).observe($("plot-panes"));
  setInterval(sample, SAMPLE_MS);
  setInterval(() => { if (!paused) refresh(); }, DRAW_MS);
}
