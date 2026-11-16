// The Graphs tab: the last 10 s of every stream, sampled from `live` on one
// 30 Hz clock (like app.py's tick), so the measured and commanded wheel
// torques line up; the CoM and Z least-squares charts keep 5 min at 4 Hz,
// a Z batch is 60 s. All charts keep sampling; only a visible tab draws.
import uPlot from "uplot";
import "uplot/dist/uPlot.min.css";
import { $, deg, fmt, type Num } from "../core/dom";
import { live, supply } from "../core/live";

const WINDOW_S = 10;
const SAMPLE_MS = 33;

type Spec = {
  id: string;
  names: string[];
  goals: boolean;
  minSpan: number;
  digits: number;
  sample: () => Num[];
  /** s shown, WINDOW_S when not set */
  window?: number;
  /** s between samples, every clock tick when not set */
  every?: number;
  /** the dashed series label, "goal" when not set */
  dashed?: string;
  /** a y range instead of fitting the data */
  fixed?: () => [number, number];
};

const LONG_S = 300;
const zMode = () => live.amb?.mode === "z";
const three = (a: Num[] | undefined) => [0, 1, 2].map((k) => (a && a.length === 3 ? ms(a[k]) : null));

const ms = (v: Num | undefined) => (v === null || v === undefined ? null : v * 1000);
const four = (a: Num[] | undefined, f: (v: Num) => Num = (v) => v) => [0, 1, 2, 3].map((k) => (a && a.length === 4 ? f(a[k]) : null));
const nulls = (n: number) => Array<Num>(n).fill(null);

const specs: Spec[] = [
  {
    id: "chart-attitude",
    names: ["roll", "pitch", "yaw"],
    goals: true,
    minSpan: 2,
    digits: 1,
    sample: () => {
      const a = live.attitude;
      const now = a ? [a.roll, a.pitch, a.yaw].map((v) => (v === null ? null : deg(v))) : nulls(3);
      const goal = live.rwGoal ?? (live.ambGoal ? [...live.ambGoal, null] : nulls(3));
      return [...now, ...goal];
    },
  },
  { id: "chart-rpm", names: ["RW1", "RW2", "RW3", "RW4"], goals: false, minSpan: 100, digits: 0, sample: () => four(live.wheels?.rpm) },
  {
    id: "chart-wheel-torque",
    names: ["RW1", "RW2", "RW3", "RW4"],
    goals: true,
    minSpan: 2,
    digits: 1,
    sample: () => {
      const running = live.rw && live.rw.state !== "STOP";
      return [...four(live.wheels?.torque, ms), ...(running ? four(live.rw!.wheel_torques, ms) : nulls(4))];
    },
  },
  {
    // solid: from the measured wheel torques (Km x I); dashed: commanded
    id: "chart-torque",
    names: ["x", "y", "z"],
    goals: true,
    dashed: "cmd",
    minSpan: 2,
    digits: 1,
    sample: () => [...three(live.rw?.measured_torque), ...(live.rw ? live.rw.torque.map(ms) : nulls(3))],
  },
  {
    id: "chart-masses",
    names: ["M1", "M2", "M3", "M4"],
    goals: true,
    minSpan: 10,
    digits: 1,
    sample: () => {
      const running = live.amb && live.amb.state !== "STOP";
      return [...four(live.masses?.position, ms), ...(running ? four(live.amb!.targets, ms) : nulls(4))];
    },
  },
  { id: "chart-power", names: ["RW1", "RW2", "RW3", "RW4"], goals: false, minSpan: 1, digits: 2, sample: () => four(live.wheels?.power) },
  {
    // Solid: nominal geometry. Dashed: the current Z or RLS estimate.
    id: "chart-com",
    names: ["x", "y", "z"],
    goals: true,
    dashed: "estimate",
    minSpan: 2,
    digits: 2,
    window: LONG_S,
    every: 0.25,
    sample: () => {
      const a = live.amb;
      const rls = a?.mode === "rls" ? a.rls : undefined;
      const rlsEstimate = rls && rls.windows > 0 &&
        (rls.phase === "estimating" || rls.phase === "complete") &&
        performance.now() - live.ambAt <= 1000;
      const estimate = a?.mode === "rls" ? rlsEstimate : a?.com_identified;
      return [...three(a?.com_nominal), ...three(estimate ? a?.com_est : undefined)];
    },
  },
  {
    id: "chart-z-batch",
    names: ["batch"],
    goals: false,
    minSpan: 60,
    digits: 1,
    window: LONG_S,
    every: 0.25,
    fixed: () => [0, (live.amb?.z_batch_target_s || 60) * 1.03],
    sample: () => [zMode() ? live.amb!.z_batch_s ?? null : null],
  },
  {
    id: "chart-z-tilt",
    names: ["roll", "pitch"],
    goals: false,
    minSpan: 1,
    digits: 2,
    window: LONG_S,
    every: 0.25,
    sample: () => {
      const span = zMode() ? live.amb!.z_tilt_span : undefined;
      return span && span.length === 2 ? span : nulls(2);
    },
  },
];

type Chart = { spec: Spec; plot: uPlot; t: number[]; series: Num[][] };
const charts: Chart[] = [];

function token(name: string) {
  return getComputedStyle(document.body).getPropertyValue(name).trim();
}

function make(spec: Spec): Chart {
  const el = $(spec.id);
  const colors = [1, 2, 3, 4].map((k) => token(`--series-${k}`));
  const line = (name: string, k: number, dash?: number[]) => ({
    label: name,
    class: dash ? "goal" : undefined,
    stroke: colors[k],
    width: dash ? 1.5 : 2,
    dash,
    value: (_: uPlot, v: number | null) => fmt(v, spec.digits),
  });
  const series: uPlot.Series[] = [
    { label: "s", class: "time", value: (_: uPlot, v: number | null) => fmt(v, 1) },
    ...spec.names.map((n, k) => line(n, k)),
    ...(spec.goals ? spec.names.map((n, k) => line(`${n} ${spec.dashed ?? "goal"}`, k, [6, 4])) : []),
  ];
  const axis = { stroke: token("--muted"), grid: { stroke: token("--line"), width: 1 }, ticks: { stroke: token("--line") } };
  const plot = new uPlot(
    {
      width: el.clientWidth || 300,
      height: 160,
      series,
      scales: {
        x: { time: false, range: [-(spec.window ?? WINDOW_S), 0] },
        y: {
          // fits the data, but never spans less than minSpan: sensor noise stays flat
          range: (_u, lo, hi) => {
            if (spec.fixed) return spec.fixed();
            if (lo === null || hi === null || !Number.isFinite(lo)) return [-spec.minSpan / 2, spec.minSpan / 2];
            const mid = (lo + hi) / 2;
            const half = Math.max(hi - lo, spec.minSpan) * 0.55;
            return [mid - half, mid + half];
          },
        },
      },
      axes: [axis, { ...axis, size: 48 }],
      legend: { live: true },
      cursor: { drag: { x: false, y: false } },
    },
    [[], ...series.slice(1).map(() => [])],
    el,
  );
  return { spec, plot, t: [], series: series.slice(1).map(() => []) };
}

function sample() {
  const now = performance.now() / 1000;
  for (const c of charts) {
    if (c.spec.every && c.t.length && now - c.t[c.t.length - 1] < c.spec.every) continue;
    c.t.push(now);
    c.spec.sample().forEach((v, k) => c.series[k].push(v));
    while (c.t.length && now - c.t[0] > (c.spec.window ?? WINDOW_S)) {
      c.t.shift();
      c.series.forEach((s) => s.shift());
    }
  }
}

let visible = false;
function draw() {
  if (visible) {
    const now = performance.now() / 1000;
    for (const c of charts) {
      c.plot.setData([c.t.map((t) => t - now), ...c.series] as uPlot.AlignedData);
      // not touched: the legend shows the newest values
      if ((c.plot.cursor.left ?? -1) < 0 && c.t.length) c.plot.setLegend({ idx: c.t.length - 1 });
    }
  }
  requestAnimationFrame(draw);
}

/** The Graphs tab is shown or hidden; charts get their width when shown */
export function showGraphs(on: boolean) {
  visible = on;
  if (on) {
    for (const c of charts) c.plot.setSize({ width: $(c.spec.id).clientWidth, height: 160 });
  }
}

/** The number tables under the charts */
export function showNumbers(rates: Map<string, number>, seconds: number) {
  const w = live.wheels;
  $("wheel-rows").innerHTML = [0, 1, 2, 3]
    .map((k) => {
      const cells = w
        ? [fmt(w.rpm[k], 0), fmt(ms(w.torque[k]), 1, true), fmt(w.power[k], 2), fmt(w.vin[k], 2)]
        : ["—", "—", "—", "—"];
      return `<tr><th><i class="key s${k + 1}"></i>RW${k + 1}</th>${cells.map((c) => `<td>${c}</td>`).join("")}</tr>`;
    })
    .join("");
  const m = live.masses;
  const targets = live.amb && live.amb.state !== "STOP" ? live.amb.targets : [];
  $("mass-rows").innerHTML = [0, 1, 2, 3]
    .map((k) => `<tr><th><i class="key s${k + 1}"></i>M${k + 1}</th><td>${fmt(ms(m?.position[k]), 2)}</td><td>${fmt(ms(targets[k]), 2)}</td></tr>`)
    .join("");
  const hz = (cmd: string) => `${((rates.get(cmd) ?? 0) / seconds).toFixed(0)} Hz`;
  $("stream-rates").textContent =
    `shown: attitude ${hz("watch_attitude")} · wheels ${hz("watch_wheels")} · masses ${hz("watch_masses")}`;
}

export function showSupply() {
  const { voltage, power, percent } = supply(live.wheels);
  $("battery-voltage").textContent = `${fmt(voltage, 2)} V`;
  $<HTMLMeterElement>("battery-level").value = voltage ?? 12;
  $("battery-level").hidden = voltage === null;
  $("battery-label").textContent = percent === null ? "Waiting for voltage feedback from all four motors" : `${fmt(percent, 0)}% · 12.0 V empty / 16.8 V full`;
  $("total-power").textContent = `${fmt(power, 2)} W`;
}

export function setupGraphs() {
  for (const spec of specs) charts.push(make(spec));
  setInterval(sample, SAMPLE_MS);
  requestAnimationFrame(draw);
  window.addEventListener("resize", () => showGraphs(visible));
}
