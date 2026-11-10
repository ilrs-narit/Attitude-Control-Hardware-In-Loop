// The Graphs tab: the last 10 s of every stream, sampled from `live` on one
// 30 Hz clock (like app.py's tick), so the measured and commanded wheel
// torques line up. All charts keep sampling; only a visible tab draws.
import uPlot from "uplot";
import "uplot/dist/uPlot.min.css";
import { $, deg, fmt, type Num } from "../core/dom";
import { live, supply } from "../core/live";

const WINDOW_S = 10;
const SAMPLE_MS = 33;

type Spec = { id: string; names: string[]; goals: boolean; minSpan: number; digits: number; sample: () => Num[] };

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
    id: "chart-torque",
    names: ["x", "y", "z"],
    goals: false,
    minSpan: 2,
    digits: 1,
    sample: () => (live.rw ? live.rw.torque.map(ms) : nulls(3)),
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
    ...(spec.goals ? spec.names.map((n, k) => line(`${n} goal`, k, [6, 4])) : []),
  ];
  const axis = { stroke: token("--muted"), grid: { stroke: token("--line"), width: 1 }, ticks: { stroke: token("--line") } };
  const plot = new uPlot(
    {
      width: el.clientWidth || 300,
      height: 160,
      series,
      scales: {
        x: { time: false, range: [-WINDOW_S, 0] },
        y: {
          // fits the data, but never spans less than minSpan: sensor noise stays flat
          range: (_u, lo, hi) => {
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
    c.t.push(now);
    c.spec.sample().forEach((v, k) => c.series[k].push(v));
    while (c.t.length && now - c.t[0] > WINDOW_S) {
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
