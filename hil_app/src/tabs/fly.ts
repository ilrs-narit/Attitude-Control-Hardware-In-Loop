// The attitude card of the Fly tab: horizon and readouts, the goal of the
// running RW or AMB goal in magenta.
import { $, deg, fmt } from "../core/dom";
import { live } from "../core/live";

const horizon = $<HTMLCanvasElement>("horizon");
const ctx = horizon.getContext("2d")!;

/** The goal the readouts show: the RW goal while Hover / MoveTo runs, else the AMB setpoint */
function goalDeg(): (number | null)[] {
  if (live.rwGoal) return live.rwGoal;
  if (live.ambGoal) return [...live.ambGoal, null];
  return [null, null, null];
}

export function showAttitude() {
  const a = live.attitude;
  const goal = goalDeg();
  (["roll", "pitch", "yaw"] as const).forEach((axis, k) => {
    $(axis).textContent = a ? `${fmt(a[axis] === null ? null : deg(a[axis]!), 1)}°` : "—";
    const g = goal[k];
    $(`goal-${axis}`).textContent = g === null ? "" : `goal ${fmt(g, 2, true)}`;
  });
  (["x_rate", "y_rate", "z_rate"] as const).forEach((rate) => {
    $(rate).textContent = a && a[rate] !== null ? `${fmt(deg(a[rate]!), 1, true)} /s` : "";
  });
  drawHorizon(a?.roll ?? 0, a?.pitch ?? 0);
}

function drawHorizon(roll: number, pitch: number) {
  const { width: w, height: h } = horizon;
  const css = getComputedStyle(document.body);
  const pxPerDeg = h / 60; // ±30° pitch fills the view
  ctx.save();
  ctx.clearRect(0, 0, w, h);
  ctx.translate(w / 2, h / 2);
  ctx.rotate(-roll);
  ctx.translate(0, deg(pitch) * pxPerDeg);
  ctx.fillStyle = css.getPropertyValue("--sky");
  ctx.fillRect(-w * 2, -h * 4, w * 4, h * 4);
  ctx.fillStyle = css.getPropertyValue("--ground");
  ctx.fillRect(-w * 2, 0, w * 4, h * 4);
  ctx.strokeStyle = css.getPropertyValue("--fg");
  ctx.lineWidth = 1;
  for (let d = -30; d <= 30; d += 10) {
    const y = -d * pxPerDeg;
    const half = d === 0 ? w : 30;
    ctx.beginPath();
    ctx.moveTo(-half, y);
    ctx.lineTo(half, y);
    ctx.stroke();
  }
  ctx.restore();
  // the rig's reference mark, fixed
  ctx.strokeStyle = css.getPropertyValue("--mark");
  ctx.lineWidth = 3;
  ctx.beginPath();
  ctx.moveTo(w / 2 - 50, h / 2);
  ctx.lineTo(w / 2 - 15, h / 2);
  ctx.moveTo(w / 2 + 15, h / 2);
  ctx.lineTo(w / 2 + 50, h / 2);
  ctx.stroke();
}
