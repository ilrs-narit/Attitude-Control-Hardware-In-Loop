// The Record button: attitude, motor power, body torque and the RW setpoint to a CSV, written
// by the Rust side (src-tauri/src/nodes/record.rs) so it keeps the full rate.
import { invoke } from "@tauri-apps/api/core";
import { $, remember, say } from "./dom";

type RecordInfo = { recording: boolean; path: string; rows: number; error: string };

const POLL_MS = 500;
let poll: number | undefined;
let startedAt = 0;
let busy = false;

const two = (v: number) => String(v).padStart(2, "0");

function fileStamp(d = new Date()) {
  return `${d.getFullYear()}-${two(d.getMonth() + 1)}-${two(d.getDate())}_${two(d.getHours())}${two(d.getMinutes())}${two(d.getSeconds())}`;
}

function show(on: boolean, rows = 0) {
  const button = $("record");
  const seconds = Math.floor((performance.now() - startedAt) / 1000);
  button.textContent = on ? `■ ${two(Math.floor(seconds / 60))}:${two(seconds % 60)} · ${rows} rows` : "● Record";
  button.classList.toggle("on", on);
  button.setAttribute("aria-pressed", String(on));
  $<HTMLInputElement>("record-name").disabled = on; // the name is fixed once the file is open
}

function finished(info: RecordInfo) {
  window.clearInterval(poll);
  poll = undefined;
  show(false);
  say(info.error ? `Recording ended: ${info.error}. Saved ${info.rows} rows to ${info.path}` : `Recording saved: ${info.path}, ${info.rows} rows`);
}

async function refresh() {
  try {
    const info = await invoke<RecordInfo | null>("record_status");
    if (poll === undefined || !info) return;
    if (info.recording) show(true, info.rows);
    else {
      await invoke("record_stop").catch(() => {}); // frees the ended recording
      finished(info);
    }
  } catch (e) {
    say(`Record: ${e}`);
  }
}

async function toggle() {
  if (busy) return;
  busy = true;
  try {
    if (poll !== undefined) {
      finished(await invoke<RecordInfo>("record_stop"));
    } else {
      const name = $<HTMLInputElement>("record-name").value.trim();
      const info = await invoke<RecordInfo>("record_start", { stamp: fileStamp(), name: name || null });
      startedAt = performance.now();
      poll = window.setInterval(refresh, POLL_MS);
      show(true);
      say(`Recording to ${info.path}`);
    }
  } catch (e) {
    say(`Record: ${e}`);
  } finally {
    busy = false;
  }
}

export function setupRecord() {
  $("record").onclick = toggle;
  const name = $<HTMLInputElement>("record-name");
  name.value = remember("record-name") ?? "";
  name.oninput = () => remember("record-name", name.value);
  name.onkeydown = (e) => { if (e.key === "Enter" && poll === undefined) toggle(); };
}
