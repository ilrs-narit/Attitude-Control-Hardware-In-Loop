// The Settings tab: rig address, token, the first-connect certificate
// prompt; the link and node dots on top (src-tauri/src/link.rs).
import { invoke } from "@tauri-apps/api/core";
import { $, remember, say } from "./core/dom";

type ConnectResult = { kind: "connected" } | { kind: "unknown_host"; fingerprint: string };
type LinkState = { hardware: boolean; rw: boolean; amb: boolean };

const POLL_MS = 2000;
let connected = false;
let label = "";

export const isConnected = () => connected;

function showLink(text: string, ok: boolean) {
  $("link-text").textContent = text;
  $("link-dot").className = ok ? "dot ok" : "dot";
}

function showNodes(state: LinkState) {
  for (const node of ["hardware", "rw", "amb"] as const) {
    $(`node-${node}`).classList.toggle("up", state[node]);
  }
}

// trust: the fingerprint the operator compared, pinned by this connect
async function connect(trust: string | null, onConnected: () => void) {
  const host = $<HTMLInputElement>("host").value.trim();
  const token = $<HTMLInputElement>("token");
  remember("host", host);
  showLink(`connecting to ${host}…`, false);
  say("");
  $("trust").hidden = true;
  try {
    const r = await invoke<ConnectResult>("connect", { host, token: token.value, trust });
    if (r.kind === "unknown_host") {
      $("fingerprint").textContent = r.fingerprint;
      $("trust").hidden = false;
      showLink("rig certificate not trusted yet, see Settings", false);
      return;
    }
    token.value = "";
    showTokenSaved(true);
    connected = true;
    label = host;
    showLink(label, true);
    say("");
    onConnected();
  } catch (e) {
    connected = false;
    showLink("not connected", false);
    say(String(e));
  }
}

// which nodes answer, every POLL_MS while connected
async function poll() {
  if (connected) {
    try {
      const state = await invoke<LinkState>("link_state");
      showNodes(state);
      const up = state.hardware || state.rw || state.amb;
      if (connected) showLink(up ? label : "rig not answering (WiFi?)", up);
    } catch {}
  }
  setTimeout(poll, POLL_MS);
}

function showTokenSaved(saved: boolean) {
  $<HTMLInputElement>("token").placeholder = saved ? "saved, type a new one to change it" : "";
}

export function setupLink(onConnected: () => void, onDisconnected: () => Promise<void> | undefined) {
  const saved = remember("host");
  if (saved) $<HTMLInputElement>("host").value = saved;
  let changing = false;
  async function changeLink(open?: () => Promise<void>) {
    if (changing) return;
    changing = true;
    connected = false;
    const late = onDisconnected();
    try {
      if (late) {
        // Drop the old link now and clear any goal stream registered by a late Execute.
        await invoke("disconnect");
        await late;
      }
      if (!open || late) await invoke("disconnect");
      if (open) await open();
      else {
        showLink("not connected", false);
        showNodes({ hardware: false, rw: false, amb: false });
      }
    } catch (e) {
      say(String(e));
    } finally {
      changing = false;
    }
  }
  $("connect").onclick = () => changeLink(() => connect(null, onConnected));
  $("trust-connect").onclick = () => changeLink(() => connect($("fingerprint").textContent, onConnected));
  $("forget").onclick = async () => {
    const host = $<HTMLInputElement>("host").value.trim();
    await invoke("forget_rig", { host }).catch((e) => say(String(e)));
    say(`forgot the certificate of ${host}: the next connect asks again`);
  };
  $("disconnect").onclick = () => changeLink();
  invoke<boolean>("has_token").then(showTokenSaved);
  poll();
}
