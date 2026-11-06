// Follows a hardware stream while connected: again 1 s after it ends. Only
// the newest loop of a stream goes on, a reconnect starts a new one.
// onError gets "" once data flows again after an error.
import { Channel, invoke } from "@tauri-apps/api/core";
import { isConnected } from "../link";

const loops = new Map<string, number>();
const counts = new Map<string, number>();

/** Messages shown per stream since the last call, for the rates line */
export function takeCounts(): Map<string, number> {
  const now = new Map(counts);
  counts.clear();
  return now;
}

export async function watch<T>(command: string, onData: (data: T) => void, onError: (error: string) => void) {
  const loop = (loops.get(command) ?? 0) + 1;
  loops.set(command, loop);
  let failed = false;
  while (isConnected() && loops.get(command) === loop) {
    const ch = new Channel<T>();
    ch.onmessage = (data) => {
      if (failed) {
        failed = false;
        onError("");
      }
      counts.set(command, (counts.get(command) ?? 0) + 1);
      onData(data);
    };
    try {
      await invoke(command, { onData: ch });
    } catch (e) {
      if (isConnected() && loops.get(command) === loop) {
        failed = true;
        onError(String(e));
      }
    }
    await new Promise((r) => setTimeout(r, 1000));
  }
}
