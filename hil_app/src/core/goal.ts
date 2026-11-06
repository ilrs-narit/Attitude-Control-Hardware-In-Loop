// One goal stream of a control node (RW or AMB) on the page: which stream is
// current, whether its goal runs, when its last status came.
import { Channel, invoke } from "@tauri-apps/api/core";

type GoalEvent<S> = ({ kind: "status" } & S) | { kind: "ended"; error: string | null };

const STALE_MS = 500; // a running goal with no status for this long is stale

export class Goal<S extends { state: string }> {
  private channel: Channel<GoalEvent<S>> | null = null;
  running = false;
  lastAt = 0;
  error: string | null = null;

  constructor(
    private command: string,
    private onStatus: (status: S) => void,
  ) {}

  /** Starts a goal, it replaces the running one; throws the node's refusal */
  async start(args: Record<string, unknown>) {
    const ch = new Channel<GoalEvent<S>>();
    ch.onmessage = (ev) => {
      if (ch !== this.channel) return; // a replaced goal's stream, ending by itself
      if (ev.kind === "status") {
        this.lastAt = performance.now();
        this.running = ev.state !== "STOP";
        this.onStatus(ev);
      } else {
        this.running = false;
        this.error = ev.error;
      }
    };
    // before the invoke: a status or an early end can come before it returns
    this.channel = ch;
    this.running = true;
    this.error = null;
    this.lastAt = performance.now();
    try {
      await invoke(this.command, { ...args, onEvent: ch });
    } catch (e) {
      if (ch === this.channel) this.running = false; // refused: nothing new runs
      throw e;
    }
  }

  /** The goal runs but no status came for STALE_MS */
  stale(): boolean {
    return this.running && performance.now() - this.lastAt > STALE_MS;
  }

  /** The link is closed: the goal is gone with it */
  forget() {
    this.running = false;
    this.channel = null;
  }

  /** The stream line of the status card */
  streamText(seq: number | undefined): string {
    if (this.error) return this.error;
    if (this.stale()) return `no status for ${((performance.now() - this.lastAt) / 1000).toFixed(1)} s`;
    return seq === undefined ? "—" : `seq ${seq}`;
  }
}
