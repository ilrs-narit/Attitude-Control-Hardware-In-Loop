// Small helpers every part of the page uses.

export const $ = <T extends HTMLElement>(id: string) => document.getElementById(id) as T;
export const deg = (rad: number) => (rad * 180) / Math.PI;
export const rad = (deg: number) => (deg * Math.PI) / 180;

/** A number the node sent, null when it could not read it (NaN on the node) */
export type Num = number | null;

/** `value` with `digits` decimals and a sign when `signed`, "—" for no data */
export function fmt(value: Num | undefined, digits: number, signed = false): string {
  if (value === null || value === undefined || !Number.isFinite(value)) return "—";
  const text = value.toFixed(digits);
  return signed && value >= 0 ? `+${text}` : text;
}

/** The value of a number input, NaN when empty */
export const num = (id: string) => Number($<HTMLInputElement>(id).value.trim() || NaN);

/** The message line under the cards */
export function say(text: string) {
  $("message").textContent = text;
}

/** Remembers a value on this device, quietly when storage is off */
export function remember(key: string, value?: string): string | null {
  try {
    if (value === undefined) return localStorage.getItem(key);
    localStorage.setItem(key, value);
  } catch {}
  return null;
}
