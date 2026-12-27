// Street life: cars and people recorded from the traffic model of the project (tools/record_street.py), three levels: quiet, normal, busy.
import * as THREE from 'three';
import { get } from './early.js';
import { PathPlayer } from './replay.js';
import { unpack } from './scene.js';
export const LIFE = ['quiet', 'normal', 'busy'];
export async function loadStreet(level) {
  const d = await get(`data/street_${level}.json`).json(), n = d.n, R = await unpack(d, Int16Array); d.data = null; for (let r = 0; r < R.length; r += n) for (let i = 1; i < n; i++) R[r + i] += R[r + i - 1];   // rows are stored as differences
  const N = d.cars.length, cars = d.cars.map((c, i) => { const f = R.subarray((i * 4 + 3) * n, (i * 4 + 4) * n); return { ...c, i, lay: 1, pos: [f[0] > 0], brake: Uint8Array.from(f, v => v & 2 ? 1 : 0) }; }); return { dt: d.dt, n, level, R, objects: cars, people: d.people, first: N * 4 };
}
const at = (d, t) => { const s = ((t / d.dt) % d.n + d.n) % d.n, i = Math.floor(s); return [i, i + 1 < d.n ? i + 1 : i, s - i]; }, turn = (a, b, u) => { let e = (b - a) / 5000; e -= Math.round(e / 6.2831853) * 6.2831853; return a / 5000 + e * u; }, Z = new THREE.Vector3(0, 0, 1);
/** frees what belongs to this mesh alone; the shape itself is shared with others of its kind and has to stay on the graphics card */
const release = m => { const g = m.geometry; for (const k of Object.keys(g.attributes)) if (!g.attributes[k].isInstancedBufferAttribute) g.deleteAttribute(k); g.index = null; g.dispose(); m.dispose?.(); };
export class StreetCars extends PathPlayer {
  sample(o, t) { const { R, n } = this.d, [i, j, u] = at(this.d, t), k = o.i * 4 * n; if (!(R[k + 3 * n + i] & 1)) return { on: false }; const X = R[k + i], Y = R[k + n + i]; let x2 = R[k + j], y2 = R[k + n + j], v = u; if (!(R[k + 3 * n + j] & 1) || Math.hypot(x2 - X, y2 - Y) > 300) { x2 = X; y2 = Y; v = 0; } const x = (X + (x2 - X) * v) / 50, y = (Y + (y2 - Y) * v) / 50; return { on: true, p: new THREE.Vector3(x, y, this.c.S.surface(x, y)), q: new THREE.Quaternion().setFromAxisAngle(Z, turn(R[k + 2 * n + i], R[k + 2 * n + j], v)) }; }
  dispose() { const c = this.c; for (const m of this.meshes) { c.root.remove(m); c.shadows.scene.children.filter(t => t.userData.src === m).forEach(t => c.shadows.scene.remove(t)); release(m); } c.players.splice(c.players.indexOf(this), 1); }
}
/** where person p is at time t: x, y, yaw, speed, way walked so far; null if not there */
export function person(d, p, t, out) { const { R, n } = d, [i, j, u] = at(d, t), k = (d.first + p * 4) * n; if (R[k + 2 * n + i] === 32767) return null; let x = R[k + i], y = R[k + n + i], r = R[k + 2 * n + i], w = R[k + 3 * n + i], v = 0; if (j > i && R[k + 2 * n + j] !== 32767 && Math.hypot(R[k + j] - x, R[k + n + j] - y) < 100) { const e = Math.max(0, R[k + 3 * n + j] - w); v = e / 50 / d.dt; r = turn(r, R[k + 2 * n + j], u); x += (R[k + j] - x) * u; y += (R[k + n + j] - y) * u; w += e * u; } else r /= 5000; out[0] = x / 50; out[1] = y / 50; out[2] = r; out[3] = v; out[4] = w / 50; return out; }
