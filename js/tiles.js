// The larger area (?area=large): five more squares and strips around the first one, 900 x 1800 m together. Each tile has its own scene file in its own
// local frame and is drawn by the same code as the first square, inside a group that is moved to its place. The first square itself stays as it is.
import * as THREE from 'three';
import { get, forget } from './early.js';
import { loadScene } from './scene.js';
import { drop } from './nums.js';
import { tile } from './fx/lit.js';
import { buildGround } from './ground.js';
import { buildBuildings, Parts } from './buildings.js';
export const TILES = ['n', 's', 'ne', 'e', 'se'];
export async function tilePlan(names = TILES) { return Promise.all(names.map(async id => { const a = await get(`data/tiles/${id}.area.json`).json(); return { id, o: a.offset, h: a.half }; })); }
const inside = (t, x, y) => Math.abs(x - t.o[0]) <= t.h[0] && Math.abs(y - t.o[1]) <= t.h[1];
/** outside the first square, questions about the ground go to the tile there */
function join(S, tiles) {
  for (const k of ['ground', 'surface', 'kerbDist', 'shoreDist', 'wallDist']) { const own = S[k]; S[k] = (x, y, q) => { if (Math.abs(x) <= S.HX && Math.abs(y) <= S.HY) return own(x, y, q); for (const t of tiles) if (t.S && inside(t, x, y)) return t.S[k](x - t.o[0], y - t.o[1]); return own(x, y, q); }; }
  const any = S.anyGround; S.anyGround = (x, y) => { for (const t of tiles) if (t.S && inside(t, x, y)) return t.S.ground(x - t.o[0], y - t.o[1]); return any(x, y); };
}
const afterUpload = (t, f) => { t.onUpdate = () => { t.onUpdate = null; const old = t.image.data; t.image = { data: null, width: t.image.width, height: t.image.height }; f ? f() : drop(old); }; };
/** the graphics card has the fine map now; for questions about the ground every second point is enough here */
function halve(S) { const M = S.masks, w = M.w >> 1, h = M.h >> 1, A = S.masksD, B = new Uint8Array(w * h * 4); for (let j = 0; j < h; j++) for (let i = 0; i < w; i++) for (let k = 0; k < 3; k++) { const p = (2 * j * M.w + 2 * i) * 4 + k; B[(j * w + i) * 4 + k] = (A[p] + A[p + 4] + A[p + M.w * 4] + A[p + M.w * 4 + 4] + 2) >> 2; } drop(A); S.masksD = B; M.w = w; M.h = h; M.step *= 2; }
export async function buildTiles(c, buildExtras, signs, note) {
  const tick = () => new Promise(r => setTimeout(r, 0)), seasons = [c.setSeason], plan = c.S.tiles;
  for (const t of plan) {
    note(`Building part ${plan.indexOf(t) + 2} of ${plan.length + 1}`); await tick(); const url = `data/tile_${t.id}.scene.json`, S = await loadScene(url), [ox, oy] = t.o, g = t.group = new THREE.Group(); forget(url); S.offset = t.o; t.S = S; g.position.set(ox, oy, 0); g.updateMatrixWorld(true); c.root.add(g);
    const black = new THREE.DataTexture(new Uint8Array(4), 1, 1); black.needsUpdate = true;
    tile.id = t.id + ':'; tile.u = { uVis: { value: S.tVis }, uVisLo: { value: S.visLo.clone().add(new THREE.Vector3(ox, oy, 0)) }, uVisSize: { value: S.visSize }, uGlow: { value: black }, uGlowHalf: { value: new THREE.Vector2(S.HX, S.HY) }, uOrg: { value: new THREE.Vector2(ox, oy) } };
    const k = Object.create(c), eye = new THREE.Vector3(), ups = []; Object.assign(k, { S, root: g, tile: { u: tile.u, id: t.id }, updaters: ups, stairLog: null, stairRails: null, railLog: null, wireLines: null }); t.city = k;
    try {
      k.ground = buildGround(S, c.M, g, c.shadows, c.puddle.uniforms); k.ground.uniforms.uRelief.value = c.Q.relief; c.hideInMirror.push(k.ground.paint); await tick();
      Parts.log = c.partLog ? [] : null; k.buildings = buildBuildings(S, c.M, g, c.shadows, c.pts.map(p => new THREE.Vector3(p.x - ox, p.y - oy, p.z)), signs); k.partLog = Parts.log; Parts.log = null; await tick(); await buildExtras(k, () => { });
    } finally { tile.u = null; tile.id = ''; }
    S.tWide = S.wh = S.wm = S.kindsD = null; afterUpload(S.tKind); afterUpload(S.tMask, () => halve(S)); for (const x of [S.tKind, S.tMask, S.tVis]) c.renderer.initTexture(x); if (!c.partLog) { S.buildings = S.things = S.kerbs = S.parked = S.lids = null; k.things = k.cafe = k.planters = null; }      // only needed while building
    seasons.push(k.setSeason); const cam = { position: eye, fov: 50 }, box = new THREE.Box3(new THREE.Vector3(ox - S.HX, oy - S.HY, 0), new THREE.Vector3(ox + S.HX, oy + S.HY, 130)), F = new THREE.Frustum(), PV = new THREE.Matrix4(); c.updaters.push((time, q) => { eye.set(q.position.x - ox, q.position.y - oy, q.position.z); cam.fov = q.fov; const dx = Math.max(0, Math.abs(eye.x) - S.HX), dy = Math.max(0, Math.abs(eye.y) - S.HY), near = Math.hypot(dx, dy) < 420; if (near || !t.still) for (const f of ups) f(time, cam); t.still = !near; q.updateMatrixWorld?.(); const away = Math.hypot(dx, dy) > 180 && !!q.projectionMatrix && !F.setFromProjectionMatrix(PV.multiplyMatrices(q.projectionMatrix, q.matrixWorldInverse)).intersectsBox(box); for (const e of k.crowds) e.leave(away); });
    g.traverse(o => { if (o.matrixAutoUpdate === false) o.updateMatrixWorld(true); });
  }
  join(c.S, plan); c.memo = null; c.setSeason = v => { for (const f of seasons) f(v); }; c.setSeason(c.season || 'autumn');
}
