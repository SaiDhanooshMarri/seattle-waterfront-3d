// Puts the city together and draws it. Usage: const c = await City.create(canvas, 'high'); c.setTime(17.2); c.camera...; c.frame(t)
import * as THREE from 'three';
import { U, lit } from './fx/lit.js';
import { makeSky, makeNoise, sunDirection } from './fx/sky.js';
import { Shadows } from './fx/shadows.js';
import { Mirror } from './fx/mirror.js';
import { Probes } from './fx/probes.js';
import { Post } from './fx/post.js';
import { makeWater } from './fx/water.js';
import { loadScene } from './scene.js';
import { loadMaterials, signs } from './textures.js';
import { buildGround } from './ground.js';
import { buildBuildings, Parts } from './buildings.js';
import { LEVELS } from './quality.js';
import { forget } from './early.js';
import { drop } from './nums.js';
THREE.ColorManagement.enabled = true;
export class City {
  static async create(canvas, level = 'high', { base = './', scene = 'data/seattle_waterfront.scene.json', context, note = () => { }, extras = true, keep = false, area = '', park = true } = {}) {
    const c = new City(); c.noPark = !park; c.Q = { ...LEVELS[level] }; const r = c.renderer = new THREE.WebGLRenderer({ canvas, context, antialias: false, powerPreference: 'high-performance', stencil: false, depth: false }); r.outputColorSpace = THREE.LinearSRGBColorSpace; r.toneMapping = THREE.NoToneMapping; r.info.autoReset = false; r.autoClear = false; r.sortObjects = true;
    c.scene = new THREE.Scene(); c.scene.matrixWorldAutoUpdate = true; c.back = new THREE.Scene(); c.camera = new THREE.PerspectiveCamera(50, 16 / 9, .22, 90000); c.camera.up.set(0, 0, 1); c.time = 0;
    note('Loading the map'); const S = c.S = await loadScene((base === './' ? '' : base) + scene); note('Loading materials'); const M = c.M = await loadMaterials((base === './' ? '' : base) + 'assets/', c.Q.tex); U.uNoise.value = makeNoise(); U.uVis.value = S.tVis; U.uVisLo.value.copy(S.visLo); U.uVisSize.value.copy(S.visSize); U.uShadowTaps.value = c.Q.taps; U.uGlowHalf.value.set(S.HX, S.HY); { const t = new THREE.DataTexture(new Uint8Array([0, 0, 0, 0]), 1, 1); t.needsUpdate = true; U.uGlow.value = t; } c.dummyProbes(); c.dummy2 = new THREE.DataTexture(new Uint8Array([90, 90, 90, 255]), 1, 1); c.dummy2.needsUpdate = true;
    c.sky = makeSky(r); c.back.add(c.sky.dome); { const m = c.sky.dome.material.clone(); m.uniforms = c.sky.dome.material.uniforms; m.depthTest = true; m.vertexShader = m.vertexShader.replace('* 100., 1.);', '* 100., 1.); gl_Position.z = gl_Position.w;'); const d = c.front = new THREE.Mesh(c.sky.dome.geometry, m); d.frustumCulled = false; d.renderOrder = 10; d.visible = false; c.scene.add(d); } /* the sky of the main picture comes after the solid things, so only its visible part costs time */ c.shadows = new Shadows(r); c.shadows.count = c.Q.cascades; c.mirror = new Mirror(r, c.Q.mirror); c.puddle = new Mirror(r, .42); c.root = new THREE.Group(); c.scene.add(c.root);
    const pts = c.pts = c.probePoints(); let tiles; if (area && extras) { tiles = await import('./tiles.js'); S.tiles = await tiles.tilePlan(area === 'large' ? undefined : area.split(',')); c.memo = new Map(); } note('Building the ground'); await tick(); c.ground = buildGround(S, M, c.root, c.shadows, c.puddle.uniforms); c.ground.uniforms.uRelief.value = c.Q.relief; note('Building the houses'); await tick(); Parts.log = keep ? [] : null; const sg = signs(); c.buildings = buildBuildings(S, M, c.root, c.shadows, pts, sg); c.partLog = Parts.log; Parts.log = null;
    c.water = makeWater(S.water, c.mirror.uniforms, S); c.scene.add(c.water); c.probes = new Probes(r, pts, c.Q.probes); c.probes.onFace = cam => c.shadowsFor(cam); c.updaters = []; c.hideInMirror = [c.water, c.ground.paint]; c.post = new Post(r, c.Q);
    if (extras) { const { buildExtras } = await import('./extras.js'); await buildExtras(c, note); if (tiles) await tiles.buildTiles(c, buildExtras, sg, note); } note('Finishing the pictures'); await M.done; forget(); if (!keep) c.release(); return c;
  }
  dummyProbes() { const t = new THREE.DataArrayTexture(new Uint8Array(4 * 16).fill(90), 1, 1, 16); t.needsUpdate = true; U.uProbes.value = t; this.noProbes = t; }
  /** street-level points for the reflection probes: spread as far apart as possible along the streets */
  probePoints() { const S = this.S, P = []; for (const s of S.streets) for (const p of s.pts) if (Math.abs(p[0]) < S.HX - 10 && Math.abs(p[1]) < S.HY - 10 && s.kind === 'street') P.push(p); P.push([S.seawall_x + 10, -120], [S.seawall_x + 10, 60], [S.seawall_x + 10, 220]); const out = [P[P.length - 2]]; while (out.length < 16) { let b = null, d = -1; for (const p of P) { const e = Math.min(...out.map(q => Math.hypot(p[0] - q[0], p[1] - q[1]))); if (e > d) { d = e; b = p; } } out.push(b); }
    // a point inside a tree crown would show nothing but leaves in every window around it: take the next free place on the street
    const T = S.things.filter(t => t.t === 'tree'), free = p => Math.min(1e3, ...T.map(t => Math.hypot(t.p[0] - p[0], t.p[1] - p[1]) - (t.r2 || 3))); let more; out.forEach((p, i) => { if (free(p) > 2.5) return; if (!more) { more = []; for (const s of S.streets) if (s.kind === 'street') for (let k = 1; k < s.pts.length; k++) { const [a, b] = [s.pts[k - 1], s.pts[k]], n = Math.ceil(Math.hypot(b[0] - a[0], b[1] - a[1]) / 3); for (let j = 0; j <= n; j++) { const q = [a[0] + (b[0] - a[0]) * j / n, a[1] + (b[1] - a[1]) * j / n]; if (Math.abs(q[0]) < S.HX - 10 && Math.abs(q[1]) < S.HY - 10 && free(q) > 2.5) more.push(q); } } } const far = q => Math.hypot(q[0] - p[0], q[1] - p[1]); if (more.length) out[i] = more.reduce((a, q) => far(q) < far(a) ? q : a); });
    return out.map(p => new THREE.Vector3(p[0], p[1], S.ground(p[0], p[1]) + 7)); }
  size(w, h) { const px = this.pixels || 1; this.renderer.setPixelRatio(1); this.renderer.setSize(w * px | 0, h * px | 0, false); this.w = w * px * this.Q.scale | 0; this.h = h * px * this.Q.scale | 0; this.camera.aspect = w / h; this.camera.updateProjectionMatrix(); this.post.size(this.w, this.h); this.mirror.size(this.w, this.h); this.puddle.size(this.w, this.h); }
  /** hour: solar time; day: day of the year; clouds 0..1. Recomputes sky, ambient light and the reflection probes. */
  setTime(hour, { day = 287, clouds = .5, haze = 1 / 7600, wet = .18, over = 0, ev = 1, probes = true } = {}) { this.hour = hour; this.look_ = { day, clouds, haze, wet, over, ev }; const o = this.S.origin, d = sunDirection(o.lat, o.angle_deg, day, hour); U.uWet.value = wet; U.uHaze.value = haze; this.sky.update(d, clouds, 7e-6 + 3e-6 * (haze * 5200), over); U.uNight.value = 1 - THREE.MathUtils.smoothstep(d.z, -.02, .26); this.sunElevation = Math.asin(d.z) * 180 / Math.PI; this.exposure = .52 * Math.pow(2, 1.9 * (1 - THREE.MathUtils.smoothstep(d.z, -.08, .42)) + 1.7 * (1 - THREE.MathUtils.smoothstep(d.z, -.12, .05)) + .95 * over * THREE.MathUtils.smoothstep(d.z, .0, .3)) * ev; this.day = THREE.MathUtils.smoothstep(d.z, -.02, .2) * (1 - over * .35); this.shadows.age.fill(99); if (probes) this.bakeProbes(); }
  drawBack(cam) { this.renderer.render(this.back, cam); }
  shadowsFor(cam) { cam.updateMatrixWorld?.(); const c = new THREE.PerspectiveCamera(); c.position.setFromMatrixPosition(cam.matrixWorld); c.matrixWorld.copy(cam.matrixWorld); this.shadows.render(c, true); }
  bakeProbes() { this.scene.updateMatrixWorld(); this.root.traverse(o => { }); this.mirror.uniforms.uMirOn.value = 0; this.puddle.uniforms.uMirOn.value = 0; const t = U.uProbes; this.probes.bake(this.scene, this.movers || [], cam => this.drawBack(cam)); if (!t.value) t.value = this.noProbes; }
  /** 0 on open ground, 1 deep between houses: the picture gets brighter there, as an eye or a camera would adapt */
  /** the square or tile under a place, with the place in its local frame */
  partAt(x, y) { const S = this.S; if (Math.abs(x) > S.HX || Math.abs(y) > S.HY) for (const t of S.tiles || []) if (t.S && Math.abs(x - t.o[0]) <= t.h[0] && Math.abs(y - t.o[1]) <= t.h[1]) return [t.S, x - t.o[0], y - t.o[1]]; return [S, x, y]; }
  closed(p) {
    const [S, px, py] = this.partAt(p.x, p.y), n = S.sky.size, w = S.sky.cell, at = (i, j, k) => i < 0 || j < 0 || i >= n[0] || j >= n[1] || k >= n[2] ? 1 : S.skyD[((Math.max(k, 0) * n[1] + j) * n[0] + i) * 4] / 255; let s = 0;
    for (const [a, b] of [[0, 0], [9, 0], [-9, 0], [0, 9], [0, -9]]) { const q = [(px + a + S.HX) / w[0] - .5, (py + b + S.HY) / w[1] - .5, p.z / w[2] - .5], c = q.map(Math.floor), f = q.map((v, k) => v - c[k]); for (let m = 0; m < 8; m++) { const x = m & 1, y = m >> 1 & 1, z = m >> 2; s += .2 * at(c[0] + x, c[1] + y, c[2] + z) * (x ? f[0] : 1 - f[0]) * (y ? f[1] : 1 - f[1]) * (z ? f[2] : 1 - f[2]); } }
    return 1 - THREE.MathUtils.smoothstep(s, .48, .86);
  }
  update(t) { this.time = t; U.uTime.value = t; for (const f of this.updaters) f(t, this.camera); }
  waterSeen() { const c = this.camera, f = new THREE.Frustum().setFromProjectionMatrix(new THREE.Matrix4().multiplyMatrices(c.projectionMatrix, c.matrixWorldInverse)), S = this.S; if (c.position.x > 60 && c.position.z < S.ground(Math.min(c.position.x, S.HX), Math.max(-S.HY, Math.min(S.HY, c.position.y))) + 6) return false; return f.intersectsBox(new THREE.Box3(new THREE.Vector3(-4000, -4000, S.water - .5), new THREE.Vector3(S.seawall_x, 4000, S.water))); }
  /** draws one picture; k: weight for averaging sub-frames, show: bring it to the canvas */
  draw({ k = 1, show = true, jitter = 0, sub = null, target } = {}) {
    const r = this.renderer, c = this.camera; c.updateMatrixWorld(); if (sub) c.setViewOffset(this.w, this.h, sub[0], sub[1], this.w, this.h); else if (c.view) c.clearViewOffset(); U.uJit.value = jitter; r.info.reset(); this.scene.updateMatrixWorld();
    // Costly helpers take turns: even pictures draw the mirror, odd ones the outer shadow maps. Exact pictures and sudden camera jumps draw everything.
    const J = this.turn ||= { n: 0, p: new THREE.Vector3(1e9, 0, 0), q: new THREE.Quaternion(), hour: null }, all = k < 1 || !!this.exact || J.p.distanceTo(c.position) > 1.5 || Math.abs(J.q.dot(c.quaternion)) < .998 || J.hour !== this.hour, odd = J.n++ & 1; J.p.copy(c.position); J.q.copy(c.quaternion); J.hour = this.hour; this.shadows.render(c, all, odd);
    const seen = this.Q.mirror > 0 && this.waterSeen(), back = cam => this.drawBack(cam); if (seen && !all && odd && this.mirror.uniforms.uMirOn.value) ; else if (seen) this.mirror.render(this.scene, c, this.S.water, this.hideInMirror, back); else this.mirror.uniforms.uMirOn.value = 0;
    const keep = !all && odd && this.puddle.uniforms.uMirOn.value; this.puddle.uniforms.uMirOn.value = 0; if (this.Q.puddleMirror && this.puddleOn !== false && !seen | this.puddleForce) { const p = c.position, f = new THREE.Vector3(0, 0, -1).applyQuaternion(c.quaternion), x = p.x + f.x * 7, y = p.y + f.y * 7, S = this.S; if ((Math.abs(x) < S.HX && Math.abs(y) < S.HY || this.partAt(x, y)[0] !== S) && p.z - S.ground(x, y) < 6 && p.z > S.ground(x, y)) if (keep) this.puddle.uniforms.uMirOn.value = 1; else this.puddle.render(this.scene, c, this.puddleZ ?? S.ground(x, y), [...this.hideInMirror, this.ground.wide], back); }
    r.setRenderTarget(this.post.main); r.clear(); this.front.visible = true; r.render(this.scene, c); this.front.visible = false; if (this.over) this.over(r, c); this.post.u.uExp.value = this.exposure * (this.ev ?? 1) * (1 + 1.15 * (this.day || 0) * this.closed(c.position)); this.post.finish(c, k, show); this.calls = r.info.render.calls; this.tris = r.info.render.triangles;
  }
  /** frees the copies of fixed geometry in main memory once the graphics card has them */
  release() { const seen = new Set(), used = new Map(); this.scene.traverse(o => { if (o.geometry) for (const a of new Set([...Object.values(o.geometry.attributes), o.geometry.index])) if (a?.array) (used.get(a.array) || used.set(a.array, new Set()).get(a.array)).add(a); }); this.scene.traverse(o => { const g = o.geometry; if (!g || seen.has(g)) return; seen.add(g); if (!g.boundingSphere) g.computeBoundingSphere(); if (!g.boundingBox) g.computeBoundingBox(); for (const a of [...Object.values(g.attributes), g.index]) if (a && !a.isInstancedBufferAttribute && !a.isInterleavedBufferAttribute && a.usage === THREE.StaticDrawUsage) { const free = () => { const old = a.array; a.array = new old.constructor(0); if (used.get(old)?.size === 1) drop(old); }; if (this.renderer.properties && a.version === 0 && a.sent) free(); else a.onUploadCallback = free; } }); }
  look(p, t, fov = 50) { const c = this.camera; c.position.set(...p); c.fov = fov; c.updateProjectionMatrix(); c.up.set(0, 0, 1); c.lookAt(...t); c.updateMatrixWorld(); }
}
const tick = () => new Promise(r => setTimeout(r, 0));
export { THREE, U, lit };
