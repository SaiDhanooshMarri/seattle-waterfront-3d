// Local reflection probes: small all-round pictures of the finished scene, taken at street level, used by windows, car
// paint and wet ground so that they mirror the buildings across the street and not only the sky.
// Concepts used: environment probes, octahedral map, parallax correction against the opposite street wall.
import * as THREE from 'three';
import { U } from './lit.js';
export class Probes {
  constructor(renderer, points, size = 256) {
    this.r = renderer; this.points = points.slice(0, 16); const n = this.points.length; this.cube = new THREE.WebGLCubeRenderTarget(Math.max(256, size), { type: THREE.HalfFloatType, format: THREE.RGBFormat, internalFormat: 'R11F_G11F_B10F' }); this.cube.texture.internalFormat = 'R11F_G11F_B10F'; this.cc = new THREE.CubeCamera(.3, 3000, this.cube);
    this.rt = new THREE.WebGLArrayRenderTarget(size, size, Math.max(1, n), { type: THREE.HalfFloatType, depthBuffer: false }); const t = this.rt.texture; t.type = THREE.HalfFloatType; t.format = THREE.RGBFormat; t.internalFormat = 'R11F_G11F_B10F'; t.minFilter = THREE.LinearMipmapLinearFilter; t.magFilter = THREE.LinearFilter; t.generateMipmaps = true; this.points.forEach((p, i) => U.uProbeP.value[i].copy(p));
    this.m = new THREE.ShaderMaterial({ glslVersion: THREE.GLSL3, depthTest: false, depthWrite: false, uniforms: { c: { value: this.cube.texture } }, vertexShader: 'out vec2 v; void main(){ v = position.xy * .5 + .5; gl_Position = vec4(position.xy, 0., 1.); }', fragmentShader: `precision highp float; in vec2 v; out vec4 o; uniform samplerCube c;
      void main(){ vec2 p = (v * 256. - 1.) / 254. * 2. - 1.; vec3 d = vec3(p, 1. - abs(p.x) - abs(p.y)); if (d.z < 0.) d.xy = (1. - abs(d.yx)) * vec2(d.x >= 0. ? 1. : -1., d.y >= 0. ? 1. : -1.); d = normalize(d); o = vec4(min(textureLod(c, d, 0.).rgb, vec3(40.)), 1.); }` });
    const g = new THREE.BufferGeometry(); g.setAttribute('position', new THREE.BufferAttribute(new Float32Array([-1, -1, 0, 3, -1, 0, -1, 3, 0]), 3)); this.q = new THREE.Mesh(g, this.m); this.q.frustumCulled = false; this.s = new THREE.Scene(); this.s.add(this.q); this.c = new THREE.Camera();
  }
  bake(scene, hide, drawBack) {
    const was = hide.map(o => o.visible), taps = U.uShadowTaps.value; hide.forEach(o => o.visible = false); U.uProbes.value = null; const r = this.r;
    this.points.forEach((p, i) => { this.cc.position.copy(p); this.cc.updateMatrixWorld(true); this.faces(scene, drawBack); r.setRenderTarget(this.rt, i); r.render(this.s, this.c); }); r.setRenderTarget(null); hide.forEach((o, i) => o.visible = was[i]); U.uShadowTaps.value = taps; U.uProbes.value = this.rt.texture;
  }
  faces(scene, drawBack) { const cc = this.cc, r = this.r; if (cc.coordinateSystem !== r.coordinateSystem) { cc.coordinateSystem = r.coordinateSystem; cc.updateCoordinateSystem(); cc.updateMatrixWorld(true); } cc.children.forEach((cam, f) => { this.onFace && this.onFace(cam); r.setRenderTarget(this.cube, f); r.clear(); drawBack(cam); r.render(scene, cam); }); }
}
