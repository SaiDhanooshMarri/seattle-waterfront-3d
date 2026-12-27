// Cascaded sun shadows: four square maps around the camera in one 4096 x 4096 depth picture. Each map is a fixed-size
// box that moves in whole texels, so edges do not crawl when the camera moves. The softness (in lit.js) grows with the
// distance between the object and the thing that throws the shadow, like the real half-degree sun.
// Concepts used: parallel-split shadow maps, texel snapping, percentage-closer soft shadows.
import * as THREE from 'three';
import { U } from './lit.js';
const DEPTH = 1400;
export class Shadows {
  constructor(renderer, radii = [14, 48, 150, 460]) {
    this.r = renderer; this.radii = radii; this.scene = new THREE.Scene(); this.scene.matrixWorldAutoUpdate = false; this.n = 0; const S = 4096;
    this.rt = new THREE.WebGLRenderTarget(S, S, { depthTexture: new THREE.DepthTexture(S, S, THREE.UnsignedIntType), format: THREE.RedFormat, type: THREE.UnsignedByteType, minFilter: THREE.NearestFilter, magFilter: THREE.NearestFilter }); this.rt.depthTexture.format = THREE.DepthFormat;
    this.cams = radii.map(r => { const c = new THREE.OrthographicCamera(-r, r, r, -r, 0, DEPTH); c.matrixAutoUpdate = false; return c; }); U.uShadow.value = this.rt.depthTexture; U.uShadowR.value.fromArray(radii); this.age = [99, 99, 99, 99]; this.every = [1, 2, 4, 6]; this.count = 4;
  }
  /** Registers a mesh as a caster. A twin with a depth-only material shares its geometry, matrices and instances. */
  add(mesh, far = 3) {
    const g = mesh.userData.shadowGeo || mesh.geometry, d = mesh.material.userData.depth(), t = mesh.isInstancedMesh ? new THREE.InstancedMesh(g, d, mesh.count) : new THREE.Mesh(g, d); if (mesh.isInstancedMesh) { t.instanceMatrix = mesh.instanceMatrix; Object.defineProperty(t, 'count', { get: () => mesh.count, set() { } }); }
    t.matrixAutoUpdate = t.matrixWorldAutoUpdate = false; t.matrixWorld = mesh.matrixWorld; t.frustumCulled = mesh.frustumCulled; if (mesh.boundingSphere) t.boundingSphere = mesh.boundingSphere; t.userData.far = far; t.userData.src = mesh; this.scene.add(t); return mesh;
  }
  render(camera, force = false, odd = 1) {
    const sun = U.uSun.value, on = sun.z > .005 && this.count > 0; U.uShadowOn.value = on ? 1 : 0; if (!on) return; const f = new THREE.Vector3(0, 0, -1).transformDirection(camera.matrixWorld), z = sun, x = new THREE.Vector3(0, 0, 1).cross(z).normalize(), y = z.clone().cross(x), bias = new THREE.Matrix4().set(.5, 0, 0, .5, 0, .5, 0, .5, 0, 0, .5, .5, 0, 0, 0, 1), r = this.r, old = r.getRenderTarget(), auto = r.autoClear; r.autoClear = false; r.setRenderTarget(this.rt);
    for (const t of this.scene.children) t.userData.vis = t.userData.src.visible && (!t.userData.src.parent || t.userData.src.parent.visible);
    this.cams.forEach((c, i) => {
      if (i >= this.count) { U.uShadowM.value[i].makeScale(0, 0, 0).setPosition(9, 9, 9); return; } this.age[i]++; if (!force && i && (!odd || this.age[i] < this.every[i])) return; this.age[i] = 0; const R = this.radii[i], p = camera.position.clone().addScaledVector(f, R * .72), tx = 2 * R / 2048; let a = p.dot(x), b = p.dot(y), d = p.dot(z); a = Math.round(a / tx) * tx; b = Math.round(b / tx) * tx; d = Math.round(d / 8) * 8;
      c.matrix.makeBasis(x, y, z).setPosition(new THREE.Vector3().addScaledVector(x, a).addScaledVector(y, b).addScaledVector(z, d + DEPTH - 420)); c.matrixWorld.copy(c.matrix); c.matrixWorldInverse.copy(c.matrix).invert(); U.uShadowM.value[i].copy(bias).multiply(c.projectionMatrix).multiply(c.matrixWorldInverse);
      this.rt.viewport.set((i & 1) * 2048, (i >> 1) * 2048, 2048, 2048); this.rt.scissor.copy(this.rt.viewport); this.rt.scissorTest = true; r.setRenderTarget(this.rt); r.clearDepth(); for (const t of this.scene.children) t.visible = t.userData.vis && i <= t.userData.far; r.render(this.scene, c);
    }); r.autoClear = auto; r.setRenderTarget(old);
  }
}
