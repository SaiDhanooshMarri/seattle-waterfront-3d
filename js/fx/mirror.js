// Planar reflection: draws the scene once more from below a plane (sea level, or the flat ground under a puddle).
// Concepts used: mirrored camera. The part behind the plane is cut away with a clip plane in the material system.
import * as THREE from 'three';
import { U } from './lit.js';
export class Mirror {
  constructor(renderer, scale = .5) { this.r = renderer; this.scale = scale; this.rt = new THREE.WebGLRenderTarget(8, 8, { type: THREE.HalfFloatType, format: THREE.RGBFormat, internalFormat: 'R11F_G11F_B10F', generateMipmaps: true, minFilter: THREE.LinearMipmapLinearFilter }); this.cam = new THREE.PerspectiveCamera(); this.cam.matrixAutoUpdate = false; this.cam.matrixWorldAutoUpdate = false; this.uniforms = { uMir: { value: this.rt.texture }, uMirM: { value: new THREE.Matrix4() }, uMirOn: { value: 0 }, uMirZ: { value: 0 } }; }
  size(w, h) { this.rt.setSize(Math.max(8, w * this.scale | 0), Math.max(8, h * this.scale | 0)); }
  /** z: height of the mirror plane; hide: objects left out; drawBack(cam): draws the sky first */
  render(scene, camera, z, hide, drawBack) {
    const c = this.cam, m = new THREE.Matrix4().set(1, 0, 0, 0, 0, 1, 0, 0, 0, 0, -1, 2 * z, 0, 0, 0, 1), r = this.r, old = r.getRenderTarget(), was = hide.map(o => o.visible); c.matrixWorld.copy(m).multiply(camera.matrixWorld);
    // a mirrored camera turns triangles inside out; flipping its x axis as well keeps the winding, the lookup below undoes the flip
    c.matrixWorld.multiply(new THREE.Matrix4().makeScale(-1, 1, 1)); c.matrixWorldInverse.copy(c.matrixWorld).invert(); c.projectionMatrix.copy(camera.projectionMatrix); c.projectionMatrixInverse.copy(camera.projectionMatrixInverse); c.position.setFromMatrixPosition(c.matrixWorld);
    this.uniforms.uMirM.value.set(.5, 0, 0, .5, 0, .5, 0, .5, 0, 0, .5, .5, 0, 0, 0, 1).multiply(c.projectionMatrix).multiply(c.matrixWorldInverse); this.uniforms.uMirZ.value = z;
    hide.forEach(o => o.visible = false); U.uClip.value.set(0, 0, 1, -z + .03); const taps = U.uShadowTaps.value; U.uShadowTaps.value = 4; this.uniforms.uMir.value = null; r.setRenderTarget(this.rt); r.clear(); drawBack && drawBack(c); r.render(scene, c); r.setRenderTarget(old); this.uniforms.uMir.value = this.rt.texture; U.uShadowTaps.value = taps; U.uClip.value.set(0, 0, 0, 1); hide.forEach((o, i) => o.visible = was[i]); this.uniforms.uMirOn.value = 1;
  }
}
