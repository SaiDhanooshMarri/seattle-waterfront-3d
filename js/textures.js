// Loads the material pictures into texture arrays (one array for the ground, one for walls) and draws small ones in code.
import * as THREE from 'three';
import { drop } from './nums.js';
import { get, forget } from './early.js';
export const canvas = (w, h, f) => { const c = document.createElement('canvas'); c.width = w; c.height = h; f(c.getContext('2d', { willReadFrequently: true }), w, h); return c; };
export async function image(u) { const b = await get(u).blob(); forget(u); return createImageBitmap(b, { colorSpaceConversion: 'none', premultiplyAlpha: 'none' }); }
/** A texture array that exists at once and is filled when all its pictures have arrived (t.done). */
export function layers(urls, size, srgb) {
  const t = new THREE.DataArrayTexture(null, size, size, urls.length); t.format = THREE.RGBAFormat; t.colorSpace = srgb ? THREE.SRGBColorSpace : THREE.NoColorSpace; t.wrapS = t.wrapT = THREE.RepeatWrapping; t.minFilter = THREE.LinearMipmapLinearFilter; t.magFilter = THREE.LinearFilter; t.generateMipmaps = true; t.anisotropy = 8; t.version = 0;
  const data = new Uint8Array(size * size * 4 * urls.length), c = canvas(size, size, () => { }), g = c.getContext('2d', { willReadFrequently: true }); g.imageSmoothingQuality = 'high';
  t.done = Promise.all(urls.map(async (u, i) => { const b = await image(u); g.drawImage(b, 0, 0, size, size); b.close(); data.set(g.getImageData(0, 0, size, size).data, i * size * size * 4); })).then(() => { t.image = { data, width: size, height: size, depth: urls.length }; t.needsUpdate = true; t.onUpdate = () => { t.image = { width: size, height: size, depth: urls.length, data: null }; t.onUpdate = null; drop(data); }; }); return t;
}
export function tex(src, { srgb = true, repeat = true, mip = true } = {}) { const t = new THREE.Texture(src); t.colorSpace = srgb ? THREE.SRGBColorSpace : THREE.NoColorSpace; if (repeat) t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = 8; if (!mip) { t.generateMipmaps = false; t.minFilter = THREE.LinearFilter; } t.needsUpdate = true; return t; }
export async function loadMaterials(base, size) {
  const meta = await get(base + 'materials.json').json(), L = (k, s) => meta[k].map((_, i) => `${base}${k}_${i}_${s}.jpg`);
  const A = { gc: layers(L('ground', 'c'), size, true), gn: layers(L('ground', 'n'), size), gh: layers(L('ground', 'h'), size >> 1), wc: layers(L('wall', 'c'), size, true), wn: layers(L('wall', 'n'), size) };
  return { meta, ...A, done: Promise.all(Object.values(A).map(t => t.done)), load: async (n, o) => tex(await image(base + n), o) };
}
/** Shop signs with invented names, 16 rows. */
export const NAMES = ['Bread & Rolls', 'Second-hand Books', 'Fish & Chips', 'Tea & Coffee', 'Bicycle Repair', 'Coffee', 'Garden Plants', 'Furniture', 'Pots & Pans', 'Records', 'Flowers', 'Shoes', 'Soup & Salad', 'Fabric & Thread', 'Sandwiches', 'Tools & Hardware']; // plain trade words on purpose, no business names
export const signs = () => tex(canvas(1024, 1024, (g, w, h) => { g.fillStyle = '#000'; g.fillRect(0, 0, w, h); g.fillStyle = '#fff'; g.textAlign = 'center'; g.textBaseline = 'middle'; const f = ['600 40px Georgia', '700 38px Verdana', 'italic 600 42px Georgia', '600 40px "Trebuchet MS"', '700 40px "Courier New"']; NAMES.forEach((n, i) => { g.font = f[i % 5]; g.fillText(i % 3 ? n : n.toUpperCase(), w / 2, (i + .5) * 64, w * .94); }); }), { srgb: false, repeat: false });
