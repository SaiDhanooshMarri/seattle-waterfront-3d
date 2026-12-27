// Loads the material pictures into texture arrays (one array for the ground, one for walls) and draws small ones in code.
import * as THREE from 'three';
export const canvas = (w, h, f) => { const c = document.createElement('canvas'); c.width = w; c.height = h; f(c.getContext('2d', { willReadFrequently: true }), w, h); return c; };
export async function image(u) { const r = await fetch(u); if (!r.ok) throw new Error('missing ' + u); return createImageBitmap(await r.blob(), { colorSpaceConversion: 'none', premultiplyAlpha: 'none' }); }
export async function layers(urls, size, srgb) {
  const data = new Uint8Array(size * size * 4 * urls.length), c = canvas(size, size, () => { }), g = c.getContext('2d', { willReadFrequently: true }); g.imageSmoothingQuality = 'high';
  for (let i = 0; i < urls.length; i++) { const b = await image(urls[i]); g.drawImage(b, 0, 0, size, size); b.close(); data.set(g.getImageData(0, 0, size, size).data, i * size * size * 4); }
  const t = new THREE.DataArrayTexture(data, size, size, urls.length); t.format = THREE.RGBAFormat; t.colorSpace = srgb ? THREE.SRGBColorSpace : THREE.NoColorSpace; t.wrapS = t.wrapT = THREE.RepeatWrapping; t.minFilter = THREE.LinearMipmapLinearFilter; t.magFilter = THREE.LinearFilter; t.generateMipmaps = true; t.anisotropy = 8; t.needsUpdate = true; t.onUpdate = () => { t.image = { width: size, height: size, depth: urls.length, data: null }; t.onUpdate = null; }; return t;
}
export function tex(src, { srgb = true, repeat = true, mip = true } = {}) { const t = new THREE.Texture(src); t.colorSpace = srgb ? THREE.SRGBColorSpace : THREE.NoColorSpace; if (repeat) t.wrapS = t.wrapT = THREE.RepeatWrapping; t.anisotropy = 8; if (!mip) { t.generateMipmaps = false; t.minFilter = THREE.LinearFilter; } t.needsUpdate = true; return t; }
export async function loadMaterials(base, size) {
  const meta = await (await fetch(base + 'materials.json')).json(), L = (k, s) => meta[k].map((_, i) => `${base}${k}_${i}_${s}.jpg`);
  return { meta, gc: await layers(L('ground', 'c'), size, true), gn: await layers(L('ground', 'n'), size), gh: await layers(L('ground', 'h'), size >> 1), wc: await layers(L('wall', 'c'), size, true), wn: await layers(L('wall', 'n'), size), load: async (n, o) => tex(await image(base + n), o) };
}
/** Shop signs with invented names, 16 rows. */
export const NAMES = ['Bread & Rolls', 'Second-hand Books', 'Fish & Chips', 'Tea & Coffee', 'Bicycle Repair', 'Coffee', 'Garden Plants', 'Furniture', 'Pots & Pans', 'Records', 'Flowers', 'Shoes', 'Soup & Salad', 'Fabric & Thread', 'Sandwiches', 'Tools & Hardware']; // plain trade words on purpose, no business names
export const signs = () => tex(canvas(1024, 1024, (g, w, h) => { g.fillStyle = '#000'; g.fillRect(0, 0, w, h); g.fillStyle = '#fff'; g.textAlign = 'center'; g.textBaseline = 'middle'; const f = ['600 40px Georgia', '700 38px Verdana', 'italic 600 42px Georgia', '600 40px "Trebuchet MS"', '700 40px "Courier New"']; NAMES.forEach((n, i) => { g.font = f[i % 5]; g.fillText(i % 3 ? n : n.toUpperCase(), w / 2, (i + .5) * 64, w * .94); }); }), { srgb: false, repeat: false });
